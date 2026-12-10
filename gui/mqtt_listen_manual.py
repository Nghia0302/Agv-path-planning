"""Bridge manual MQTT commands and STM32 USB telemetry on the Raspberry Pi."""

import argparse
import getpass
import re
from time import monotonic, sleep

import paho.mqtt.client as mqtt
import serial


DRIVE_TOPIC = 'car/manual/test'  # Bridge nghe cả lệnh lái tay và lệnh AUTO trên topic này.
ENCODER_TOPIC = 'car/telemetry/encoder'
IMU_TOPIC = 'car/telemetry/imu'
DRIVE_STATE_TOPIC = 'car/telemetry/drive'
DRIVE = re.compile(rb'DRIVE,([0-4]),(100|[0-9]{1,2})\n?')  # Lái tay nhận mã hướng 0–4 và PWM phần trăm 0–100.
TELEMETRY = re.compile(rb'TEL,(-?[0-9]{1,19}),(-?[0-9]{1,19}),(OFF|CAL|-?[0-9]{1,5})\n')  # Phản hồi TEL cũ có tick trái/phải và yaw hoặc trạng thái IMU.
TELEMETRY_WITH_DRIVE = re.compile(  # TEL2 có thêm PWM trái/phải thực và cờ đang giữ hướng.
    rb'TEL2,(-?[0-9]{1,19}),(-?[0-9]{1,19}),(OFF|CAL|-?[0-9]{1,5}),([0-9]{1,4}),([0-9]{1,4}),([01])\n'
)
HALT = b'DRIVE,0,1\n'  # Lệnh dừng thông thường, giữ mốc yaw hiển thị hiện tại.
ACK = b'ACK,DRIVE\n'
DRIVE_ERROR = re.compile(rb'ERR(?:,([A-Z][A-Z0-9_]{0,31})(?:,(-?[0-9]{1,20}),(-?[0-9]{1,20}),([0-9]{1,10}))?)?\n')
TEST_COMMAND = re.compile(rb'TEST,([a-f0-9]{16}),(ARM|END|DRIVE,(?:0,1|[156],(?:[1-3][0-9]|40)))\n?')  # AUTO yêu cầu token 16 ký tự hex. Chấp nhận ARM, END, dừng và các lệnh chạy được giới hạn.
TEST_LEASE_S = 0.6  # Phiên AUTO hết hiệu lực nếu quá 0,6 giây không có lệnh hợp lệ mới.
TELEMETRY_PERIOD_S = 0.2  # Khoảng cách giữa hai lần bridge hỏi số đo STM32.
COMMAND_MAX_AGE_S = 0.25  # Bỏ lệnh chạy đã nằm chờ quá 0,25 giây.


class Bridge:
    def __init__(self, client, port, allow_test=False):
        self.client = client
        self.port = port
        self.stop_pending = None  # Ô chờ cho lệnh dừng. run() luôn lấy nó trước lệnh chạy.
        self.motion_pending = None  # Chỉ giữ lệnh chạy mới nhất cùng thời điểm nhận.
        self.motion_rejected = False
        self.telemetry_with_drive = True
        self.allow_test = allow_test
        self.test_token = None
        self.test_ack = None  # Giữ token ARM chờ kết quả kiểm tra qua USB.
        self.test_last_seen = 0.0
        client.on_connect = self.on_connect
        client.on_message = self.on_message  # Paho gọi on_message() khi có gói từ broker. Callback chỉ cập nhật lệnh chờ.

    def on_connect(self, client, userdata, flags, rc):
        if rc != 0:
            raise ConnectionError(f'Broker từ chối MQTT (mã {rc})')
        result, _ = client.subscribe(DRIVE_TOPIC, qos=1)  # Đăng ký nhận lệnh khi broker chấp nhận phiên kết nối.
        if result != mqtt.MQTT_ERR_SUCCESS:
            raise ConnectionError(f'Không đăng ký được {DRIVE_TOPIC} (mã {result})')
        print(f'Đang chờ lệnh trên {DRIVE_TOPIC}', flush=True)

    def on_message(self, client, userdata, message):
        if message.topic != DRIVE_TOPIC or message.retain:  # Bỏ lệnh ngoài topic và lệnh retained từ phiên kết nối cũ.
            return
        test = TEST_COMMAND.fullmatch(message.payload)  # Tách lệnh theo phiên AUTO khỏi lệnh tay.
        if test:
            token, command = test.groups()
            if self.allow_test:  # Bridge chỉ xử lý yêu cầu AUTO khi đã bật cờ lúc khởi động.
                self.on_test_command(token, command)
            elif command == b'ARM':
                self.reject_test(token, b'AUTO_DISABLED')
            return

        match = DRIVE.fullmatch(message.payload)
        if match is None:
            return

        direction, pwm = map(int, match.groups())
        command = f'DRIVE,{direction},{pwm}\n'.encode('ascii')  # Chuyển về ASCII và thêm xuống dòng đúng định dạng USB.
        if self.test_token is not None:  # Lệnh tay đến trong lúc AUTO sẽ hủy phiên. Bỏ lệnh chạy chồng lên lúc đang dừng.
            self.end_test()
            if direction != 0 and pwm != 0:
                return
        if direction == 0 or pwm == 0:  # Dừng ưu tiên hơn lệnh chạy chờ. Giữ yêu cầu đặt lại mốc nếu đã có.
            # STOP takes priority over movement already received in this MQTT batch.
            if self.stop_pending != b'DRIVE,0,0\n':
                self.stop_pending = command
            self.motion_pending = None
        elif self.stop_pending is None:
            self.motion_pending = (monotonic(), command)  # Ghi thời điểm nhận để run() bỏ lệnh chạy quá cũ.

    def reply_test(self, token, state):  # Đưa phản hồi ARMED/REJECTED/CANCELLED kèm token lên topic trạng thái.
        self.client.publish(DRIVE_STATE_TOPIC, b'TEST,' + token + b',' + state, qos=1)

    def reject_test(self, token, detail):
        self.reply_test(token, b'REJECTED,' + detail)
        self.reply_test(token, b'REJECTED')  # GUI cũ vẫn nhận bản tin ngắn.

    def end_test(self, *, notify=True):
        if notify and self.test_token is not None:
            self.reply_test(self.test_token, b'CANCELLED')
        self.test_token = None  # Xóa quyền gửi lệnh của phiên vừa kết thúc.
        self.test_ack = None
        self.motion_pending = None
        if self.stop_pending is None:
            self.stop_pending = HALT

    def on_test_command(self, token, command):
        now = monotonic()
        if command == b'ARM':  # Mở phiên nếu chưa có phiên khác và không có lệnh chạy đang chờ.
            # A previous AUTO END may have queued HALT in the same MQTT batch.
            # ARM still waits for HALT and PIV? to be acknowledged over USB.
            if (self.test_token is None and self.stop_pending in (None, HALT)
                    and self.motion_pending is None):
                self.test_token = token
                self.test_ack = token  # Chờ gửi HALT và hỏi khả năng quay trước khi trả kết quả ARM.
                self.test_last_seen = now
                self.stop_pending = HALT
            elif token != self.test_token:
                self.reject_test(token, b'AUTO_BUSY')
            return
        if token != self.test_token:  # Chỉ phiên hiện tại được gửi lệnh chạy hoặc END.
            return
        if command == b'END':  # Kết thúc phiên theo yêu cầu phía Qt; Qt đã biết lý do nên không cần CANCELLED.
            self.end_test(notify=False)
            return
        if now - self.test_last_seen >= TEST_LEASE_S:
            self.end_test()
            return
        self.test_last_seen = now  # Làm mới thời hạn phiên sau lệnh đúng token và còn hiệu lực.
        if command == b'DRIVE,0,1':
            self.motion_pending = None
            if self.stop_pending is None:
                self.stop_pending = HALT
        elif self.stop_pending is None:
            self.motion_pending = (now, command + b'\n')

    def exchange(self, command):
        self.port.write(command)  # Gửi một dòng lệnh đến cổng CDC giả lập serial của STM32.
        reply = self.port.read_until(b'\n', size=72)  # Chờ phản hồi USB đến hết một dòng.
        if not reply.endswith(b'\n'):  # Chuỗi thiếu xuống dòng thường là đọc hết thời gian chờ mà chưa đủ phản hồi.
            raise OSError(f'STM32 không trả lời đầy đủ lệnh {command.strip().decode()}')
        return reply

    def drive(self, command):
        reply = self.exchange(command)
        if reply == ACK:  # ACK chỉ báo STM32 chấp nhận yêu cầu. Telemetry báo trạng thái bánh thực tế.
            self.motion_rejected = False
        elif not command.startswith(b'DRIVE,0,') and (error := DRIVE_ERROR.fullmatch(reply)):
            if not self.motion_rejected:
                print(f'STM32 từ chối {command.strip().decode()}: {reply.strip().decode()}', flush=True)
            self.motion_rejected = True
            if self.test_token is not None:
                # Gắn lệnh USB thực sự bị từ chối, tránh suy ra từ lệnh Qt gần nhất.
                detail = b','.join(field for field in error.groups() if field is not None) or b'LEGACY_ERR'
                self.reject_test(self.test_token, command.strip() + b',' + detail)
                self.end_test(notify=False)
        else:
            raise OSError(f'STM32 trả lời sai cho lệnh điều khiển: {reply!r}')

    def poll_telemetry(self):
        if self.telemetry_with_drive:
            reply = self.exchange(b'TEL2?\n')  # Hỏi tick, yaw và PWM từ STM32.
            if reply == b'ERR\n':
                self.telemetry_with_drive = False  # Lùi về TEL? khi firmware không hỗ trợ TEL2?.

        if self.telemetry_with_drive:
            match = TELEMETRY_WITH_DRIVE.fullmatch(reply)
        else:
            reply = self.exchange(b'TEL?\n')
            match = TELEMETRY.fullmatch(reply)

        if match is None:
            raise OSError(f'STM32 trả telemetry sai định dạng: {reply!r}')
        left, right, yaw, *drive_status = match.groups()  # Tách encoder, yaw và phần PWM tùy chọn để phát lên các topic riêng.
        self.client.publish(ENCODER_TOPIC, b'ENC,' + left + b',' + right + b'\n', qos=0)
        self.client.publish(IMU_TOPIC, b'IMU,' + yaw + b'\n', qos=0)
        if drive_status:
            self.client.publish(DRIVE_STATE_TOPIC, b'PWM,' + b','.join(drive_status) + b'\n', qos=0)

    def run(self):
        self.drive(HALT)  # Đưa xe về dừng trước khi vòng điều khiển bắt đầu.
        next_poll = monotonic()
        while True:
            result = self.client.loop(timeout=0.02)  # Phục vụ MQTT một nhịp rồi quay lại xử lý USB cùng trong vòng lặp này.
            if result != mqtt.MQTT_ERR_SUCCESS:
                raise ConnectionError(f'Mất kết nối MQTT (mã {result})')
            now = monotonic()
            if self.test_token is not None and now - self.test_last_seen >= TEST_LEASE_S:
                self.end_test()

            if self.stop_pending is not None:  # Mỗi lượt ưu tiên dừng, sau đó mới xét lệnh chạy còn hạn.
                command, self.stop_pending = self.stop_pending, None
                self.drive(command)
                if self.test_ack is not None:
                    token, self.test_ack = self.test_ack, None
                    capable = self.exchange(b'PIV?\n') == b'ACK,PIVOT\n'  # Hỏi khả năng quay tại chỗ rồi mới báo ARMED.
                    if capable:
                        self.reply_test(token, b'ARMED')
                    else:
                        self.reject_test(token, b'PIVOT_UNSUPPORTED')
                        self.test_token = None
                next_poll = now
            elif self.motion_pending is not None:
                (received_at, command), self.motion_pending = self.motion_pending, None
                if now - received_at < COMMAND_MAX_AGE_S:  # Chỉ gửi lệnh còn mới để tránh thực thi thao tác đã trễ.
                    self.drive(command)

            if monotonic() >= next_poll:  # Hỏi telemetry theo chu kỳ độc lập với lệnh lái.
                self.poll_telemetry()
                next_poll = monotonic() + TELEMETRY_PERIOD_S


def main():
    parser = argparse.ArgumentParser(description=__doc__)  # Đọc cổng USB, broker và cờ cho phép AUTO từ dòng lệnh.
    parser.add_argument('--port', help='Cổng USB CDC của STM32, ví dụ /dev/ttyACM0')
    parser.add_argument('--host', default='localhost', help='Địa chỉ broker MQTT')
    parser.add_argument('--allow-auto', '--allow-orthogonal-test', dest='allow_auto',
                        action='store_true', help='Cho phép chế độ AUTO từ GUI')
    args = parser.parse_args()
    port = args.port or input('Cổng USB STM32 [/dev/ttyACM0]: ').strip() or '/dev/ttyACM0'
    password = getpass.getpass('Mật khẩu MQTT của qtcar: ')  # Đọc mật khẩu MQTT mà không hiện ký tự gõ lên terminal.
    client = mqtt.Client()
    client.username_pw_set('qtcar', password)

    try:
        with serial.Serial(port, 115200, timeout=0.25, write_timeout=0.25,
                           exclusive=True) as stm32:  # Giữ cổng USB cho một tiến trình để tránh hai chương trình cùng hỏi STM32.
            sleep(0.25)
            stm32.reset_input_buffer()  # Bỏ phản hồi còn sót trên cổng trước khi bắt đầu trao đổi theo dòng.
            bridge = Bridge(client, stm32, allow_test=args.allow_auto)
            try:
                client.connect(args.host, 1883, 15)
                bridge.run()
            finally:
                try:
                    # The firmware watchdog also stops the motors if USB is already unavailable.
                    stm32.write(HALT)  # Thử gửi dừng khi thoát bridge, kể cả khi lỗi MQTT.
                except OSError:
                    pass
                client.disconnect()
    except KeyboardInterrupt:  # Ctrl+C kết thúc phiên chạy sau khi khối finally đã dọn kết nối.
        return 0
    except OSError as error:
        print(f'Mất kết nối xe: {error}', flush=True)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
