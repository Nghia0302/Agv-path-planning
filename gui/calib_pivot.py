"""Đo xung quay tại chỗ bằng phiên MQTT TEST của bridge hiện có."""

import argparse
import csv
from dataclasses import dataclass, field
from getpass import getpass
from itertools import product
from pathlib import Path
from secrets import token_hex
from statistics import mean
from time import monotonic

import paho.mqtt.client as mqtt


COMMAND_TOPIC = 'car/manual/test'
ENCODER_TOPIC = 'car/telemetry/encoder'
IMU_TOPIC = 'car/telemetry/imu'
DRIVE_TOPIC = 'car/telemetry/drive'
PWM_LEVELS = (18, 20, 22, 24, 26, 28)
PULSE_LENGTHS_MS = (100, 150, 200)
REPEATS = 3
REPEAT_S = 0.090  # Gửi lại lệnh đang chạy sau mỗi 90 ms.
STILL_S = 0.5  # PWM bằng 0 và cả hai tick không đổi suốt nửa giây.
STALE_S = 0.5  # Dừng nếu không nhận được bộ encoder, MPU và PWM mới.
STOP_REFRESH_S = 0.25  # Giữ phiên TEST trong lúc đứng yên, dưới lease 0,6 s.
TELEMETRY_PERIOD_S = 0.2  # Chu kỳ TEL2 hiện tại của bridge, chỉ dùng canh lấy mẫu.
TELEMETRY_BUNDLE_S = 0.10  # Ba bản tin của cùng lần hỏi TEL2 được gửi liền nhau.
MAX_ANGLE_DEG = 30.0  # Dừng ngay khi góc quan sát đạt giới hạn.
MOVE_DEG = 1.0  # Ngưỡng tính là quay, đo từ yaw đầu tới khi đứng hẳn.
NETWORK_STEP_S = 0.010
WAIT_S = 4.0  # Giới hạn chờ MQTT, ARM hoặc xác nhận đứng yên.

TELEMETRY_COLUMNS = (
    'trial', 'direction', 'requested_pwm_pct', 'requested_ms', 'repeat', 'phase',
    'yaw_mono_s', 'pwm_mono_s', 'yaw_deg', 'encoder_left', 'encoder_right',
    'left_pwm_pct', 'right_pwm_pct',
)
RESULT_COLUMNS = (
    'trial', 'direction', 'requested_pwm_pct', 'requested_ms', 'repeat', 'started_mono_s',
    'stop_sent_mono_s', 'stop_yaw_sample_mono_s', 'yaw_at_stop_deg', 'first_zero_mono_s',
    'yaw_at_first_zero_deg', 'settled_mono_s', 'yaw_settled_deg', 'coast_deg',
    'rate_start_mono_s', 'rate_start_yaw_deg', 'rate_end_mono_s', 'rate_end_yaw_deg',
    'rate_deg_s', 'total_deg', 'moved', 'nonzero_pwm_sampled', 'status', 'error',
)


class CalibrationError(ValueError):
    pass


def angle_change(end, start):
    return (end - start + 180.0) % 360.0 - 180.0


@dataclass(frozen=True)
class Sample:
    yaw_at: float
    received: float
    yaw: float
    ticks: tuple[int, int]
    pwm: tuple[int, int]  # PWM thực theo phần nghìn.


@dataclass
class Trial:
    number: int
    direction: int
    pwm: int
    length_ms: int
    repeat: int
    baseline: Sample
    samples: list[Sample] = field(default_factory=list)
    started: float | None = None
    stop_sent: float | None = None
    stop_sample: Sample | None = None
    settled: Sample | None = None
    error: str = ''

    @property
    def identifiers(self):
        return self.number, self.direction, self.pwm, self.length_ms, self.repeat

    def result(self):
        zero = next((sample for sample in self.samples
                     if self.stop_sent is not None and sample.received >= self.stop_sent
                     and not any(sample.pwm)), None)
        before_zero = [sample for sample in (self.baseline, *self.samples)
                       if zero is not None and sample.yaw_at < zero.yaw_at]
        older = newer = None
        rate = None
        if len(before_zero) >= 2 and before_zero[-1].yaw_at >= self.started:
            older, newer = before_zero[-2:]
            rate = angle_change(newer.yaw, older.yaw) / (newer.yaw_at - older.yaw_at)
        coast = angle_change(self.settled.yaw, zero.yaw) if self.settled and zero else None
        total = angle_change(self.settled.yaw, self.baseline.yaw) if self.settled else None
        return dict(zip(RESULT_COLUMNS, (
            *self.identifiers, self.started, self.stop_sent,
            self.stop_sample.yaw_at if self.stop_sample else None,
            self.stop_sample.yaw if self.stop_sample else None,
            zero.received if zero else None, zero.yaw if zero else None,
            self.settled.yaw_at if self.settled else None, self.settled.yaw if self.settled else None,
            coast, older.yaw_at if older else None, older.yaw if older else None,
            newer.yaw_at if newer else None, newer.yaw if newer else None, rate, total,
            abs(total) > MOVE_DEG if total is not None else None,
            any(any(sample.pwm) for sample in self.samples),
            'aborted' if self.error else 'ok', self.error,
        ), strict=True))


class Calibrator:
    def __init__(self, client, telemetry):
        self.client = client
        self.telemetry = telemetry
        self.token = token_hex(8)
        self.client.on_connect = self.on_connect
        self.client.on_subscribe = self.on_subscribe
        self.client.on_message = self.on_message
        self.ready = self.arm_requested = self.armed = False
        self.rejection = None
        self.failure = None
        self.last_stop = -float('inf')
        self.pending_ticks = self.pending_yaw = None
        self.sample = None
        self.still_since = None
        self.trial = None
        self.phase = 'setup'

    def on_connect(self, client, _userdata, _flags, reason, *_properties):
        if reason != 0:
            self.failure = f'Broker từ chối kết nối: {reason}'
            return
        rc, _ = client.subscribe([(topic, 1) for topic in (ENCODER_TOPIC, IMU_TOPIC, DRIVE_TOPIC)])
        if rc != mqtt.MQTT_ERR_SUCCESS:
            self.failure = f'Không đăng ký được telemetry: {rc}'

    def on_subscribe(self, _client, _userdata, _mid, granted, *_properties):
        if any(getattr(code, 'is_failure', code == 128) for code in granted):
            self.failure = 'Broker từ chối đăng ký telemetry.'
        else:
            self.ready = True

    def on_message(self, _client, _userdata, message):
        if message.retain:
            return
        now = monotonic()
        fields = message.payload.splitlines()
        if len(fields) != 1:
            self.failure = f'Telemetry sai định dạng trên {message.topic}.'
            return
        payload = fields[0]
        if message.topic == DRIVE_TOPIC and payload.startswith(b'TEST,'):
            prefix = f'TEST,{self.token},'.encode('ascii')
            if payload.startswith(prefix):
                reply = payload[len(prefix):]
                if reply == b'ARMED':
                    self.armed = True
                elif reply != b'REJECTED' or self.rejection is None:
                    self.rejection = reply.decode('ascii', errors='replace')
            return
        try:
            tag, *values = payload.split(b',')
            if message.topic == ENCODER_TOPIC and tag == b'ENC' and len(values) == 2:
                self.pending_ticks = now, tuple(map(int, values))
                self.pending_yaw = None
            elif message.topic == IMU_TOPIC and tag == b'IMU' and len(values) == 1:
                if values[0] in (b'OFF', b'CAL'):
                    raise ValueError('MPU chưa sẵn sàng')
                yaw = int(values[0]) / 100.0
                if not -180.0 <= yaw < 180.0:
                    raise ValueError('yaw ngoài phạm vi')
                self.pending_yaw = (now, yaw) if self.pending_ticks is not None else None
            elif message.topic == DRIVE_TOPIC and tag == b'PWM' and len(values) == 3:
                left, right, _heading = map(int, values)
                if not (0 <= left <= 1000 and 0 <= right <= 1000 and _heading in (0, 1)):
                    raise ValueError('PWM ngoài phạm vi')
                if self.pending_yaw is not None:
                    encoder_at, ticks = self.pending_ticks
                    yaw_at, yaw = self.pending_yaw
                    if now - encoder_at <= TELEMETRY_BUNDLE_S:
                        self.record(Sample(yaw_at, now, yaw, ticks, (left, right)))
                self.pending_ticks = self.pending_yaw = None
            else:
                raise ValueError('tiền tố hoặc số trường sai')
        except ValueError as error:
            self.failure = f'Telemetry không dùng được trên {message.topic}: {error}.'

    def record(self, sample):
        previous, self.sample = self.sample, sample
        if any(sample.pwm):
            self.still_since = None
        elif (self.still_since is None or previous is None or sample.ticks != previous.ticks
              or sample.received - previous.received > STALE_S):
            self.still_since = sample.received
        prefix = self.trial.identifiers if self.trial else ('', '', '', '', '')
        self.telemetry.writerow((*prefix, self.phase, sample.yaw_at, sample.received, sample.yaw,
                                 *sample.ticks, *(value / 10.0 for value in sample.pwm)))
        if self.trial is not None:
            self.trial.samples.append(sample)

    def send(self, command, qos=0):
        receipt = self.client.publish(COMMAND_TOPIC, f'TEST,{self.token},{command}', qos=qos)
        if receipt.rc != mqtt.MQTT_ERR_SUCCESS:
            raise CalibrationError(f'MQTT không gửi được {command}: {receipt.rc}')
        return receipt

    def stop(self):
        self.last_stop = monotonic()
        return self.send('DRIVE,0,1', qos=1)

    def poll(self, timeout=NETWORK_STEP_S, *, require_sample=True):
        rc = self.client.loop(timeout=timeout)
        if rc != mqtt.MQTT_ERR_SUCCESS:
            raise CalibrationError(f'Mất kết nối MQTT: {rc}')
        if self.rejection is not None:
            raise CalibrationError(self.rejection)
        if self.failure is not None:
            raise CalibrationError(self.failure)
        if require_sample and (self.sample is None or monotonic() - self.sample.received > STALE_S):
            raise CalibrationError('Mất telemetry encoder/MPU/PWM quá 0,5 s.')
        if (self.trial is not None
                and abs(angle_change(self.sample.yaw, self.trial.baseline.yaw)) >= MAX_ANGLE_DEG):
            raise CalibrationError('Đã đạt giới hạn góc quan sát 30°. Dừng phép đo.')

    def wait_still(self, after, *, require_sample=True):
        deadline = monotonic() + WAIT_S
        while monotonic() < deadline:
            if self.armed and monotonic() - self.last_stop >= STOP_REFRESH_S:
                self.stop()
            self.poll(require_sample=require_sample or self.sample is not None)
            if (self.still_since is not None
                    and self.sample.received - max(after, self.still_since) >= STILL_S):
                return self.sample
            if self.sample is None and self.ready and monotonic() > after + STALE_S:
                raise CalibrationError('Không nhận được bộ telemetry TEL2 đầy đủ trong 0,5 s.')
        raise CalibrationError('Chưa xác nhận được xe đứng yên.')

    def arm(self):
        deadline = monotonic() + WAIT_S
        while not self.ready:
            if monotonic() >= deadline:
                raise CalibrationError('Hết thời gian đăng ký MQTT.')
            self.poll(require_sample=False)
        self.wait_still(monotonic(), require_sample=False)
        self.arm_requested = True
        self.send('ARM', qos=1)
        deadline = monotonic() + WAIT_S
        while not self.armed:
            if monotonic() >= deadline:
                raise CalibrationError('Bridge chưa xác nhận ARM. Kiểm tra --allow-auto và PIV?.')
            self.poll()

    def run_pulse(self, trial):
        self.phase = 'ready'
        # Canh mẫu TEL2 kế tiếp vào khoảng giữa xung để dễ thấy PWM thực.
        start_at = trial.baseline.received + TELEMETRY_PERIOD_S - trial.length_ms / 2000.0
        while monotonic() < start_at:
            self.poll(min(NETWORK_STEP_S, max(0.0, start_at - monotonic())))
        if any(self.sample.pwm) or self.sample.ticks != trial.baseline.ticks or self.still_since is None:
            raise CalibrationError('Xe đã chuyển động sau khi xác nhận đứng yên.')
        trial.baseline = self.sample
        self.trial = trial
        self.phase = 'pulse'
        trial.started = monotonic()
        end_at = trial.started + trial.length_ms / 1000.0
        next_send = trial.started
        while (now := monotonic()) < end_at:
            if now >= next_send:
                self.send(f'DRIVE,{trial.direction},{trial.pwm}')
                next_send += REPEAT_S
                if next_send <= now:  # Bỏ lượt đã trễ, tránh dồn lệnh.
                    next_send = now + REPEAT_S
            remaining = min(next_send, end_at) - monotonic()
            if remaining > 0:
                self.poll(min(NETWORK_STEP_S, remaining))
        trial.stop_sample = self.sample
        trial.stop_sent = monotonic()
        self.stop()
        self.phase = 'braking'
        trial.settled = self.wait_still(trial.stop_sent)
        self.trial = None

    def close(self):
        if not self.arm_requested:
            return
        try:
            if self.trial is not None and self.trial.stop_sent is None:
                self.trial.stop_sample = self.sample
                self.trial.stop_sent = monotonic()
            self.phase = 'cleanup'
            self.stop()
        except (CalibrationError, OSError) as error:
            print(f'Không gửi được STOP: {error}', flush=True)
        try:
            end = self.send('END', qos=1)
            deadline = monotonic() + STOP_REFRESH_S
            while not end.is_published() and monotonic() < deadline:
                if self.client.loop(timeout=NETWORK_STEP_S) != mqtt.MQTT_ERR_SUCCESS:
                    break
            if not end.is_published():
                print('Chưa nhận ACK MQTT cho END.', flush=True)
        except (CalibrationError, OSError) as error:
            print(f'Không kết thúc được phiên MQTT: {error}', flush=True)


def pretty(value):
    return '—' if value is None else f'{value:+.2f}'


def print_trial(row):
    moved = row['moved']
    status = row['error'] or ('quay' if moved else '≤ 1°' if moved is not None else 'thiếu mẫu')
    print(f"{row['trial']:>3} | {row['direction']} | {row['requested_pwm_pct']:>2}% | "
          f"{row['requested_ms']:>3} | {pretty(row['yaw_at_stop_deg']):>7} | "
          f"{pretty(row['yaw_at_first_zero_deg']):>7} | {pretty(row['yaw_settled_deg']):>7} | "
          f"{pretty(row['coast_deg']):>6} | {pretty(row['rate_deg_s']):>7} | "
          f"{pretty(row['total_deg']):>6} | {status}", flush=True)
    if row['rate_deg_s'] is not None:
        print(f"    MPU trước 0%: {row['rate_start_yaw_deg']:+.2f}° @ {row['rate_start_mono_s']:.3f}s"
              f" → {row['rate_end_yaw_deg']:+.2f}° @ {row['rate_end_mono_s']:.3f}s", flush=True)


def print_summary(results, levels, lengths):
    print('\nPWM | ms | hướng 5: số lần, |góc| TB | hướng 6: số lần, |góc| TB')
    passed = {length: [] for length in lengths}
    for level, length in product(levels, lengths):
        groups = [[row for row in results if row['direction'] == direction and row['status'] == 'ok'
                   and row['requested_pwm_pct'] == level and row['requested_ms'] == length]
                  for direction in (5, 6)]
        report = []
        for group in groups:
            angles = [abs(row['total_deg']) for row in group]
            average = f'{mean(angles):.2f}°' if angles else '—'
            report.append(f'{sum(row["moved"] for row in group)}/{len(group)} · {average}')
        print(f'{level:>2}% | {length:>3} | {report[0]:>18} | {report[1]:>18}')
        if all(len(group) == REPEATS and all(row['moved'] for row in group) for group in groups):
            passed[length].append(level)
    for length, levels_ok in passed.items():
        output = f'{min(levels_ok)}%' if levels_ok else 'chưa xác định'
        print(f'PWM thấp nhất đạt 3/3 ở cả hai hướng với xung {length} ms: {output}.')
    choices = [min(levels_ok) for levels_ok in passed.values() if levels_ok]
    if choices:
        print(f'PWM thấp nhất đạt trong các tổ hợp đã đo: {min(choices)}%.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='192.168.1.17', help='IP broker MQTT trên Pi.')
    parser.add_argument('--port', default=1883, type=int)
    parser.add_argument('--pwm', nargs='+', type=int, choices=PWM_LEVELS, default=PWM_LEVELS)
    parser.add_argument('--ms', nargs='+', type=int, choices=PULSE_LENGTHS_MS, default=PULSE_LENGTHS_MS)
    args = parser.parse_args()
    levels, lengths = sorted(set(args.pwm)), sorted(set(args.ms))
    print(f'Sẽ đo {2 * len(levels) * len(lengths) * REPEATS} xung hướng 5/6. '
          'Đặt xe ở chỗ trống và đóng GUI điều khiển. Ctrl+C để dừng.', flush=True)
    password = getpass('Mật khẩu MQTT của qtcar: ')
    if hasattr(mqtt, 'CallbackAPIVersion'):
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    else:
        client = mqtt.Client()
    client.username_pw_set('qtcar', password)

    log_dir = Path(__file__).resolve().parents[1] / 'log'
    log_dir.mkdir(exist_ok=True)
    stem = f'calib_pivot_{token_hex(5)}'
    telemetry_path, result_path = (log_dir / f'{stem}_{name}.csv' for name in ('telemetry', 'summary'))
    results = []
    exit_code = 0
    with (telemetry_path.open('x', newline='', encoding='utf-8', buffering=1) as samples_file,
          result_path.open('x', newline='', encoding='utf-8', buffering=1) as results_file):
        telemetry = csv.writer(samples_file)
        telemetry.writerow(TELEMETRY_COLUMNS)
        summaries = csv.DictWriter(results_file, fieldnames=RESULT_COLUMNS)
        summaries.writeheader()
        calibrator = Calibrator(client, telemetry)
        trial = None
        try:
            client.connect(args.host, args.port, keepalive=15)
            calibrator.arm()
            print('Lượt | H | PWM |  ms |   yaw STOP | yaw 0% | yaw yên |    dư | °/s MPU |   tổng | kết quả')
            combinations = product((5, 6), levels, lengths, range(1, REPEATS + 1))
            for number, (direction, pwm, length, repeat) in enumerate(combinations, 1):
                calibrator.phase = 'ready'
                baseline = calibrator.wait_still(monotonic())
                trial = Trial(number, direction, pwm, length, repeat, baseline)
                calibrator.run_pulse(trial)
                row = trial.result()
                summaries.writerow(row)
                results.append(row)
                print_trial(row)
                trial = None
        except (CalibrationError, OSError, KeyboardInterrupt) as error:
            exit_code = 130 if isinstance(error, KeyboardInterrupt) else 1
            reason = str(error) or 'Ctrl+C'
            if trial is not None:
                trial.error = reason
        finally:
            calibrator.close()
            client.disconnect()
        if exit_code:
            print(f'Dừng phép đo: {reason}', flush=True)
        if trial is not None and trial.error:
            row = trial.result()
            summaries.writerow(row)
            results.append(row)
            print_trial(row)
    print_summary(results, levels, lengths)
    print(f'\nTelemetry: {telemetry_path}\nTổng hợp:  {result_path}')
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
