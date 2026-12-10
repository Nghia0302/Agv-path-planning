#!/usr/bin/env bash
set -euo pipefail

if (( EUID != 0 )) || [[ ! ${SUDO_USER:-} =~ ^[a-z_][a-z0-9_-]*$ || ${SUDO_USER:-} == root ]]; then
    printf '%s\n' 'Trên Pi, chạy sudo bash ~/install_battery_service.sh từ tài khoản zeus.' >&2
    exit 1
fi

if [[ ! -c /dev/i2c-1 ]] || ! getent group i2c >/dev/null; then
    printf '%s\n' 'Cần bật I²C bus 1 của UPS HAT (B) trên Pi.' >&2
    exit 1
fi

if ! /usr/bin/python3 -c 'import paho.mqtt.client, smbus'; then
    printf '%s\n' 'Pi cần các gói python3-paho-mqtt và python3-smbus.' >&2
    exit 1
fi

read -r -s -p 'Mật khẩu MQTT của qtcar: ' password
printf '\n'
if [[ -z "$password" ]]; then
    printf '%s\n' 'Mật khẩu MQTT đang trống.' >&2
    exit 1
fi

install -d -m 0755 /usr/local/lib/retocar-battery
install -d -m 0700 /etc/retocar-battery
telemetry_file=$(mktemp /usr/local/lib/retocar-battery/telemetry.XXXXXX)
trap 'rm -f -- "$telemetry_file" "${password_file:-}"' EXIT
cat > "$telemetry_file" <<'PYTHON'
"""Đọc mức pin Waveshare UPS HAT (B) qua I²C và gửi lên GUI."""

import argparse
import getpass
import os
from pathlib import Path
import sys
import time

import paho.mqtt.client as mqtt


INA219_ADDRESS = 0x42
INA219_BUS_VOLTAGE_REGISTER = 0x02
INA219_BUS_VOLTAGE_LSB_V = 0.004
# Hai mốc ước lượng phần trăm trong chương trình mẫu UPS HAT (B) của Waveshare.
EMPTY_VOLTAGE = 6.0
FULL_VOLTAGE = 8.4
BATTERY_TOPIC = 'car/telemetry/battery'
POLL_INTERVAL_S = 2.0


def read_battery(bus):
    data = bus.read_i2c_block_data(INA219_ADDRESS, INA219_BUS_VOLTAGE_REGISTER, 2)
    if len(data) != 2:
        raise OSError('INA219 trả thiếu byte khi đọc điện áp.')
    register = int.from_bytes(bytes(data), 'big')
    voltage = (register >> 3) * INA219_BUS_VOLTAGE_LSB_V  # Bỏ bit trạng thái rồi đổi số đếm sang volt.
    if not 0.0 < voltage <= 26.0:
        raise ValueError(f'Điện áp INA219 ngoài phạm vi đọc: {voltage:.3f} V.')
    ratio = (voltage - EMPTY_VOLTAGE) / (FULL_VOLTAGE - EMPTY_VOLTAGE)
    percent = round(100 * max(0.0, min(1.0, ratio)))
    return voltage, percent


def on_connect(client, userdata, flags, reason_code, properties=None):
    if reason_code == 0:
        print(f'Đã kết nối MQTT, gửi lên {BATTERY_TOPIC}.', flush=True)
    else:
        print(f'Broker từ chối đăng nhập: {reason_code}', file=sys.stderr, flush=True)


def publish_battery(bus, host, port):
    if hasattr(mqtt, 'CallbackAPIVersion'):
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    else:
        client = mqtt.Client()
    credentials_dir = os.environ.get('CREDENTIALS_DIRECTORY')
    if credentials_dir:
        password = (Path(credentials_dir) / 'mqtt-password').read_text(encoding='utf-8')
    else:
        password = os.environ.get('CAR_MQTT_PASSWORD')
        if password is None:
            password = getpass.getpass('Mật khẩu MQTT của qtcar: ')
    client.username_pw_set('qtcar', password)
    client.on_connect = on_connect
    client.connect_async(host, port, 60)
    client.loop_start()

    last_error = None
    last_percent = None
    try:
        while True:
            try:
                voltage, percent = read_battery(bus)
            except (OSError, ValueError) as error:
                if str(error) != last_error:
                    print(f'Chưa đọc được UPS HAT (B): {error}',
                          file=sys.stderr, flush=True)
                    last_error = str(error)
            else:
                last_error = None
                if client.is_connected():
                    result = client.publish(BATTERY_TOPIC, str(percent), qos=0, retain=False)  # Gửi phần trăm pin cho giao diện.
                    if result.rc == mqtt.MQTT_ERR_SUCCESS and percent != last_percent:
                        print(f'UPS HAT (B): {voltage:.3f} V, nguồn: {percent}%', flush=True)
                        last_percent = percent
            time.sleep(POLL_INTERVAL_S)
    except KeyboardInterrupt:
        pass
    finally:
        client.disconnect()
        client.loop_stop()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bus', type=int, default=1, help='Số bus I²C, mặc định là 1.')
    parser.add_argument('--host', default='127.0.0.1', help='Địa chỉ Mosquitto.')
    parser.add_argument('--port', type=int, default=1883, help='Cổng Mosquitto.')
    parser.add_argument('--once', action='store_true', help='Đọc I²C một lần và in kết quả.')
    args = parser.parse_args(argv)
    if args.bus < 0 or not 1 <= args.port <= 65535:
        parser.error('Số bus I²C hoặc cổng MQTT sai phạm vi.')

    try:
        from smbus import SMBus
    except ImportError:
        print('Pi cần gói python3-smbus để đọc I²C.', file=sys.stderr)
        return 1

    try:
        bus = SMBus(args.bus)
    except OSError as error:
        print(f'Không mở được /dev/i2c-{args.bus}: {error}', file=sys.stderr)
        return 1

    try:
        if args.once:
            voltage, percent = read_battery(bus)
            print(f'UPS HAT (B): {voltage:.3f} V, nguồn: {percent}%')
        else:
            publish_battery(bus, args.host, args.port)
    except (OSError, ValueError) as error:
        print(f'Chưa đọc được UPS HAT (B): {error}', file=sys.stderr)
        return 1
    finally:
        bus.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
PYTHON
chmod 0644 "$telemetry_file"
mv -f -- "$telemetry_file" /usr/local/lib/retocar-battery/telemetry.py

password_file=$(mktemp /etc/retocar-battery/mqtt-password.XXXXXX)
printf '%s' "$password" > "$password_file"
unset password
mv -f -- "$password_file" /etc/retocar-battery/mqtt-password

cat > /etc/systemd/system/retocar-battery.service <<EOF
[Unit]
Description=RetoCar UPS battery telemetry
Wants=mosquitto.service
After=mosquitto.service

[Service]
Type=simple
User=$SUDO_USER
SupplementaryGroups=i2c
LoadCredential=mqtt-password:/etc/retocar-battery/mqtt-password
ExecStart=/usr/bin/python3 -u /usr/local/lib/retocar-battery/telemetry.py
Restart=on-failure
RestartSec=3
NoNewPrivileges=true

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable retocar-battery.service
systemctl restart retocar-battery.service
systemctl --no-pager status retocar-battery.service
