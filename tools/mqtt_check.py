import getpass
import paho.mqtt.client as mqtt


def on_connect(client, userdata, flags, rc):
    if rc == 0:
        print("Đã đăng nhập broker trên Pi")
    else:
        print(f"Broker từ chối kết nối, mã lỗi: {rc}")

    client.disconnect()  # Kết thúc ngay sau khi biết kết quả đăng nhập.


password = getpass.getpass("Mật khẩu MQTT của qtcar: ")

client = mqtt.Client()
client.username_pw_set("qtcar", password)
client.on_connect = on_connect

try:
    client.connect("192.168.1.10", 1883, 60)
    client.loop_forever()
except OSError as error:
    print(f"Lỗi kết nối mạng: {error}")
except KeyboardInterrupt:
    client.disconnect()