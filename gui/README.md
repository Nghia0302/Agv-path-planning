# GUI điều khiển xe

Mở GUI từ terminal Ubuntu WSL trong VS Code theo [README chính](../README.md#chạy-xe-trên-map-đã-lưu). README chính cũng có lệnh mở qua SSH X11 khi cần. MANUAL dùng W/A/S/D hoặc giữ nút điều hướng. Thả nút để dừng.

## Pin UPS HAT (B)

Trên Pi, cài một lần dịch vụ `retocar-battery`. Từ WSL, thay địa chỉ bên dưới
bằng IP Pi đang dùng nếu đã đổi Wi-Fi.

~~~bash
scp ~/ros2_car_ws/install_battery_service.sh zeus@192.168.1.17:~/
ssh -t zeus@192.168.1.17 'sudo bash ~/install_battery_service.sh'
~~~

Nhập mật khẩu MQTT của `qtcar` khi trình cài hỏi. Từ lần sau Pi tự gửi phần
trăm pin khi khởi động và GUI hiện `nguồn: …%` sau khi kết nối MQTT. Nếu cần
kiểm tra lần cài đầu, xem `sudo journalctl -u retocar-battery -n 20 --no-pager`
trên Pi.
