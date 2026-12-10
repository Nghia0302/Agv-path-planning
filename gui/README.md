# GUI điều khiển xe

Mở GUI trong Ubuntu WSL.

```bash
source /opt/ros/jazzy/setup.bash
python3 ~/ros2_car_ws/gui/qt_goal_sender.py
```

Nhập IP của Pi và mật khẩu MQTT của `qtcar`. MANUAL dùng W/A/S/D
hoặc giữ nút điều hướng. Thả nút để dừng.

## Pin UPS HAT (B)

Trên Pi, cài một lần dịch vụ `retocar-battery`. Từ WSL, thay địa chỉ bên dưới
bằng IP Pi đang dùng nếu đã đổi Wi-Fi.

```bash
scp ~/ros2_car_ws/install_battery_service.sh zeus@192.168.1.17:~/
ssh -t zeus@192.168.1.17 'sudo bash ~/install_battery_service.sh'
```

Nhập mật khẩu MQTT của `qtcar` khi trình cài hỏi. Từ lần sau Pi tự gửi phần
trăm pin khi khởi động và GUI hiện `nguồn: …%` sau khi kết nối MQTT. Nếu cần
kiểm tra lần cài đầu, xem `sudo journalctl -u retocar-battery -n 20 --no-pager`
trên Pi.

## LiDAR, định vị và AUTO

Xem [README chính](../README.md#chạy-xe-trên-map-đã-lưu) để khởi động
đúng thứ tự trên Pi và WSL, kiểm tra TF, dùng RViz hoặc tạo bản đồ mới.
