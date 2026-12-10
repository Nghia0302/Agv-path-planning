# Khởi động xe ROS 2

## Chạy xe trên map đã lưu

Map đang test là `phong_cua_dong_01.yaml`. Mỗi mục **Pi** dùng một tab SSH riêng (`ssh zeus@192.168.1.17`). Tắt các tab SLAM/mapping trước khi mở AMCL.

### 1. Pi · STM32 và MQTT

Bật nguồn xe, cắm USB STM32 vào Pi.

```bash
sudo systemctl start mosquitto
python3 ~/mqtt_listen_manual.py --port /dev/ttyACM0 --allow-auto
```

### 2. Pi · LiDAR

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_car_ws/install/setup.bash
ros2 launch car_bringup lidar_c1.launch.py serial_port:=/dev/ttyUSB0
```

### 3. Pi · Relay scan

```bash
source /opt/ros/jazzy/setup.bash
ros2 run topic_tools relay /scan /scan_live
```

### 4. Pi · TF LiDAR

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ~/car_auto_pi_20261209/src/car_bringup/launch/lidar_tf.launch.py
```

### 5. Pi · Odometry

```bash
source /opt/ros/jazzy/setup.bash
python3 ~/car_auto_pi_20261209/src/car_bringup/car_bringup/odometry_node.py --ros-args \
  -p mqtt_host:=127.0.0.1 -p wheel_diameter_m:=0.083 -p wheel_separation_m:=0.30
```

### 6. Pi · AMCL và map

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ~/car_auto_pi_20261209/localization_clean.launch.py \
  map:="$HOME/car_auto_pi_20261209/maps/phong_cua_dong_01.yaml" scan:=/scan_live
```

Đợi AMCL báo **active**.

### 7. Ubuntu WSL · Mở GUI

```bash
ssh -XC -S none zeus@192.168.1.17 \
  'source /opt/ros/jazzy/setup.bash && exec python3 ~/car_auto_pi_20261209/gui/qt_goal_sender.py'
```

Nhập **`127.0.0.1`** và mật khẩu MQTT của `qtcar`. Bridge và odometry cũng dùng mật khẩu này.

### 8. Test AUTO

**Đặt lại vị trí** → đợi **Định vị: map → base_link** ổn định → **AUTO** → nhập **X/Y** → **Xem tuyến** → **Chạy AUTO**.
