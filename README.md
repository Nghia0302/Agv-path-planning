# Khởi động xe ROS 2

## Cây thư mục

| Thư mục | Nội dung |
| --- | --- |
| `config/`, `launch/` | Cấu hình và launch của dự án |
| `gui/`, `pi/` | GUI chạy trong WSL và bridge STM32 chạy trên Pi |
| `car_nav/`, `tests/` | Các module AUTO và kiểm tra kết quả so với GĐ1 |
| `src/` | Package ROS 2, driver LiDAR, TF và odometry |
| `mapping/`, `maps/` | Công cụ xử lý bản đồ và map đang dùng |
| `tools/`, `archive/` | Công cụ kiểm tra và hồ sơ thử nghiệm cũ |

## Chuẩn bị trên Pi

Từ terminal Ubuntu WSL trong VS Code, chép workspace GĐ2 vào thư mục riêng trên Pi. Làm lại bước chép khi cập nhật code trên Pi.

~~~bash
cd ~/ros2_car_ws
ssh zeus@192.168.1.17 'mkdir -p ~/agv_path_planning_gd2'
scp -r car_nav config gui launch mapping maps pi src zeus@192.168.1.17:~/agv_path_planning_gd2/
~~~

Build trên Pi ở lần đầu hoặc khi cập nhật `src/`.

~~~bash
cd ~/agv_path_planning_gd2
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src
~~~

## Chạy xe trên map đã lưu

Map đang dùng là `phong_cua_dong_01.yaml`. Mỗi mục **Pi** dùng một tab SSH riêng. Dừng các phiên SLAM/mapping trước khi mở AMCL.

### 1. Pi · STM32 và MQTT

Bật nguồn xe, cắm USB STM32 vào Pi.

~~~bash
sudo systemctl start mosquitto
python3 ~/agv_path_planning_gd2/pi/mqtt_listen_manual.py --port /dev/ttyACM0 --allow-auto
~~~

### 2. Pi · LiDAR

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/agv_path_planning_gd2/install/setup.bash
ros2 launch car_bringup lidar_c1.launch.py serial_port:=/dev/ttyUSB0
~~~

### 3. Pi · Relay scan

~~~bash
source /opt/ros/jazzy/setup.bash
ros2 run topic_tools relay /scan /scan_live
~~~

### 4. Pi · TF LiDAR

~~~bash
source /opt/ros/jazzy/setup.bash
ros2 launch ~/agv_path_planning_gd2/src/car_bringup/launch/lidar_tf.launch.py
~~~

### 5. Pi · Odometry

~~~bash
source /opt/ros/jazzy/setup.bash
python3 ~/agv_path_planning_gd2/src/car_bringup/car_bringup/odometry_node.py --ros-args \
  -p mqtt_host:=127.0.0.1 -p wheel_diameter_m:=0.083 -p wheel_separation_m:=0.30
~~~

### 6. Pi · AMCL và map

~~~bash
source /opt/ros/jazzy/setup.bash
ros2 launch ~/agv_path_planning_gd2/launch/localization_clean.launch.py \
  map:="$HOME/agv_path_planning_gd2/maps/phong_cua_dong_01.yaml" scan:=/scan_live
~~~

Đợi AMCL báo **active**.

### 7. WSL từ VS Code · Mở GUI

Trong terminal Ubuntu WSL, kiểm tra thấy các topic `/map`, `/pose`, `/scan_live` và `/tf` từ Pi.

~~~bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
python3 ~/ros2_car_ws/gui/qt_goal_sender.py
~~~

Nhập **`192.168.1.17`** và mật khẩu MQTT của `qtcar`. Bridge và odometry cũng dùng mật khẩu này.

Nếu WSL chưa thấy topic từ Pi, có thể mở GUI trên Pi qua SSH X11 từ WSL.

~~~bash
ssh -XC -S none zeus@192.168.1.17 \
  'source /opt/ros/jazzy/setup.bash && exec python3 ~/agv_path_planning_gd2/gui/qt_goal_sender.py'
~~~

Với cách SSH X11, nhập **`127.0.0.1`** trong GUI.

### 8. Test xe

**Đặt lại vị trí** → đợi **Định vị: map → base_link** ổn định → thử **MANUAL** ở tốc độ thấp → **AUTO** → nhập đích gần, ở chỗ trống → **Xem tuyến** → **Chạy AUTO** ở tốc độ thấp.

## Kiểm tra offline

Từ gốc workspace, chạy bộ golden với Python, NumPy và SciPy. Bộ test này chạy được khi chưa nạp ROS 2.

~~~bash
cd ~/ros2_car_ws
python3 -m unittest discover -s tests -v
~~~

## Việc để sau đợt sắp xếp workspace

- Tạo lớp vật cản cục bộ từ `/scan_live`, có lọc theo thời gian. Hiện LiDAR dừng xe khi phát hiện vật cản, còn replan tính đường trên map tĩnh.
