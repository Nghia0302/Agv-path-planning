# Hồ sơ lưu trữ GĐ1

Chuyển ngày 2026-12-10. Giữ nguyên tên và nội dung các file đã chuyển để mở lại khi cần.

| Đường dẫn | Lý do lưu |
| --- | --- |
| previews/ | Ảnh xem trước cho các bản vá map, giữ để đối chiếu và làm báo cáo. |
| maps/khu_rong_v2.{yaml,pgm} | Cặp map thử có ảnh trùng bản dự phòng khu_rong_clean. |
| maps/khu_rong_vet_do_scan84.{yaml,pgm} | Cặp map thử từ lần kiểm tra 84 scan. |
| planning/ | Planner ROS cũ, map mẫu và bài thử lưới 7×7. |
| slam_mapping/slam_live.yaml | Cấu hình thử SLAM trực tiếp trên /scan_live trước luồng lọc scan. |
| slam_localization/ | Launch, cấu hình và hai cặp pose graph của chế độ định vị thay thế bằng SLAM Toolbox. |

Chạy bộ thử lưới từ gốc repo:

~~~bash
python3 archive/planning/route_request.py
~~~

Sau khi nạp môi trường ROS 2, mở riêng chế độ SLAM Toolbox localization:

~~~bash
ros2 launch ./archive/slam_localization/localization.launch.py
~~~

Để thử cặp graph cũ, thêm pose_graph:=maps/khu_rong_thu_01. Đường dẫn tương đối của tham số được tính từ thư mục chứa launch. Dừng AMCL và mapping trước khi chạy chế độ này.
