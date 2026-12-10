from grid_practice import plan_route, xy_to_cell


grid = [[0] * 7 for _ in range(7)]
grid[3][3] = 1

start = (3, 0)
cell_size_m = 0.2

x_m = float(input("X (m): "))  # Nhập đích theo mét so với gốc của bản đồ mẫu.
y_m = float(input("Y (m): "))
goal = xy_to_cell(x_m, y_m, start, cell_size_m)

print("Ô đích:", goal)
plan = plan_route(grid, start, goal, cell_size_m, 0)  # Tạo các cặp góc xoay và quãng đường để in ra.

if plan is None:
    print("Không tìm được đường tới ô đích")
else:
    for turn_deg, distance_m in plan:
        print(f"Xoay {turn_deg:+.0f}°, rồi đi {distance_m:.2f} m")