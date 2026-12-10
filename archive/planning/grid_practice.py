from collections import deque
import heapq
import math


def is_walkable(grid, row, col):
    rows = len(grid)
    cols = len(grid[0])

    # Nếu hàng hoặc cột nằm ngoài bản đồ.
    if (row < 0 or row >= rows or col >= cols or col < 0):  # Kiểm tra biên trước khi đọc grid. Python chấp nhận chỉ số âm.
        return False

    # Nếu ô này là vật cản.
    if (grid[row][col] == 1):
        return False

    return True


def get_neighbors(grid, row, col, *, allow_diagonal=False):
    neighbors = []

    directions = [
        (-1, 0), #tiến
        (1, 0), #lùi
        (0, -1), #rẽ trái
        (0, 1), #rẽ phải
    ]

    for dr, dc in directions:
        next_row = dr + row
        next_col = dc + col

        if is_walkable(grid, next_row, next_col):
            neighbors.append((next_row, next_col))

    if allow_diagonal:  # Cần hai ô cạnh cùng trống để đi chéo không cắt góc.
        for dr, dc in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
            if (is_walkable(grid, row + dr, col + dc)
                    and is_walkable(grid, row + dr, col)
                    and is_walkable(grid, row, col + dc)):
                neighbors.append((row + dr, col + dc))
    return neighbors


def reconstruct_path(came_from, goal):
    if goal not in came_from:
        return []  # Không tìm thấy đường đi tới đích

    path = []
    current = goal

    while current is not None:
        path.append(current)
        current = came_from.get(current)    # Tra ô cha cho đến khi về tới mốc None.

    path.reverse()
    return path


def bfs_path(grid, start, goal):
    if not is_walkable(grid, *start):
        return None
    
    if not is_walkable(grid,*goal):
        return None
    
    queue = deque([start])
    visited = {start}
    came_from = {start: None}

    while queue:
        current = queue.popleft()  # BFS xét theo số bước tăng dần nhờ hàng đợi FIFO.
        print("Dang xet", current)

        if current == goal:
            path = reconstruct_path(came_from, goal)
            return path
        
        row, col = current

        for neighbor in get_neighbors(grid, row, col):
            if neighbor not in visited:
                visited.add(neighbor)
                came_from[neighbor] = current
                queue.append(neighbor)
    return None


def manhattan(a, b):
    row_a, col_a = a
    row_b, col_b = b
    return abs(row_a - row_b) + abs(col_a - col_b)  # Số bước ước lượng khi đi bốn hướng.


DIAGONAL_COST = math.sqrt(2.0)


def octile(a, b):
    row_delta = abs(a[0] - b[0])
    col_delta = abs(a[1] - b[1])
    return max(row_delta, col_delta) + (DIAGONAL_COST - 1.0) * min(row_delta, col_delta)  # Chi phí ước lượng khi bước chéo có giá căn 2.


def astar_path(grid, start, goal, *, allow_diagonal=False):
    if not is_walkable(grid, *start) or not is_walkable(grid, *goal):
        return None

    heuristic = octile if allow_diagonal else manhattan
    frontier = []
    heapq.heappush(frontier, (heuristic(start, goal), 0, start))

    g_score = {start: 0}  # Chi phí tốt nhất đã biết từ điểm đầu tới từng ô.
    came_from = {start: None}

    while frontier:
        _, steps, current = heapq.heappop(frontier)

        if steps != g_score[current]:  # Bỏ bản ghi cũ nếu đã tìm thấy đường rẻ hơn.
            continue

        if current == goal:
            return reconstruct_path(came_from, goal)

        for neighbor in get_neighbors(grid, *current, allow_diagonal=allow_diagonal):
            nr, nc = neighbor
            diagonal = nr != current[0] and nc != current[1]
            new_steps = steps + (DIAGONAL_COST if diagonal else 1)

            if new_steps < g_score.get(neighbor, float('inf')):  # Chỉ đổi ô cha khi đường mới có chi phí thấp hơn.
                g_score[neighbor] = new_steps
                came_from[neighbor] = current
                priority = new_steps + heuristic(neighbor, goal)
                heapq.heappush(frontier, (priority, new_steps, neighbor))

    return None


def inflate_obstacles(grid, *, radius_cells=None):
    expanded = [row.copy() for row in grid]  # Sao chép để giữ lưới gốc trước khi thêm vùng đệm.
    rows, cols = len(grid), len(grid[0])
    if radius_cells is None:
        offsets = [(dr, dc) for dr in (-1, 0, 1) for dc in (-1, 0, 1)]
    else:
        # Map edges also bound the known free area.
        border = max(0, math.ceil(radius_cells - 0.5))
        if 2 * border >= min(rows, cols):
            return [[1] * cols for _ in range(rows)]
        if border:
            for row in range(rows):
                if row < border or row >= rows - border:
                    expanded[row] = [1] * cols
                else:
                    expanded[row][:border] = [1] * border
                    expanded[row][-border:] = [1] * border
        reach = math.floor(radius_cells)
        offsets = [(dr, dc) for dr in range(-reach, reach + 1)
                   for dc in range(-reach, reach + 1) if math.hypot(dr, dc) <= radius_cells]

    for row in range(rows):
        for col in range(cols):
            if grid[row][col] == 1:
                for dr, dc in offsets:
                    r, c = row + dr, col + dc
                    if 0 <= r < rows and 0 <= c < cols:
                        expanded[r][c] = 1

    return expanded


def turn_waypoints(path):
    if path is None or len(path) <= 2:
        return path

    waypoints = [path[0]]

    for i in range(1, len(path) - 1):
        prev_row, prev_col = path[i - 1]
        row, col = path[i]
        next_row, next_col = path[i + 1]

        incoming = (row - prev_row, col - prev_col)
        outgoing = (next_row - row, next_col - col)

        if incoming != outgoing:  # Chỉ giữ ô giữa tại chỗ đổi hướng.
            waypoints.append(path[i])

    waypoints.append(path[-1])
    return waypoints


def waypoints_to_xy(waypoints, origin, cell_size_m):
    if waypoints is None:
        return None

    origin_row, origin_col = origin
    points_xy = []

    for row, col in waypoints:
        x = (col - origin_col) * cell_size_m
        y = (origin_row - row) * cell_size_m  # Hàng tăng xuống dưới, y tăng lên trên.
        points_xy.append((x, y))

    return points_xy


def xy_to_cell(x_m, y_m, origin, cell_size_m):
    origin_row, origin_col = origin
    row = origin_row - round(y_m / cell_size_m)  # Tọa độ mét của demo được làm tròn sang ô gần nhất.
    col = origin_col + round(x_m / cell_size_m)
    return row, col


def path_segments(points_xy):
    segments = []

    for start, end in zip(points_xy, points_xy[1:]):
        x1, y1 = start
        x2, y2 = end
        dx = x2 - x1
        dy = y2 - y1

        distance_m = math.hypot(dx, dy)  # Độ dài đoạn. atan2 ở dòng sau cho hướng.
        heading_deg = math.degrees(math.atan2(dy, dx))
        segments.append((distance_m, heading_deg))

    return segments


def drive_plan(segments, initial_heading_deg):
    plan = []
    current_heading = initial_heading_deg

    for distance_m, target_heading in segments:
        turn_deg = (target_heading - current_heading + 180) % 360 - 180  # Góc xoay tương đối, đưa về khoảng [-180°, 180°).
        plan.append((turn_deg, distance_m))
        current_heading = target_heading

    return plan


def plan_route(grid, start, goal, cell_size_m, initial_heading_deg):
    expanded_grid = inflate_obstacles(grid)
    path = astar_path(expanded_grid, start, goal)

    if path is None:
        return None

    waypoints = turn_waypoints(path)
    points_xy = waypoints_to_xy(waypoints, start, cell_size_m)
    return drive_plan(path_segments(points_xy), initial_heading_deg)


def main():
    grid = [
        [0, 0, 0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0, 0, 0],
    ]

    grid[3][3] = 1

    for row in grid:
        print(row)

    print("Lân cận của (0, 0):", get_neighbors(grid, 0, 0))

    start = (3, 0)
    goal = (2, 3)

    frontier = []

    for neighbor in get_neighbors(grid, *start):
        g = 1  # Mỗi ô lân cận cách điểm xuất phát đúng một bước
        h = manhattan(neighbor, goal)
        heapq.heappush(frontier, (g + h, neighbor))

    while frontier:
        score, cell = heapq.heappop(frontier)
        print("Ô được lấy ra:", cell, "| điểm:", score)      

    path = astar_path(grid, start, goal)

    if path is None:
        print("khong co duong")
    else:
        print("duong di: ", path)
        print("so buoc: ", len(path) - 1)

    expanded_grid = inflate_obstacles(grid)
    expanded_path = astar_path(expanded_grid, start, goal)

    if expanded_path is None:
        print("Không có đường sau khi thêm vùng đệm")
    else:
        print("Đường có vùng đệm:", expanded_path)
        print("Số bước có vùng đệm:", len(expanded_path) - 1)

    print("Các điểm rẽ:", turn_waypoints(expanded_path))
    waypoints = turn_waypoints(expanded_path)
    print("Điểm rẽ theo mét:", waypoints_to_xy(waypoints, start, 0.2))

    points_xy = waypoints_to_xy(turn_waypoints(expanded_path), start, 0.2)

    if points_xy is not None:
        for distance_m, heading_deg in path_segments(points_xy):
            print(f"Đi {distance_m:.2f} m, hướng {heading_deg:+.0f}°")
        for turn_deg, distance_m in drive_plan(path_segments(points_xy), 0):
            print(f"Xoay {turn_deg:+.0f}°, rồi đi {distance_m:.2f} m")

    plan = plan_route(grid, (3, 0), (3, 6), 0.2, 0)

    if plan is None:
        print("Không có đường sau khi thêm vùng đệm")
    else:
        for turn_deg, distance_m in plan:
            print(f"Xoay {turn_deg:+.0f}°, rồi đi {distance_m:.2f} m")


if __name__ == "__main__":
    main()
