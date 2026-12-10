"""Xem trước, đề xuất và áp dụng bản vá PGM/YAML trên bản sao."""

import argparse
import csv
from io import StringIO
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import distance_transform_edt
import yaml

from map_check import DEFAULT_CONFIG, VALUES, clusters, load_config, load_map, png_bytes, write_outputs


def point(value):
    if (not isinstance(value, list) or len(value) != 2
            or any(type(x) not in (int, float) or not math.isfinite(x) for x in value)):
        raise ValueError('Tọa độ điểm phải là [x, y] theo mét.')
    return value


def image_cell(grid, world):
    x, y = grid.local(point(world)) / grid.resolution
    row, col = math.floor(y), math.floor(x)
    rows, cols = grid.cells.shape
    if not (0 <= row < rows and 0 <= col < cols):
        raise ValueError(f'Điểm {world} nằm ngoài map.')
    return col, row


def wall_mask(grid, start, end, thickness):
    if type(thickness) is not int or not 1 <= thickness <= max(grid.cells.shape):
        raise ValueError('thickness_cells phải là số nguyên dương trong kích thước ảnh.')
    first, last = image_cell(grid, start), image_cell(grid, end)
    img = Image.new('L', grid.cells.shape[::-1])
    draw = ImageDraw.Draw(img)
    if first == last:
        col, row = first
        low, high = (thickness - 1) // 2, thickness // 2
        draw.rectangle((col - low, row - low, col + high, row + high), fill=255)
    else:
        draw.line((first, last), fill=255, width=thickness)
    return np.asarray(img) != 0


def rectangle_mask(grid, bounds):
    if not isinstance(bounds, list) or len(bounds) != 4:
        raise ValueError('bounds_m phải là [xmin, ymin, xmax, ymax].')
    low, high = point(bounds[:2]), point(bounds[2:])
    if any(a > b for a, b in zip(low, high)):
        raise ValueError('Tọa độ nhỏ của hình chữ nhật phải đứng trước.')
    image_cell(grid, low)
    image_cell(grid, high)
    rows, cols = np.indices(grid.cells.shape)
    xy = grid.centers(np.stack((rows, cols), axis=-1))
    # Chọn tâm ô trong hình chữ nhật, kể cả tâm đúng biên.
    tolerance = grid.resolution * 1e-8
    return ((xy >= np.asarray(low) - tolerance) & (xy <= np.asarray(high) + tolerance)).all(axis=2)


def edited_map(grid, patch):
    if not isinstance(patch, dict) or not isinstance(patch.get('operations'), list):
        raise ValueError('patch.json cần trường operations là một danh sách.')
    if patch.get('map_sha256', grid.fingerprint) != grid.fingerprint:
        raise ValueError('Bản vá được tạo cho bản đồ khác. Kiểm tra map nguồn.')
    cells = grid.cells.copy()
    for index, op in enumerate(patch['operations'], start=1):
        try:
            kind = op['op']
            if kind in ('erase_rect', 'unknown_rect'):
                select = rectangle_mask(grid, op['bounds_m'])
                value = 254 if kind == 'erase_rect' else 205
            elif kind == 'draw_wall':
                select = wall_mask(grid, op['from_m'], op['to_m'], op['thickness_cells'])
                value = 0
            else:
                raise ValueError(f'Thao tác không hỗ trợ: {kind!r}.')
            if not select.any():
                raise ValueError('Thao tác không chọn được ô nào.')
            cells[select] = value
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f'Thao tác #{index}: {exc}') from exc
    return cells


def parse_evidence(grid, path):
    item = json.loads(path.read_text(encoding='utf-8'))
    if (not isinstance(item, dict) or item.get('schema') != 1
            or item.get('map_sha256') != grid.fingerprint):
        raise ValueError(f'{path}: bằng chứng khác bản đồ hoặc phiên bản JSON.')
    station = point(item['station'][:2])
    total = item['scans']
    if type(total) is not int or total < 1:
        raise ValueError(f'{path}: số scan không hợp lệ.')
    for key, length in (('red', 2), ('near', 2), ('yellow', 3)):
        for data in item[key]:
            if (len(data) != length or any(type(x) is not int for x in data)
                    or not (0 <= data[0] < grid.cells.shape[0]
                            and 0 <= data[1] < grid.cells.shape[1])
                    or (length == 3 and not 1 <= data[2] <= total)):
                raise ValueError(f'{path}: dữ liệu ô {key} không hợp lệ.')
    return station, item


def proposed_walls(grid, mask, settings):
    distance = distance_transform_edt(~mask)
    for group in clusters(mask):
        if len(group) < settings['min_wall_cells']:
            break
        points = grid.centers(group)
        center = points.mean(axis=0)
        delta = points - center
        _, _, axes = np.linalg.svd(delta, full_matrices=False)
        projections = delta @ axes[0]
        if np.max(np.abs(delta @ axes[1])) > settings['max_line_residual_m']:
            continue
        # Đầu mút lấy từ tâm ô bằng chứng để giữ đường trong phạm vi map.
        start, end = points[projections.argmin()].tolist(), points[projections.argmax()].tolist()
        width = settings['wall_thickness_cells']
        touched = wall_mask(grid, start, end, width)
        if np.any(distance[touched] > settings['max_fill_gap_cells']):
            continue
        yield dict(op='draw_wall', from_m=start, to_m=end, thickness_cells=width,
                   evidence_cells=len(group))


def propose(grid, input_paths, settings):
    stations = []
    accepted = []
    blocked_red = np.zeros(grid.cells.shape, dtype=bool)
    green_or_near = set()
    for path in input_paths:
        station, evidence = parse_evidence(grid, path)
        green_or_near.update(map(tuple, evidence['near']))
        if any(math.dist(station, s) < settings['min_separation_m'] for s in stations):
            print(f'Bỏ phiếu từ {path} vì quá gần vị trí đã có; vẫn dùng điểm gần tường để loại ghost.')
            continue
        stations.append(station)
        accepted.append(evidence)
    if len(stations) < settings['min_positions']:
        raise ValueError(f'Cần ít nhất {settings["min_positions"]} vị trí độc lập.')
    for cell in green_or_near:
        blocked_red[cell] = True
    red, yellow = (np.zeros(grid.cells.shape, dtype=np.int32) for _ in range(2))
    for evidence in accepted:
        for cell in set(map(tuple, evidence['red'])):
            red[cell] += 1
        for cell in {(r, c) for r, c, count in evidence['yellow'] if count >= settings['yellow_min_scans']}:
            yellow[cell] += 1
    red = (red >= settings['min_positions']) & (grid.cells == 0) & ~blocked_red
    yellow = (yellow >= settings['min_positions']) & (grid.cells != 0)
    operations = []
    for coords in np.argwhere(red):
        pos = grid.centers(coords).tolist()
        operations.append(dict(op='erase_rect', bounds_m=pos + pos))
    operations.extend(proposed_walls(grid, yellow, settings))
    print(f'{len(stations)} vị trí; {int(red.sum())} ô đỏ và {int(yellow.sum())} ô vàng đủ phiếu.')
    return dict(schema=1, map_sha256=grid.fingerprint, stations_m=stations, operations=operations)


def preview(grid, changed, output, zoom):
    rgb = np.repeat(grid.cells[:, :, None], 3, axis=2)
    rgb[grid.cells == 205] = (110, 116, 122)
    changed_mask = grid.cells != changed
    rgb[changed_mask & (changed == 254)] = (225, 46, 56)
    rgb[changed_mask & (changed == 0)] = (255, 198, 0)
    rgb[changed_mask & (changed == 205)] = (130, 122, 255)
    write_outputs(((output, png_bytes(grid, rgb, zoom)),))
    print(f'Đã lưu ảnh duyệt {output} · đỏ xóa, vàng thêm tường, tím chuyển sang chưa quét.')


def report_changes(grid, cells, rows, cols):
    for (r, c), (x, y) in zip(zip(rows, cols), grid.centers(np.column_stack((rows, cols)))):
        print(f'Hàng {r}, cột {c} · ({x:.4f}, {y:.4f}) m · {grid.cells[r,c]} → {cells[r,c]}')


def save_fixed(grid, cells, output, change_log):
    free, occupied = grid.metadata['free_thresh'], grid.metadata['occupied_thresh']
    _, unknown, white = VALUES
    if not (1 > occupied and (255 - white)/255 < free <= (255 - unknown)/255 <= occupied):
        raise ValueError('Ngưỡng YAML nguồn không bảo toàn ý nghĩa của các mức 0/205/254.')
    pgm, yml = output.with_suffix('.pgm'), output.with_suffix('.yaml')
    if {pgm.resolve(), yml.resolve()} & {grid.source, grid.image}:
        raise ValueError('Dùng tên đầu ra mới, khác với map nguồn.')
    height, width = cells.shape
    payload = f'P5\n{width} {height}\n255\n'.encode() + cells[::-1].tobytes()
    metadata = dict(grid.metadata, image=pgm.name)
    outputs = [(pgm, payload), (yml, yaml.safe_dump(metadata, sort_keys=False).encode())]
    with Image.open(grid.image) as loaded:
        original_pixels = np.asarray(loaded)[::-1]
    changed = grid.cells != cells
    normalized = (original_pixels != cells) & ~changed
    if change_log is not None:
        if change_log.resolve() in {grid.source, grid.image}:
            raise ValueError('Đường dẫn CSV trùng với file nguồn.')
        buffer = StringIO(newline='')
        writer = csv.writer(buffer)
        writer.writerow(('row_from_bottom', 'column', 'x_m', 'y_m', 'before', 'after', 'reason'))
        for r, c in np.argwhere(original_pixels != cells):
            x, y = grid.centers((r, c))
            writer.writerow((r, c, f'{x:.6f}', f'{y:.6f}', int(original_pixels[r, c]), int(cells[r, c]),
                             'patch' if changed[r,c] else 'normalize'))
        outputs.append((change_log, buffer.getvalue().encode()))
    write_outputs(outputs)
    report_changes(grid, cells, *np.nonzero(changed))
    print(f'Đã vá {changed.sum()} ô; chuẩn hóa mức xám ở {normalized.sum()} ô giữ nguyên trạng thái map.')
    print(f'Đã lưu {pgm} và {yml}.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    commands = parser.add_subparsers(dest='command', required=True)
    learn = commands.add_parser('learn', help='Đề xuất JSON từ nhiều vị trí, không ghi map.')
    learn.add_argument('map', type=Path)
    learn.add_argument('evidence', nargs='+', type=Path)
    learn.add_argument('--output', type=Path, default=Path('patch_proposed.json'))
    review = commands.add_parser('preview', help='Tạo PNG để kiểm tra thao tác trước khi vá.')
    review.add_argument('map', type=Path)
    review.add_argument('patch', type=Path)
    review.add_argument('--output', type=Path, default=Path('patch_preview.png'))
    apply = commands.add_parser('apply', help='Ghi PGM/YAML mới từ patch đã duyệt.')
    apply.add_argument('map', type=Path)
    apply.add_argument('patch', type=Path)
    apply.add_argument('--output', type=Path, default=Path('map_fixed'), help='Tên đầu ra không đuôi')
    apply.add_argument('--changes', type=Path, help='CSV tùy chọn, ghi mọi pixel thay đổi')
    args = parser.parse_args()
    try:
        grid = load_map(args.map)
        if args.command == 'learn':
            if args.output.suffix.lower() != '.json':
                raise ValueError('Đầu ra learn cần đuôi .json.')
            proposal = propose(grid, args.evidence, load_config(args.config)['learn'])
            write_outputs(((args.output, (json.dumps(proposal, indent=2) + '\n').encode()),))
            print(f'Đã lưu {len(proposal["operations"])} thao tác đề xuất trong {args.output}.')
            return
        patch = json.loads(args.patch.read_text(encoding='utf-8'))
        modified = edited_map(grid, patch)
        if args.command == 'preview':
            if args.output.suffix.lower() != '.png':
                raise ValueError('Đầu ra preview cần đuôi .png.')
            preview(grid, modified, args.output, load_config(args.config)['check']['zoom'])
        else:
            if args.output.suffix:
                raise ValueError('Đầu ra apply cần tên không đuôi.')
            save_fixed(grid, modified, args.output, args.changes)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()
