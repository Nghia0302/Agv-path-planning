"""Vẽ occupancy grid cho GUI. Các mảng của planner chỉ được đọc."""

from dataclasses import dataclass
import json
from pathlib import Path

from PyQt5.QtGui import QColor, QImage


CONFIG = json.loads((Path(__file__).resolve().parents[1] / 'config/navigation' / 'map_display_config.json').read_text(encoding='utf-8'))
COLORS = CONFIG['COLORS']


@dataclass(frozen=True)
class RenderedMap:
    image: QImage
    cost_overlay: QImage
    x: float
    y: float
    resolution: float


def _rgb(name):
    return QColor(COLORS[name]).getRgb()[:3]


def render_map(grid):
    # Nạp SciPy khi có map để MANUAL vẫn mở được nếu không có môi trường ROS.
    import numpy as np
    from scipy.ndimage import (
        binary_closing, binary_dilation, binary_opening, generate_binary_structure,
        label, median_filter,
    )

    occupancy = grid.raw.copy()
    unknown = occupancy < 0
    raw_occupied = occupancy >= grid.config['OCCUPIED_THRESHOLD']
    connectivity = np.ones((3, 3), dtype=bool)
    groups, _ = label(raw_occupied, structure=connectivity)
    keep = np.bincount(groups.ravel()) >= CONFIG['MIN_BLOB_CELLS']
    keep[0] = False
    occupied = keep[groups]

    radius = CONFIG['CLOSING_RADIUS_CELLS']
    if radius:
        # Dùng lân cận hình dấu cộng ở bán kính 1 ô để lấp lỗ nhỏ.
        offsets = np.arange(-radius, radius + 1)
        kernel = np.abs(offsets[:, None]) + np.abs(offsets) <= radius
        padded = np.pad(occupied, radius, mode='edge')
        closed = binary_closing(padded, structure=kernel)[radius:-radius, radius:-radius]
        occupied |= closed & ~unknown

    smoothed = median_filter(occupied, size=CONFIG['MEDIAN_SIZE_CELLS'], mode='nearest') & ~unknown
    # Giữ cụm hợp lệ nếu median xóa cả cụm, chẳng hạn chân ghế rộng 2 × 2 ô.
    # Kiểm tra đúng pixel của cụm gốc để một điểm mới không che mất cả cụm.
    surviving = np.bincount(groups[smoothed], minlength=len(keep)) > 0
    occupied = smoothed | (keep & ~surviving)[groups]

    display_unknown = unknown
    if CONFIG['CLEAN_FREE_FRINGE']:
        # Tia đơn lẻ thường tạo dải ô trống rộng một ô trong vùng chưa quét.
        # Chỉ gộp phần rìa đó vào màu chưa quét, giữ các vùng trống bên trong.
        raw_free = ~(unknown | raw_occupied)
        free_core = binary_opening(raw_free, structure=generate_binary_structure(2, 1))
        fringe = raw_free & ~free_core & binary_dilation(unknown, structure=connectivity)
        display_unknown = unknown | (fringe & ~occupied)

    base = np.empty((*occupancy.shape, 3), dtype=np.uint8)
    base[:] = _rgb('FREE')
    base[occupied] = _rgb('OCCUPIED')
    base[display_unknown] = _rgb('UNKNOWN')

    # Chỉ tô chi phí mềm A*. Ô unknown, ô lethal và tường vẽ sạch đều để trong suốt.
    cost = np.where(display_unknown | grid.lethal | occupied, 0.0, grid.cost)
    peak = float(cost.max())
    strength = cost / peak if peak > 0 else cost
    low = np.asarray(_rgb('COST_LOW'), dtype=float)
    high = np.asarray(_rgb('COST_HIGH'), dtype=float)
    overlay = np.empty((*occupancy.shape, 4), dtype=np.uint8)
    overlay[..., :3] = np.rint(low + strength[..., None] * (high - low))
    overlay[..., 3] = np.rint(255 * CONFIG['COST_ALPHA'] * strength)

    def image(data, pixel_format):
        # ROS lưu hàng từ dưới lên. mirrored() cũng tạo bộ nhớ ảnh Qt độc lập.
        return QImage(data.tobytes(), grid.width, grid.height,
                      grid.width * data.shape[-1], pixel_format).mirrored(False, True)

    return RenderedMap(image(base, QImage.Format_RGB888),
                       image(overlay, QImage.Format_RGBA8888),
                       grid.x, grid.y, grid.resolution)
