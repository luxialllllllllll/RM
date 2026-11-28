import random

from maze import MAZE, is_walkable

# ==========================
# 地图区域配置
# 格式：(x1, y1, x2, y2)
# ==========================

REGIONS = {
    "R1": (8, 24, 12, 27),
    "R2": (9, 21, 13, 23),
    "R3": (8, 20, 13, 24),
    "R4": (14, 17, 18, 23),
    "R5": (14, 24, 22, 27),
    "R6": (19, 15, 22, 23),
    "R7": (12, 12, 22, 14),
    "R8": (12, 9, 16, 11),
    "R9": (12, 5, 24, 8),

    # 特殊任务区域
    "R10": (16, 1, 19, 4),
    "R11": (20, 1, 25, 4),
    "R12": (26, 0, 30, 4)
}


# ==========================
# 区域名称
# ==========================

REGION_NAMES = {
    "R1": "Entrada",
    "R2": "Primeiro cruzamento",
    "R3": "Corredor esquerdo",
    "R4": "Cruzamento central",
    "R5": "Corredor inferior",
    "R6": "Corredor direito",
    "R7": "Corredor central",
    "R8": "Corredor vertical",
    "R9": "Corredor superior",
    "R10": "Zona da caixa",
    "R11": "Zona da chave",
    "R12": "Zona da saída"
}


# ==========================
# 可以随机解锁的普通区域
# ==========================

NORMAL_REGIONS = [
    "R1",
    "R2",
    "R3",
    "R4",
    "R5",
    "R6",
    "R7",
    "R8",
    "R9"
]


# ==========================
# 特殊任务区域
# 不参与普通随机解锁
# ==========================

SPECIAL_REGIONS = {
    "R10",
    "R11",
    "R12"
}


# ==========================
# 获取区域内所有格子
# 包括墙壁和可通行道路
# ==========================

def get_region_cells(region_id):

    if region_id not in REGIONS:
        return {}

    x1, y1, x2, y2 = REGIONS[region_id]

    cells = {}

    for y in range(y1, y2 + 1):

        for x in range(x1, x2 + 1):

            if 0 <= y < len(MAZE):

                if 0 <= x < len(MAZE[y]):

                    cells[(x, y)] = int(MAZE[y][x])

    return cells


# ==========================
# 获取区域内可通行的格子
# ==========================

def get_walkable_cells(region_id):

    cells = get_region_cells(region_id)

    return [
        position
        for position, value in cells.items()
        if value == 1
    ]


# ==========================
# 随机选择尚未完全解锁的普通区域
# ==========================

def choose_random_region(known_map, rng=None):

    available_regions = []

    for region_id in NORMAL_REGIONS:

        cells = get_region_cells(region_id)

        # 检查区域内是否还有未知格子
        has_unknown = any(
            known_map[y][x] == -1
            for x, y in cells
        )

        if has_unknown:

            available_regions.append(region_id)

    # 所有普通区域都已经解锁
    if not available_regions:

        return None

    generator = rng if rng is not None else random

    return generator.choice(available_regions)


# ==========================
# 获取坐标所属的区域
# ==========================

def get_region_at(x, y):

    for region_id, bounds in REGIONS.items():

        x1, y1, x2, y2 = bounds

        if x1 <= x <= x2 and y1 <= y <= y2:

            return region_id

    return None


# ==========================
# 获取区域目标点
# 选择最接近区域中心的可通行格子
# ==========================

def get_region_target(region_id):

    if region_id not in REGIONS:
        return None

    cells = get_walkable_cells(region_id)

    if not cells:
        return None

    x1, y1, x2, y2 = REGIONS[region_id]

    center_x = (x1 + x2) / 2
    center_y = (y1 + y2) / 2

    return min(
        cells,
        key=lambda p: (
            abs(p[0] - center_x)
            + abs(p[1] - center_y)
        )
    )