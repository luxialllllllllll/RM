import random

from maze import (
    MAZE,
    ROWS,
    COLS,
    is_walkable
)


# ==========================
# 地图区域配置
# 格式：(x1, y1, x2, y2)
# ==========================

REGIONS = {
    "R1": (8, 20, 12, 23),
    "R2": (9, 17, 13, 19),
    "R3": (8, 16, 13, 20),
    "R4": (14, 13, 18, 19),
    "R5": (14, 20, 22, 23),
    "R6": (19, 15, 22, 19),
    "R7": (18, 10, 22, 14),
    "R8": (18, 6, 22, 9),
    "R9": (18, 5, 22, 5),
    "R10": (16, 1, 19, 4),
    "R11": (20, 1, 25, 4),
    "R12": (26, 0, 30, 5)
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
    "R11": "Zona do mecanismo",
    "R12": "Zona da saída"
}


# ==========================
# 普通随机解锁区域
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
# ==========================

SPECIAL_REGIONS = {
    "R10",
    "R11",
    "R12"
}


# ==========================
# 特殊区域标识
# ==========================

BOX_REGION = "R10"

MECHANISM_REGION = "R11"

EXIT_REGION = "R12"


# ==========================
# 二维码对应的任务区域
# ==========================

QR_REGIONS = {
    "QR13": MECHANISM_REGION,

    "BOX_right": BOX_REGION,
    "BOX_left": BOX_REGION,

    "QR14": BOX_REGION,
    "QR16": BOX_REGION,
    "QR17": BOX_REGION,

    "QR15": EXIT_REGION,
    "QR18": EXIT_REGION
}


# ==========================
# 获取区域名称
# ==========================

def get_region_name(region_id):

    return REGION_NAMES.get(
        region_id,
        region_id
    )


# ==========================
# 获取区域内所有格子
# ==========================

def get_region_cells(region_id):

    if region_id not in REGIONS:

        return {}

    x1, y1, x2, y2 = REGIONS[region_id]

    cells = {}

    for y in range(y1, y2 + 1):

        for x in range(x1, x2 + 1):

            if 0 <= x < COLS and 0 <= y < ROWS:

                cells[(x, y)] = int(
                    MAZE[y][x]
                )

    return cells


# ==========================
# 获取区域内可通行格子
# ==========================

def get_walkable_cells(region_id):

    cells = get_region_cells(region_id)

    return [
        position
        for position, value in cells.items()
        if value == 1
    ]


# ==========================
# 获取区域内墙壁格子
# ==========================

def get_wall_cells(region_id):

    cells = get_region_cells(region_id)

    return [
        position
        for position, value in cells.items()
        if value == 0
    ]


# ==========================
# 获取区域内未知格子
# ==========================

def get_unknown_cells(
    region_id,
    known_map
):

    cells = get_region_cells(region_id)

    return [
        (x, y)
        for x, y in cells
        if known_map[y][x] == -1
    ]


# ==========================
# 获取区域内未知道路
# ==========================

def get_unknown_walkable_cells(
    region_id,
    known_map
):

    cells = get_walkable_cells(region_id)

    return [
        (x, y)
        for x, y in cells
        if known_map[y][x] == -1
    ]


# ==========================
# 判断区域是否完全解锁
# ==========================

def is_region_unlocked(
    region_id,
    known_map
):

    if region_id not in REGIONS:

        return False

    cells = get_region_cells(region_id)

    if not cells:

        return False

    return all(
        known_map[y][x] != -1
        for x, y in cells
    )


# ==========================
# 判断区域是否完全探索
# ==========================

def is_region_explored(
    region_id,
    known_map
):

    cells = get_walkable_cells(region_id)

    if not cells:

        return False

    return all(
        known_map[y][x] == 2
        for x, y in cells
    )


# ==========================
# 获取区域解锁进度
# ==========================

def get_region_progress(
    region_id,
    known_map
):

    cells = get_region_cells(region_id)

    if not cells:

        return 0.0

    known_count = sum(
        1
        for x, y in cells
        if known_map[y][x] != -1
    )

    return (
        known_count / len(cells)
    ) * 100


# ==========================
# 获取区域探索进度
# ==========================

def get_region_exploration_progress(
    region_id,
    known_map
):

    cells = get_walkable_cells(region_id)

    if not cells:

        return 0.0

    explored_count = sum(
        1
        for x, y in cells
        if known_map[y][x] == 2
    )

    return (
        explored_count / len(cells)
    ) * 100


# ==========================
# 随机选择未完全解锁的区域
# ==========================

def choose_random_region(
    known_map,
    rng=None
):

    available_regions = []

    remaining_regions = []

    for region_id in NORMAL_REGIONS:

        # 优先选择仍存在未知道路的区域

        unknown_walkable = (
            get_unknown_walkable_cells(
                region_id,
                known_map
            )
        )

        if unknown_walkable:

            available_regions.append(
                region_id
            )

            continue

        # 如果道路已经解锁
        # 但仍存在未知墙壁，则作为备用区域

        unknown_cells = get_unknown_cells(
            region_id,
            known_map
        )

        if unknown_cells:

            remaining_regions.append(
                region_id
            )

    generator = (
        rng if rng is not None
        else random
    )

    if available_regions:

        return generator.choice(
            available_regions
        )

    if remaining_regions:

        return generator.choice(
            remaining_regions
        )

    return None


# ==========================
# 获取坐标所属区域
# ==========================

def get_region_at(x, y):

    for region_id, bounds in REGIONS.items():

        x1, y1, x2, y2 = bounds

        if (
            x1 <= x <= x2
            and y1 <= y <= y2
        ):

            return region_id

    return None


# ==========================
# 获取坐标所属的所有区域
# ==========================

def get_regions_at(x, y):

    result = []

    for region_id, bounds in REGIONS.items():

        x1, y1, x2, y2 = bounds

        if (
            x1 <= x <= x2
            and y1 <= y <= y2
        ):

            result.append(region_id)

    return result


# ==========================
# 获取二维码对应的任务区域
# ==========================

def get_qr_region(qr_id):

    return QR_REGIONS.get(qr_id)


# ==========================
# 判断是否为特殊任务区域
# ==========================

def is_special_region(region_id):

    return region_id in SPECIAL_REGIONS


# ==========================
# 获取区域探索目标
# ==========================

def get_region_target(
    region_id,
    known_map=None,
    blocked_positions=None
):

    if region_id not in REGIONS:

        return None

    cells = get_walkable_cells(region_id)

    if not cells:

        return None

    blocked = (
        set(blocked_positions)
        if blocked_positions is not None
        else set()
    )

    # 排除动态障碍物

    cells = [
        position
        for position in cells
        if position not in blocked
    ]

    # 如果提供已知地图
    # 只选择已经确认可通行的位置

    if known_map is not None:

        cells = [
            (x, y)
            for x, y in cells
            if known_map[y][x] in (1, 2)
        ]

    if not cells:

        return None

    # 优先选择尚未实际探索的位置

    if known_map is not None:

        unexplored = [
            (x, y)
            for x, y in cells
            if known_map[y][x] == 1
        ]

        if unexplored:

            cells = unexplored

    # 计算区域中心

    x1, y1, x2, y2 = REGIONS[region_id]

    center_x = (x1 + x2) / 2

    center_y = (y1 + y2) / 2

    # 选择距离区域中心最近的道路

    return min(
        cells,
        key=lambda p: (
            abs(p[0] - center_x)
            + abs(p[1] - center_y)
        )
    )


# ==========================
# 获取区域内最近的已知道路
# ==========================

def get_nearest_region_target(
    region_id,
    current_position,
    known_map,
    blocked_positions=None
):

    blocked = (
        set(blocked_positions)
        if blocked_positions is not None
        else set()
    )

    cells = get_walkable_cells(region_id)

    candidates = [
        (x, y)
        for x, y in cells
        if (
            known_map[y][x] in (1, 2)
            and (x, y) not in blocked
        )
    ]

    if not candidates:

        return None

    current_x, current_y = current_position

    return min(
        candidates,
        key=lambda p: (
            abs(p[0] - current_x)
            + abs(p[1] - current_y)
        )
    )


# ==========================
# 获取所有尚未解锁的区域
# ==========================

def get_locked_regions(
    known_map,
    include_special=False
):

    region_ids = (
        REGIONS.keys()
        if include_special
        else NORMAL_REGIONS
    )

    return [
        region_id
        for region_id in region_ids
        if not is_region_unlocked(
            region_id,
            known_map
        )
    ]


# ==========================
# 检查区域配置是否合法
# ==========================

def validate_regions():

    for region_id, bounds in REGIONS.items():

        x1, y1, x2, y2 = bounds

        if not (
            0 <= x1 <= x2 < COLS
            and 0 <= y1 <= y2 < ROWS
        ):

            raise ValueError(
                f"Região inválida: {region_id}"
            )

        if not get_walkable_cells(region_id):

            raise ValueError(
                f"Região sem passagem: {region_id}"
            )

    return True


# ==========================
# 加载时检查区域配置
# ==========================

validate_regions()