
import random
from collections import deque

from maze import MAZE, ROWS, COLS, is_walkable


# ==========================
# 地图区域配置
# 保留原始地图坐标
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
    "R10": (14, 1, 18, 5),
    "R11": (19, 1, 25, 4),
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


NORMAL_REGIONS = [
    "R1", "R2", "R3",
    "R4", "R5", "R6",
    "R7", "R8", "R9"
]

SPECIAL_REGIONS = {
    "R10", "R11", "R12"
}

BOX_REGION = "R10"
MECHANISM_REGION = "R11"
EXIT_REGION = "R12"


QR_REGIONS = {
    "QR13": MECHANISM_REGION,

    "BOX_right": BOX_REGION,
    "BOX_left": BOX_REGION,

    "QR14": BOX_REGION,
    "QR16": BOX_REGION,
    "QR17": BOX_REGION,
    "QR19": BOX_REGION,

    "QR15": EXIT_REGION,
    "QR18": EXIT_REGION
}


DIRECTIONS = (
    (0, -1),
    (1, 0),
    (0, 1),
    (-1, 0)
)


# ==========================
# 基础坐标工具
# ==========================

def in_bounds(x, y):

    return (
        0 <= x < COLS
        and 0 <= y < ROWS
    )


def manhattan_distance(a, b):

    return (
        abs(a[0] - b[0])
        + abs(a[1] - b[1])
    )


def get_neighbors(position):

    x, y = position

    return [
        (x + dx, y + dy)
        for dx, dy in DIRECTIONS
        if in_bounds(x + dx, y + dy)
    ]


# ==========================
# 获取区域信息
# ==========================

def get_region_name(region_id):

    return REGION_NAMES.get(
        region_id,
        region_id
    )


def get_region_cells(region_id):

    if region_id not in REGIONS:
        return {}

    x1, y1, x2, y2 = REGIONS[region_id]

    return {
        (x, y): int(MAZE[y][x])

        for y in range(y1, y2 + 1)
        for x in range(x1, x2 + 1)

        if in_bounds(x, y)
    }


def get_walkable_cells(region_id):

    return [
        position
        for position, value
        in get_region_cells(region_id).items()
        if value == 1
    ]


def get_wall_cells(region_id):

    return [
        position
        for position, value
        in get_region_cells(region_id).items()
        if value == 0
    ]


def get_unknown_cells(
    region_id,
    known_map
):

    return [
        (x, y)
        for x, y in get_region_cells(region_id)
        if known_map[y][x] == -1
    ]


def get_unknown_walkable_cells(
    region_id,
    known_map
):

    return [
        (x, y)
        for x, y in get_walkable_cells(region_id)
        if known_map[y][x] == -1
    ]


# ==========================
# 区域状态
# ==========================

def is_region_unlocked(
    region_id,
    known_map
):

    cells = get_region_cells(region_id)

    if not cells:
        return False

    return all(
        known_map[y][x] != -1
        for x, y in cells
    )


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

    return 100 * known_count / len(cells)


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

    return 100 * explored_count / len(cells)


# ==========================
# 获取已知道路中的可达位置
# 不使用未知地图进行路径规划
# ==========================

def get_reachable_cells(
    known_map,
    current_position,
    blocked_positions=None
):

    if current_position is None:
        return {}

    start = tuple(current_position)

    blocked = {
        tuple(p)
        for p in (blocked_positions or [])
    }

    x, y = start

    if not in_bounds(x, y):
        return {}

    if known_map[y][x] not in (1, 2):
        return {}

    if start in blocked:
        return {}

    queue = deque([start])

    distances = {
        start: 0
    }

    while queue:

        current = queue.popleft()

        for neighbor in get_neighbors(current):

            if neighbor in distances:
                continue

            if neighbor in blocked:
                continue

            nx, ny = neighbor

            if known_map[ny][nx] not in (1, 2):
                continue

            distances[neighbor] = (
                distances[current] + 1
            )

            queue.append(neighbor)

    return distances


# ==========================
# 计算区域解锁后的连通性
# 只用于选择游戏奖励区域
# 不修改实际已知地图
# ==========================

def get_region_connection_score(
    region_id,
    known_map,
    current_position,
    blocked_positions=None
):

    if current_position is None:
        return 0

    temporary_map = [
        list(row)
        for row in known_map
    ]

    new_cells = get_unknown_walkable_cells(
        region_id,
        known_map
    )

    for (x, y), value in (
        get_region_cells(region_id).items()
    ):

        if temporary_map[y][x] == -1:

            temporary_map[y][x] = value

    reachable = get_reachable_cells(
        temporary_map,
        current_position,
        blocked_positions
    )

    return sum(
        1
        for position in new_cells
        if position in reachable
    )


# ==========================
# 随机选择奖励区域
# 优先选择解锁后能够到达的区域
# ==========================

def choose_random_region(
    known_map,
    rng=None,
    current_position=None,
    blocked_positions=None,
    excluded_regions=None
):

    generator = (
        rng if rng is not None
        else random
    )

    excluded = set(
        excluded_regions or []
    )

    connected_regions = []
    disconnected_regions = []
    remaining_regions = []

    for region_id in NORMAL_REGIONS:

        if region_id in excluded:
            continue

        unknown_walkable = (
            get_unknown_walkable_cells(
                region_id,
                known_map
            )
        )

        if unknown_walkable:

            connection_score = (
                get_region_connection_score(
                    region_id,
                    known_map,
                    current_position,
                    blocked_positions
                )
            )

            if connection_score > 0:

                connected_regions.append(
                    region_id
                )

            else:

                disconnected_regions.append(
                    region_id
                )

        elif get_unknown_cells(
            region_id,
            known_map
        ):

            remaining_regions.append(
                region_id
            )

    # 优先随机解锁能够连接的道路

    if connected_regions:

        return generator.choice(
            connected_regions
        )

    # 如果没有连通区域
    # 仍然保留随机解锁玩法
    # 后续使用 Frontier 寻找连接道路

    if disconnected_regions:

        return generator.choice(
            disconnected_regions
        )

    # 最后补充尚未显示的墙壁

    if remaining_regions:

        return generator.choice(
            remaining_regions
        )

    return None


# ==========================
# 获取坐标所属区域
# ==========================

def get_region_at(x, y):

    regions = get_regions_at(x, y)

    return regions[0] if regions else None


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
# 获取当前位置附近区域
# 普通探索不提前解锁机关和出口
# ==========================

def get_nearby_regions(
    position,
    radius=2,
    include_special=False
):

    if position is None:
        return []

    x, y = position

    candidates = []

    for region_id, bounds in REGIONS.items():

        if (
            not include_special
            and region_id in SPECIAL_REGIONS
        ):

            continue

        x1, y1, x2, y2 = bounds

        nearest_x = max(
            x1,
            min(x, x2)
        )

        nearest_y = max(
            y1,
            min(y, y2)
        )

        distance = manhattan_distance(
            position,
            (nearest_x, nearest_y)
        )

        if distance <= radius:

            candidates.append(
                (distance, region_id)
            )

    candidates.sort()

    return [
        region_id
        for _, region_id in candidates
    ]


def get_qr_region(qr_id):

    return QR_REGIONS.get(qr_id)


def is_special_region(region_id):

    return region_id in SPECIAL_REGIONS


# ==========================
# 获取区域探索目标
# ==========================

def get_region_target(
    region_id,
    known_map=None,
    blocked_positions=None,
    current_position=None,
    reachable_only=False
):

    if region_id not in REGIONS:
        return None

    blocked = {
        tuple(p)
        for p in (blocked_positions or [])
    }

    cells = [
        position
        for position in get_walkable_cells(region_id)
        if position not in blocked
    ]

    if known_map is not None:

        cells = [
            (x, y)
            for x, y in cells
            if known_map[y][x] in (1, 2)
        ]

    if current_position is not None:

        current_position = tuple(
            current_position
        )

        cells = [
            position
            for position in cells
            if position != current_position
        ]

    distances = {}

    if (
        known_map is not None
        and current_position is not None
    ):

        distances = get_reachable_cells(
            known_map,
            current_position,
            blocked
        )

        reachable = [
            position
            for position in cells
            if position in distances
        ]

        if reachable:

            cells = reachable

        elif reachable_only:

            return None

    elif reachable_only:

        return None

    if not cells:
        return None

    # 优先选择尚未探索的道路

    if known_map is not None:

        unexplored = [
            (x, y)
            for x, y in cells
            if known_map[y][x] == 1
        ]

        if unexplored:
            cells = unexplored

    # 如果知道当前位置
    # 优先选择实际路径距离较短的目标

    if current_position is not None:

        return min(
            cells,
            key=lambda p: (
                distances.get(
                    p,
                    float("inf")
                ),
                manhattan_distance(
                    current_position,
                    p
                ),
                p
            )
        )

    # 否则选择区域中心附近的道路

    x1, y1, x2, y2 = REGIONS[region_id]

    center = (
        (x1 + x2) / 2,
        (y1 + y2) / 2
    )

    return min(
        cells,
        key=lambda p: (
            manhattan_distance(p, center),
            p
        )
    )


# ==========================
# 获取区域内最近的可达目标
# ==========================

def get_nearest_region_target(
    region_id,
    current_position,
    known_map,
    blocked_positions=None
):

    return get_region_target(
        region_id,
        known_map=known_map,
        blocked_positions=blocked_positions,
        current_position=current_position,
        reachable_only=True
    )


# ==========================
# 获取尚未解锁的区域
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


validate_regions()

