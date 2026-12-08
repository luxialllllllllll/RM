# ==========================
# 地图配置
# ==========================

CELL_SIZE = 24

# 0 = 不可通行区域
# 1 = 可行走通道

MAZE = [
    "0000000000000000000000000001110",
    "0000000000000000000000000001110",
    "0000000000000001111111111111110",
    "0000000000000001111111111111110",
    "0000000000000001111111111111110",
    "0000000000000000000111000000000",
    "0000000000000000000111000000000",
    "0000000000000000000111000000000",
    "0000000000000000000111000000000",
    "0000000000000000000111000000000",
    "0000000000000000000111000000000",
    "0000000000000000000111000000000",
    "0000000000000000000111000000000",
    "0000000000000000000111000000000",
    "0000000000000011100111000000000",
    "0000000000000011100111000000000",
    "0000000000000011100111000000000",
    "0000000001111111100111000000000",
    "0000000001111111100111000000000",
    "0000000001111111100111000000000",
    "0000000001110011111111000000000",
    "0000000001110011111111000000000",
    "0000000001110011111111000000000",
    "0000000001110000000000000000000",
]


# ==========================
# 地图尺寸
# ==========================

ROWS = len(MAZE)
COLS = len(MAZE[0])

assert all(
    len(row) == COLS
    for row in MAZE
)


# ==========================
# 地图方向
# ==========================

NORTH = 0
EAST = 1
SOUTH = 2
WEST = 3

DIRECTIONS = (
    (0, -1),
    (1, 0),
    (0, 1),
    (-1, 0)
)

INITIAL_HEADING = NORTH


# ==========================
# 特殊区域坐标
# ==========================

START = (10, 23)

EXIT = (28, 0)

BOX = (16, 2)

BOX_right = (17, 2)

BOX_left = (15, 2)

PUZZLE = (19, 1)


# ==========================
# 箱子推动后的预计位置
# ==========================

# 该位置用于功能测试
# 不代表实际测量的位置

BOX_FINAL = (19, 2)

# 箱子推动方向
BOX_PUSH_HEADING = EAST

# 推动完成后机器人预计位置
ROBOT_AFTER_PUSH = (18, 2)

# 推动后的位置属于估计位置
# 后续需要通过固定二维码重新定位


# ==========================
# 二维码坐标
# ==========================

qr4 = (10, 16)
qr5 = (17, 18)
qr6 = (15, 13)
qr7 = (15, 23)
qr8 = (22, 21)

qr13 = (19, 1)
qr14 = (14, 4)
qr15 = (30, 3)
qr16 = (17, 5)
qr17 = (15, 1)
qr18 = (28, 5)
qr19 = (16, 5)


# ==========================
# 固定二维码物理位置
# ==========================

QR_POSITIONS = {
    "QR4": qr4,
    "QR5": qr5,
    "QR6": qr6,
    "QR7": qr7,
    "QR8": qr8,

    "QR13": qr13,
    "QR14": qr14,
    "QR15": qr15,
    "QR16": qr16,
    "QR17": qr17,
    "QR18": qr18,
    "QR19": qr19
}


# ==========================
# 二维码对应的停车位置
# ==========================

QR_STOP_POSITIONS = {
    "QR4": (10, 17),
    "QR5": (16, 18),
    "QR6": (15, 14),
    "QR7": (15, 22),
    "QR8": (21, 21),

    "QR13": (19, 2),
    "QR14": (15, 4),
    "QR15": (29, 3),
    "QR16": (17, 4),
    "QR17": (15, 2),
    "QR18": (28, 4),
    "QR19": (16, 4)
}


# ==========================
# 读取二维码时的机器人朝向
# ==========================

QR_HEADINGS = {
    "QR4": NORTH,
    "QR5": EAST,
    "QR6": NORTH,
    "QR7": SOUTH,
    "QR8": EAST,

    "QR13": NORTH,
    "QR14": WEST,
    "QR15": EAST,
    "QR16": SOUTH,
    "QR17": NORTH,
    "QR18": SOUTH,
    "QR19": SOUTH
}


# ==========================
# 箱子二维码对应的朝向
# ==========================

BOX_QR_HEADINGS = {
    "BOX_right": WEST,
    "BOX_left": EAST
}


# ==========================
# 普通探索二维码
# ==========================

# 只有普通探索二维码
# 第一次识别时才随机解锁地图

NORMAL_QRS = {
    "QR4",
    "QR5",
    "QR6",
    "QR7",
    "QR8"
}


# ==========================
# 机关任务二维码
# ==========================

MECHANISM_QRS = {
    "QR13",
    "QR14",
    "QR16",
    "QR17",
    "BOX_right",
    "BOX_left"
}


# ==========================
# 箱子二维码
# ==========================

BOX_QRS = {
    "BOX_right",
    "BOX_left"
}


# ==========================
# 出口二维码
# ==========================

EXIT_QRS = {
    "QR15",
    "QR18",
    "QR19"
}


# ==========================
# 特殊二维码
# ==========================

SPECIAL_QRS = (
    MECHANISM_QRS | EXIT_QRS
)


# ==========================
# 机关任务执行顺序
# ==========================

PUZZLE_SEQUENCE = (
    "QR13",
    "BOX_right",
    "QR16",
    "QR14",
    "QR17",
    "BOX_left"
)


# ==========================
# 机关二维码转向指令
# ==========================

PUZZLE_TURNS = {
    "QR13": "LEFT",
    "BOX_right": "LEFT",
    "QR16": "RIGHT",
    "QR14": "RIGHT",
    "QR17": "RIGHT"
}


# ==========================
# 出口导航目标
# ==========================

# 优先寻找出口验证二维码
EXIT_TARGET = QR_STOP_POSITIONS["QR15"]

# 辅助定位二维码
EXIT_HINT_TARGET = QR_STOP_POSITIONS["QR18"]


# ==========================
# 出口锁定区域
# ==========================

# 没有钥匙时禁止进入该区域

EXIT_GATE = frozenset(
    (x, y)
    for x in range(27, 30)
    for y in range(2)
)


# ==========================
# 初始地图可见区域
# ==========================

INITIAL_REVEAL_AREA = (
    9, 22,
    11, 23
)


# ==========================
# 判断坐标是否位于地图内
# ==========================

def in_bounds(x, y):

    return (
        0 <= x < COLS
        and 0 <= y < ROWS
    )


# ==========================
# 判断指定位置是否可以通行
# ==========================

def is_walkable(x, y):

    if not in_bounds(x, y):

        return False

    return MAZE[y][x] == "1"


# ==========================
# 获取相邻的可通行位置
# ==========================

def get_walkable_neighbors(position):

    x, y = position

    neighbors = []

    for dx, dy in DIRECTIONS:

        nx = x + dx
        ny = y + dy

        if is_walkable(nx, ny):

            neighbors.append((nx, ny))

    return neighbors


# ==========================
# 获取二维码停车位置
# ==========================

def get_qr_stop_position(qr_id):

    return QR_STOP_POSITIONS.get(qr_id)


# ==========================
# 获取二维码对应的机器人朝向
# ==========================

def get_qr_heading(qr_id):

    if qr_id in BOX_QR_HEADINGS:

        return BOX_QR_HEADINGS[qr_id]

    return QR_HEADINGS.get(qr_id)


# ==========================
# 检查地图配置
# ==========================

def validate_map():

    # 检查特殊道路坐标
    special_positions = {
        "START": START,
        "EXIT": EXIT,
        "BOX": BOX,
        "BOX_right": BOX_right,
        "BOX_left": BOX_left,
        "BOX_FINAL": BOX_FINAL,
        "ROBOT_AFTER_PUSH": ROBOT_AFTER_PUSH
    }

    for name, position in special_positions.items():

        if not is_walkable(*position):

            raise ValueError(
                f"Posição inválida: {name} {position}"
            )

    # 检查固定二维码坐标
    for qr_id, position in QR_POSITIONS.items():

        if not in_bounds(*position):

            raise ValueError(
                f"Código QR fora do mapa: {qr_id}"
            )

        if is_walkable(*position):

            raise ValueError(
                f"Código QR fora da parede: {qr_id}"
            )

    # 检查二维码停车位置
    for qr_id, position in QR_STOP_POSITIONS.items():

        if not is_walkable(*position):

            raise ValueError(
                f"Posição de paragem inválida: {qr_id}"
            )

        if qr_id not in QR_HEADINGS:

            raise ValueError(
                f"Orientação não definida: {qr_id}"
            )

        # 检查二维码是否位于机器人正前方
        heading = QR_HEADINGS[qr_id]

        dx, dy = DIRECTIONS[heading]

        expected_qr = (
            position[0] + dx,
            position[1] + dy
        )

        if expected_qr != QR_POSITIONS[qr_id]:

            raise ValueError(
                f"Orientação incompatível: {qr_id}"
            )

    return True


# ==========================
# 加载地图时自动检查配置
# ==========================

validate_map()
