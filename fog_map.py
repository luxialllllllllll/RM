import random

from maze import MAZE, START, EXIT
from maze import QR_POSITIONS, ROWS, COLS
from maze import is_walkable

from regions import (
    REGION_NAMES,
    get_region_cells,
    get_region_target,
    choose_random_region
)


# ==========================
# 地图状态
# ==========================

UNKNOWN = -1
WALL = 0
REVEALED = 1
EXPLORED = 2


# ==========================
# 机器人停车位置
# 保留原来的坐标配置
# ==========================

QR_STOP_POSITIONS = {
    "QR4": (10,22), "QR5": (15,22), "QR6": (15,19),
    "QR7": (15,25), "QR8": (20,25), "QR9": (20,13),
    "QR10": (14,13), "QR11": (14,7), "QR12": (22,7),
    "QR13": (22,3), "QR14": (17,3), "QR15": (28,3),
    "QR16": (19,3), "QR17": (17,3),
}

# ==========================
# 特殊二维码
# 不参与普通随机奖励
# ==========================

SPECIAL_QRS = {"QR13", "QR15"}

# ==========================
# 迷雾地图管理
# ==========================

class FogMap:

    def __init__(self, seed=None):

        self.rng = random.Random(seed)

        # 机器人掌握的部分地图
        self.known_map = [
            [UNKNOWN for x in range(COLS)]
            for y in range(ROWS)
        ]

        # 已获得的随机地图区域
        self.unlocked_regions = set()

        # 已经发放奖励的二维码
        self.rewarded_qrs = set()

        # 等待探索的目标
        self.pending_targets = []

        # 当前探索目标
        self.current_target = None

        # 当前算法规划的路径
        self.planned_path = []

        # 机器人实际经过的轨迹
        self.visited_path = []

        # 已经完成的目标
        self.completed_targets = set()

        # 已探索的格子
        self.explored = set()

        # 已扫描的二维码
        self.scanned_qrs = set()

        # 二维码扫描历史
        self.qr_history = []

        # 机器人当前位置
        self.robot_position = START

        # 最近识别的二维码
        self.last_qr = "START"

        # 最近解锁的区域
        self.last_reward = None

        # 初始化入口区域
        self.reveal_area(9, 26, 11, 27)
        self.clues = {}
        self.box_moved = False
        self.has_key = False

        self.update_position(*START)


    # ==========================
    # 判断坐标是否有效
    # ==========================

    def in_bounds(self, x, y):

        return (
            0 <= y < ROWS
            and 0 <= x < COLS
            and x < len(MAZE[y])
        )


    # ==========================
    # 获取格子状态
    # ==========================

    def get_cell(self, x, y):

        if not self.in_bounds(x, y):
            return WALL

        return self.known_map[y][x]


    # ==========================
    # 更新已观测到的格子
    # ==========================

    def observe_cell(self, x, y, value):

        if not self.in_bounds(x, y):
            return False

        if value not in (WALL, REVEALED):
            return False

        # 不覆盖已经探索的道路
        if self.known_map[y][x] == EXPLORED:
            return value == REVEALED

        self.known_map[y][x] = value

        return True


    # ==========================
    # 解锁指定区域
    # ==========================

    def reveal_area(self, x1, y1, x2, y2):

        for y in range(
            min(y1, y2),
            max(y1, y2) + 1
        ):

            for x in range(
                min(x1, x2),
                max(x1, x2) + 1
            ):

                if self.in_bounds(x, y):

                    value = int(MAZE[y][x])

                    self.observe_cell(x, y, value)


    # ==========================
    # 模拟机器人观测周围环境
    # 仅用于电脑模拟
    # ==========================

    def observe_surroundings(self, radius=1):

        x, y = self.robot_position

        self.reveal_area(
            x - radius,
            y - radius,
            x + radius,
            y + radius
        )


    # ==========================
    # 标记已经实际经过的格子
    # ==========================

    def mark_explored(self, x, y):

        if not self.in_bounds(x, y):
            return False

        if not is_walkable(x, y):
            return False

        self.known_map[y][x] = EXPLORED

        self.explored.add((x, y))

        return True


    # ==========================
    # 记录实际经过的路径
    # ==========================

    def reveal_path(self, path):

        for x, y in path:

            self.mark_explored(x, y)


    # ==========================
    # 解锁指定区域
    # ==========================

    def unlock_region(self, region_id):

        if region_id in self.unlocked_regions:
            return None

        cells = get_region_cells(region_id)

        if not cells:
            return None

        # 解锁区域内的道路和墙壁
        for (x, y), value in cells.items():

            self.observe_cell(x, y, value)

        self.unlocked_regions.add(region_id)

        self.last_reward = region_id

        # 获取该区域的探索目标
        target = get_region_target(region_id)

        if target is not None:

            self.add_target(target)

        print(
            f"Região desbloqueada: "
            f"{region_id} - "
            f"{REGION_NAMES[region_id]}"
        )

        print(f"Novo objetivo: {target}")

        return target


    # ==========================
    # 随机解锁一个普通区域
    # ==========================

    def unlock_random_region(self):

        region_id = choose_random_region(
            self.known_map,
            self.rng
        )

        if region_id is None:

            print(
                "Não existem mais regiões "
                "para desbloquear."
            )

            return None

        return self.unlock_region(region_id)


    # ==========================
    # 添加探索目标
    # ==========================

    def add_target(self, target):

        if target is None:
            return False

        target = tuple(target)

        if not self.is_known_walkable(*target):
            return False

        if target in self.completed_targets:
            return False

        if target in self.pending_targets:
            return False

        if target == self.current_target:
            return False

        # 已经经过的目标不需要再次探索
        if target in self.explored:

            self.completed_targets.add(target)

            return False

        self.pending_targets.append(target)

        if self.current_target is None:

            self.select_next_target()

        return True


    # ==========================
    # 选择下一个探索目标
    # 暂时使用曼哈顿距离
    # ==========================

    def select_next_target(self):

        if self.current_target is not None:

            return self.current_target

        # 移除已经经过的目标
        for target in self.pending_targets.copy():

            if target in self.explored:

                self.pending_targets.remove(target)

                self.completed_targets.add(target)

        if not self.pending_targets:

            return None

        x, y = self.robot_position

        target = min(
            self.pending_targets,
            key=lambda p: (
                abs(p[0] - x)
                + abs(p[1] - y)
            )
        )

        self.pending_targets.remove(target)

        self.current_target = target

        print(f"Objetivo atual: {target}")

        return target


    # ==========================
    # 判断是否到达目标
    # ==========================

    def check_target_reached(self):

        if self.current_target is None:
            return False

        if self.robot_position != self.current_target:
            return False

        print(
            f"Objetivo alcançado: "
            f"{self.current_target}"
        )

        self.completed_targets.add(
            self.current_target
        )

        self.current_target = None

        self.planned_path.clear()

        self.select_next_target()

        return True


    # ==========================
    # 处理识别到的二维码
    # ==========================

    def process_qr(
        self,
        qr_id,
        robot_position=None,
        path=None
    ):

        # 检查二维码是否有效
        if qr_id not in QR_POSITIONS:

            print("Código QR inválido.")

            return False

        # 获取机器人停车位置
        if robot_position is None:

            robot_position = QR_STOP_POSITIONS.get(
                qr_id
            )

        if robot_position is None:
            return False

        if not self.in_bounds(*robot_position):
            return False

        if not is_walkable(*robot_position):

            print(
                f"Posição inválida: "
                f"{robot_position}"
            )

            return False

        # 记录机器人实际经过的路径
        if path is not None:

            self.reveal_path(path)

        # 根据二维码更新机器人位置
        if not self.update_position(*robot_position):
            return False

        # 保存二维码识别记录
        self.scanned_qrs.add(qr_id)
        from clues import CLUES
        if qr_id in CLUES:
            self.clues[qr_id] = CLUES[qr_id]

        if qr_id != self.last_qr:

            self.qr_history.append(qr_id)

        self.last_qr = qr_id

        self.last_reward = None

        print(f"Código QR registado: {qr_id}")

        print(
            f"Posição do robô: "
            f"{self.robot_position}"
        )

        # 特殊二维码不触发随机奖励
        if qr_id in SPECIAL_QRS:

            print("Código QR especial.")

        # 首次扫描普通二维码
        elif qr_id not in self.rewarded_qrs:

            self.rewarded_qrs.add(qr_id)

            self.unlock_random_region()

        # 重复扫描不再发放奖励
        else:

            print(
                "Código QR já registado. "
                "Sem nova recompensa."
            )

        # 地图信息改变后重新规划路线
        self.planned_path.clear()

        print(
            f"Exploração: "
            f"{self.get_progress():.1f}%"
        )

        print(
            f"Mapa conhecido: "
            f"{self.get_known_progress():.1f}%"
        )

        return True


    # ==========================
    # 更新机器人位置
    # ==========================

    def update_position(self, x, y):

        if not self.mark_explored(x, y):
            return False

        position = (x, y)

        self.robot_position = position

        # 保存位置记录
        if (
            not self.visited_path
            or self.visited_path[-1] != position
        ):

            self.visited_path.append(position)

        self.check_target_reached()

        return True


    # ==========================
    # 判断格子是否已经探索
    # ==========================

    def is_explored(self, x, y):

        return self.get_cell(x, y) == EXPLORED


    # ==========================
    # 判断格子是否已经解锁
    # ==========================

    def is_revealed(self, x, y):

        return self.get_cell(x, y) == REVEALED


    # ==========================
    # 判断格子是否未知
    # ==========================

    def is_unknown(self, x, y):

        return self.get_cell(x, y) == UNKNOWN


    # ==========================
    # 判断格子是否为已知墙壁
    # ==========================

    def is_wall(self, x, y):

        return self.get_cell(x, y) == WALL


    # ==========================
    # 判断已知道路是否可以通行
    # A* 和 Frontier 使用此方法
    # ==========================

    def is_known_walkable(self, x, y):

        return self.get_cell(x, y) in (
            REVEALED,
            EXPLORED
        )


    # ==========================
    # 判断二维码是否已经扫描
    # ==========================

    def is_qr_scanned(self, qr_id):

        return qr_id in self.scanned_qrs


    # ==========================
    # 保存算法规划的路径
    # ==========================

    def set_planned_path(self, path):

        self.planned_path = (
            list(path)
            if path is not None
            else []
        )


    # ==========================
    # 获取实际探索百分比
    # ==========================

    def get_progress(self):

        total = sum(
            row.count("1")
            for row in MAZE
        )

        if total == 0:
            return 0

        return len(self.explored) / total * 100


    # ==========================
    # 获取已知地图百分比
    # ==========================

    def get_known_progress(self):

        known = sum(
            self.known_map[y][x] != UNKNOWN
            for y in range(ROWS)
            for x in range(len(MAZE[y]))
        )

        total = sum(
            len(row)
            for row in MAZE
        )

        if total == 0:
            return 0

        return known / total * 100


    # ==========================
    # 获取二维码扫描历史
    # ==========================

    def get_qr_history(self):

        return self.qr_history.copy()


    # ==========================
    # 确认到达出口
    # ==========================

    def reach_exit(self):

        if self.robot_position != EXIT:

            return False

        print("Saída alcançada.")

        return True


    # ==========================
    # 重置地图
    # ==========================

    def reset(self):

        rng = self.rng

        self.__init__()

        self.rng = rng

        print("Mapa reiniciado.")