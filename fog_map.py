import random

from maze import MAZE, START, EXIT, BOX
from maze import QR_POSITIONS, ROWS, COLS
from maze import is_walkable

from clues import CLUES

from regions import (
    REGION_NAMES,
    get_region_cells,
    get_region_target,
    choose_random_region
)


# ==========================
# 地图状态
# ==========================

EXIT_GATE = frozenset((x, y) for x in range(27, 30) for y in range(2))

UNKNOWN = -1
WALL = 0
REVEALED = 1
EXPLORED = 2


# ==========================
# 机器人停车位置
# 保留原来的坐标配置
# ==========================

QR_STOP_POSITIONS = {
    "QR4": (10, 22),
    "QR5": (15, 22),
    "QR6": (15, 19),
    "QR7": (15, 25),
    "QR8": (20, 25),
    "QR9": (20, 13),
    "QR10": (14, 13),
    "QR11": (14, 7),
    "QR12": (22, 7),
    "QR13": (22, 3),
    "QR14": (17, 3),
    "QR15": (28, 3),
    "QR16": (19, 3),
    "QR17": (17, 3)
}


# ==========================
# 特殊二维码
# 不参与普通随机奖励
# ==========================

SPECIAL_QRS = {
    "QR13",
    "QR15"
}


# ==========================
# 动态箱子二维码
# 不用于固定地图定位
# ==========================

BOX_QRS = {
    "BOX_left",
    "BOX_right"
}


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

        # 已扫描的固定二维码
        self.scanned_qrs = set()

        # 二维码扫描历史
        self.qr_history = []

        # 机器人当前位置
        self.robot_position = START

        # 最近识别的二维码
        self.last_qr = "START"

        # 最近解锁的区域
        self.last_reward = None

        # 已获得的二维码线索
        self.clues = {}

        # 谜题状态
        self.box_moved = False
        self.has_key = False

        # 动态障碍物
        self.dynamic_obstacles = set()

        # 箱子当前位置
        self.box_position = None

        # 已识别的箱子二维码
        self.scanned_box_qrs = set()

        # 已确认具有旋转空间的位置
        self.safe_turn_positions = set()

        # 已确认的机器人中心导航位置
        self.navigation_positions = set()

        # 是否启用实体导航模式
        self.physical_mode = False

        # 初始化入口区域
        self.reveal_area(9, 26, 11, 27)

        # 初始化机器人位置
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
    # 仅用于初始化及游戏奖励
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

                    self.observe_cell(
                        x,
                        y,
                        value
                    )


    # ==========================
    # 模拟机器人观测周围环境
    # 仅用于电脑模拟
    # ==========================

    def observe_surroundings(self, radius=1):

        if self.physical_mode:

            raise RuntimeError(
                "Observação simulada indisponível "
                "no modo físico."
            )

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

    def is_exit_locked(self, x, y):
        return (x, y) in EXIT_GATE and not self.has_key

    def mark_explored(self, x, y):

        if self.is_exit_locked(x, y):
            return False

        if not self.in_bounds(x, y):
            return False

        if (x, y) in self.dynamic_obstacles:
            return False

        if self.physical_mode:

            # 实体模式不读取完整地图
            # 位置必须由实际导航或定位确认

            if self.get_cell(x, y) == WALL:
                return False

        else:

            # 模拟模式检查真实地图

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

            self.observe_cell(
                x,
                y,
                value
            )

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
    # 使用曼哈顿距离
    # ==========================

    def select_next_target(self):

        if self.current_target is not None:

            return self.current_target

        # 移除已经经过的目标
        for target in self.pending_targets.copy():

            if target in self.explored:

                self.pending_targets.remove(target)

                self.completed_targets.add(target)

        # 排除当前被动态障碍物阻挡的目标
        candidates = [
            target
            for target in self.pending_targets
            if self.is_known_walkable(*target)
        ]

        if not candidates:

            return None

        x, y = self.robot_position

        target = min(
            candidates,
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
    # 设置优先任务目标
    # 用于箱子任务及寻找出口
    # ==========================

    def set_priority_target(self, target):

        target = tuple(target)

        if not self.is_known_walkable(*target):
            return False

        # 保存之前尚未完成的探索目标
        previous = self.current_target

        if (
            previous is not None
            and previous != target
            and previous not in self.completed_targets
            and previous not in self.pending_targets
        ):

            self.pending_targets.append(previous)

        if target in self.pending_targets:

            self.pending_targets.remove(target)

        self.current_target = target

        self.planned_path.clear()

        print(f"Objetivo prioritário: {target}")

        return True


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
    # 处理动态箱子二维码
    # 不更新固定地图位置
    # 不触发随机地图奖励
    # ==========================

    def process_box_qr(self, qr_id):

        if qr_id not in BOX_QRS:
            return False

        self.scanned_box_qrs.add(qr_id)

        if qr_id != self.last_qr:

            self.qr_history.append(qr_id)

        self.last_qr = qr_id

        self.last_reward = None

        print(
            f"Código QR da caixa: {qr_id}"
        )

        # 箱子的实际位置必须由主程序确认
        # 不能仅凭二维码编号自动定位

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

        # 动态箱子二维码单独处理
        if qr_id in BOX_QRS:

            return self.process_box_qr(qr_id)

        # 检查固定二维码是否有效
        if qr_id not in QR_POSITIONS:

            print("Código QR inválido.")

            return False

        if qr_id == "QR13" and not self.box_moved:
            return False

        # 实体模式必须提供已确认的位置
        # 不允许仅凭二维码自动修改位置
        if robot_position is None:

            if self.physical_mode:

                print(
                    "Posição física não confirmada."
                )

                return False

            robot_position = QR_STOP_POSITIONS.get(
                qr_id
            )

        if robot_position is None:
            return False

        robot_position = tuple(robot_position)

        if not self.in_bounds(*robot_position):
            return False

        if robot_position in self.dynamic_obstacles:
            return False

        if self.physical_mode:

            if self.get_cell(*robot_position) == WALL:

                print("Posição inválida.")

                return False

        else:

            if not is_walkable(*robot_position):

                print(
                    f"Posição inválida: "
                    f"{robot_position}"
                )

                return False

        # 记录机器人实际经过的路径
        if path is not None:

            self.reveal_path(path)

        # 更新机器人位置
        if not self.update_position(*robot_position):

            return False

        # 保存二维码识别记录
        if qr_id != "QR15" or self.has_key:
            self.scanned_qrs.add(qr_id)

        # 保存二维码对应的线索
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

        # 实体模式登记已经实际经过的位置
        if self.physical_mode:

            self.navigation_positions.add(
                position
            )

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
    # 同时考虑动态障碍物
    # ==========================

    def is_known_walkable(self, x, y):

        if self.is_exit_locked(x, y):
            return False

        if (x, y) in self.dynamic_obstacles:

            return False

        return self.get_cell(x, y) in (
            REVEALED,
            EXPLORED
        )


    # ==========================
    # 判断二维码是否已经扫描
    # ==========================

    def is_qr_scanned(self, qr_id):

        if qr_id in BOX_QRS:

            return qr_id in self.scanned_box_qrs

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
    # 动态障碍物管理
    # ==========================

    def add_obstacle(self, position):

        position = tuple(position)

        if not self.in_bounds(*position):
            return False

        if position == self.robot_position:
            return False

        self.dynamic_obstacles.add(position)

        # 如果当前目标被阻挡
        # 将其放回等待目标列表
        if position == self.current_target:

            if position not in self.pending_targets:

                self.pending_targets.append(
                    position
                )

            self.current_target = None

            self.select_next_target()

        self.planned_path.clear()

        print(
            f"Obstáculo registado: {position}"
        )

        return True


    def remove_obstacle(self, position):

        position = tuple(position)

        self.dynamic_obstacles.discard(position)

        self.planned_path.clear()


    def is_dynamic_obstacle(self, x, y):

        return (x, y) in self.dynamic_obstacles


    def get_dynamic_obstacles(self):

        return self.dynamic_obstacles.copy()


    # ==========================
    # 箱子位置管理
    # ==========================

    def register_box(self, position=BOX):

        position = tuple(position)

        if not self.in_bounds(*position):
            return False

        if position == self.robot_position:
            return False

        if self.is_wall(*position):
            return False

        if self.box_position == position:
            return True

        if position in self.dynamic_obstacles:
            return False

        # 添加新的箱子障碍物
        if not self.add_obstacle(position):
            return False

        # 移除旧的箱子位置
        if self.box_position is not None:

            self.remove_obstacle(
                self.box_position
            )

        self.box_position = position

        print(
            f"Caixa localizada: {position}"
        )

        return True


    # ==========================
    # 更新箱子位置
    # 必须在推动结果得到确认后调用
    # ==========================

    def update_box_position(self, new_position):

        new_position = tuple(new_position)

        if self.box_position is None:
            return False

        if not self.in_bounds(*new_position):
            return False

        if new_position == self.robot_position:
            return False

        if new_position == self.box_position:
            return False

        if self.get_cell(*new_position) not in (
            REVEALED,
            EXPLORED
        ):

            return False

        if new_position in self.dynamic_obstacles:

            return False

        old_position = self.box_position

        # 登记箱子的新位置
        if not self.add_obstacle(new_position):

            return False

        # 移除箱子的旧位置
        self.remove_obstacle(old_position)

        self.box_position = new_position

        self.box_moved = True

        self.planned_path.clear()

        print(
            f"Nova posição da caixa: "
            f"{new_position}"
        )

        return True


    # ==========================
    # 获取箱子当前位置
    # ==========================

    def get_box_position(self):

        return self.box_position


    # ==========================
    # 钥匙管理
    # ==========================

    def obtain_key(self):

        # 必须确认箱子已经移动
        if not self.box_moved:

            print(
                "O puzzle ainda não foi resolvido."
            )

            return False

        # 必须识别钥匙二维码
        if "QR13" not in self.scanned_qrs:

            print(
                "Código QR da chave não encontrado."
            )

            return False

        self.has_key = True
        self.planned_path.clear()

        print("Chave obtida!")

        return True


    # ==========================
    # 获取钥匙状态
    # ==========================

    def get_key_status(self):

        return self.has_key


    # ==========================
    # 登记已确认的中心导航位置
    # ==========================

    def register_navigation_position(
        self,
        position
    ):

        position = tuple(position)

        if not self.is_known_walkable(*position):

            return False

        self.navigation_positions.add(
            position
        )

        return True


    # ==========================
    # 登记已确认的安全旋转位置
    # ==========================

    def register_safe_turn(self, position):

        position = tuple(position)

        if not self.is_known_walkable(*position):

            return False

        self.safe_turn_positions.add(position)

        return True


    # ==========================
    # 移除不再安全的旋转位置
    # ==========================

    def remove_safe_turn(self, position):

        self.safe_turn_positions.discard(
            tuple(position)
        )


    # ==========================
    # 判断当前位置是否允许旋转
    # ==========================

    def can_rotate(self, position=None):

        if position is None:

            position = self.robot_position

        position = tuple(position)

        return (
            position in self.safe_turn_positions

            and self.is_known_walkable(
                *position
            )
        )


    # ==========================
    # 判断机器人是否可以导航至指定位置
    # A* 使用此方法
    # ==========================

    def is_navigation_walkable(self, x, y):

        if not self.is_known_walkable(x, y):

            return False

        # 电脑模拟使用普通网格
        if not self.physical_mode:

            return True

        # 实体机器人只允许已确认的导航位置
        return (
            (x, y)
            in self.navigation_positions
        )


    # ==========================
    # 启用实体导航模式
    # ==========================

    def enable_physical_mode(self):

        self.physical_mode = True

        self.navigation_positions.add(
            self.robot_position
        )

        self.planned_path.clear()

        print(
            "Modo de navegação física ativado."
        )


    # ==========================
    # 启用电脑模拟模式
    # ==========================

    def enable_simulation_mode(self):

        self.physical_mode = False

        self.planned_path.clear()

        print(
            "Modo de simulação ativado."
        )


    # ==========================
    # 获取已获得的线索
    # ==========================

    def get_clues(self):

        return self.clues.copy()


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

            for x in range(
                min(COLS, len(MAZE[y]))
            )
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

        if not self.has_key or "QR15" not in self.scanned_qrs:

            print(
                "A saída necessita de uma chave."
            )

            return False

        print(
            "Escape Room concluído!"
        )

        return True


    # ==========================
    # 重置地图
    # ==========================

    def reset(self):

        rng = self.rng

        physical_mode = self.physical_mode

        self.__init__()

        self.rng = rng

        if physical_mode:

            self.enable_physical_mode()

        print("Mapa reiniciado.")