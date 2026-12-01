from collections import deque

from maze import (
    EXIT,
    EXIT_TARGET,
    NORMAL_QRS
)

from path_planner import PathPlanner


# ==========================
# 地图方向
# ==========================

DIRECTIONS = (
    (0, -1),
    (1, 0),
    (0, 1),
    (-1, 0)
)

DIRECTION_HINTS = {
    "NORTH": (0, -1),
    "EAST": (1, 0),
    "SOUTH": (0, 1),
    "WEST": (-1, 0)
}


# ==========================
# Frontier 评分权重
# ==========================

DISTANCE_WEIGHT = 1.0
GOAL_WEIGHT = 1.0
INFORMATION_WEIGHT = 0.5
VISIT_WEIGHT = 2.0
HINT_WEIGHT = 1.5
FAILURE_WEIGHT = 3.0


# ==========================
# 探索限制
# ==========================

MAX_FRONTIER_VISITS = 2
MAX_TARGET_FAILURES = 3
MAX_NO_PROGRESS = 6


# ==========================
# 探索阶段
# ==========================

EXPLORING = "EXPLORING"
PUZZLE = "PUZZLE"
FIND_EXIT = "FIND_EXIT"
EXITING = "EXITING"
FINISHED = "FINISHED"


class Exploration:

    def __init__(self, fog_map):

        self.fog_map = fog_map
        self.planner = PathPlanner(fog_map)

        # 当前任务阶段

        self.phase = EXPLORING
        self.mode = "IDLE"

        # 当前探索边界

        self.current_frontier = None

        # 探索记录

        self.frontier_visits = {}
        self.frontier_failures = {}
        self.target_failures = {}
        self.position_visits = {}

        # 暂时无法到达的目标

        self.blocked_targets = set()

        # 已经尝试观测的边界

        self.observed_frontiers = set()

        # 二维码方向线索

        self.direction_hint = None
        self.hint_origin = None
        self.used_clues = set()

        # 地图变化记录

        self.map_revision = 0
        self.last_map_signature = None

        # 防止连续无进展

        self.no_progress_count = 0

        # 探索统计

        self.planning_count = 0
        self.frontier_count = 0
        self.replanning_count = 0

        self.last_position = None
        self.last_goal = None

        self.last_map_signature = (
            self.get_map_signature()
        )


    # ==========================
    # 获取当前地图状态
    # ==========================

    def get_map_signature(self):

        known_map = tuple(
            tuple(row)
            for row in self.fog_map.known_map
        )

        obstacles = tuple(
            sorted(
                self.fog_map.get_dynamic_obstacles()
            )
        )

        return (
            known_map,
            obstacles,
            self.fog_map.box_moved,
            self.fog_map.has_key,
            self.fog_map.is_qr_scanned("QR15")
        )


    # ==========================
    # 检查地图是否发生变化
    # ==========================

    def refresh_map_state(self):

        signature = self.get_map_signature()

        if signature == self.last_map_signature:

            return False

        self.last_map_signature = signature

        self.map_revision += 1

        # 地图变化后允许重新尝试失败目标

        self.blocked_targets.clear()
        self.target_failures.clear()
        self.frontier_failures.clear()
        self.observed_frontiers.clear()

        self.no_progress_count = 0

        print(
            f"Mapa atualizado. "
            f"Versão: {self.map_revision}"
        )

        return True


    # ==========================
    # 获取相邻坐标
    # ==========================

    def get_neighbors(self, position):

        x, y = position

        neighbors = []

        for dx, dy in DIRECTIONS:

            nx = x + dx
            ny = y + dy

            if self.fog_map.in_bounds(nx, ny):

                neighbors.append((nx, ny))

        return neighbors


    # ==========================
    # 获取相邻未知区域
    # ==========================

    def get_unknown_neighbors(self, position):

        return [
            neighbor
            for neighbor in self.get_neighbors(position)

            if self.fog_map.is_unknown(*neighbor)

            and not self.fog_map.is_exit_locked(
                *neighbor
            )

            and not self.fog_map.is_dynamic_obstacle(
                *neighbor
            )
        ]


    # ==========================
    # 判断是否属于探索边界
    # ==========================

    def is_frontier(self, position):

        if not self.planner.is_walkable(position):

            return False

        return bool(
            self.get_unknown_neighbors(position)
        )


    # ==========================
    # BFS 搜索当前可到达区域
    # ==========================

    def get_reachable_cells(self):

        if not self.fog_map.is_position_valid():

            return {}

        start = self.fog_map.robot_position

        if not self.planner.is_walkable(start):

            return {}

        queue = deque([start])

        distances = {
            start: 0
        }

        while queue:

            current = queue.popleft()

            for neighbor in self.get_neighbors(
                current
            ):

                if neighbor in distances:

                    continue

                if not self.planner.is_walkable(
                    neighbor
                ):

                    continue

                distances[neighbor] = (
                    distances[current] + 1
                )

                queue.append(neighbor)

        return distances


    # ==========================
    # 寻找可到达的探索边界
    # ==========================

    def find_frontiers(self):

        reachable = self.get_reachable_cells()

        frontiers = []

        for position, distance in reachable.items():

            if self.is_frontier(position):

                frontiers.append(
                    (position, distance)
                )

        return frontiers


    # ==========================
    # 计算信息增益
    # ==========================

    def get_information_gain(self, position):

        return len(
            self.get_unknown_neighbors(position)
        )


    # ==========================
    # 更新二维码方向线索
    # ==========================

    def update_clues(self):

        clues = self.fog_map.get_clues()

        for qr_id, clue in clues.items():

            if qr_id in self.used_clues:

                continue

            self.used_clues.add(qr_id)

            # 普通探索只使用普通二维码线索
            # 机关二维码由 puzzle.py 管理

            if qr_id not in NORMAL_QRS:

                continue

            if self.phase != EXPLORING:

                continue

            if not isinstance(clue, dict):

                continue

            direction = clue.get("direction")

            if not isinstance(direction, str):

                continue

            direction = direction.upper()

            if direction not in DIRECTION_HINTS:

                continue

            self.direction_hint = direction

            self.hint_origin = (
                self.fog_map.robot_position
            )

            print(
                f"Nova pista de direção: "
                f"{direction}"
            )


    # ==========================
    # 计算方向线索奖励
    # ==========================

    def get_hint_bonus(self, position):

        if self.direction_hint is None:

            return 0

        if self.hint_origin is None:

            return 0

        dx, dy = DIRECTION_HINTS[
            self.direction_hint
        ]

        px, py = position
        ox, oy = self.hint_origin

        projection = (
            (px - ox) * dx
            + (py - oy) * dy
        )

        # 限制线索对规划的影响

        return max(
            -3,
            min(3, projection)
        )


    # ==========================
    # 清除方向线索
    # ==========================

    def clear_hint(self):

        self.direction_hint = None
        self.hint_origin = None


    # ==========================
    # 记录机器人访问位置
    # ==========================

    def register_position(self, position=None):

        if not self.fog_map.is_position_valid():

            return False

        if position is None:

            position = self.fog_map.robot_position

        position = tuple(position)

        # 防止同一位置在每次循环中重复计数

        if position == self.last_position:

            return False

        self.position_visits[position] = (
            self.position_visits.get(position, 0)
            + 1
        )

        self.last_position = position

        return True


    # ==========================
    # 获取位置访问次数
    # ==========================

    def get_visit_count(self, position):

        return self.position_visits.get(
            tuple(position),
            0
        )


    # ==========================
    # 计算探索边界评分
    # 分数越低，优先级越高
    # ==========================

    def calculate_score(
        self,
        frontier,
        distance,
        goal=None
    ):

        # 到达探索边界的成本

        g = distance

        # 探索边界到目标的距离

        h = 0

        if goal is not None:

            h = self.planner.heuristic(
                frontier,
                goal
            )

        # 信息增益

        information = self.get_information_gain(
            frontier
        )

        # 历史访问次数

        visits = self.frontier_visits.get(
            frontier,
            0
        )

        visits += self.get_visit_count(frontier)

        # 历史失败次数

        failures = self.frontier_failures.get(
            frontier,
            0
        )

        # 二维码方向线索

        hint = self.get_hint_bonus(frontier)

        score = (
            DISTANCE_WEIGHT * g

            + GOAL_WEIGHT * h

            - INFORMATION_WEIGHT * information

            + VISIT_WEIGHT * visits

            - HINT_WEIGHT * hint

            + FAILURE_WEIGHT * failures
        )

        return score


    # ==========================
    # 判断探索目标是否可用
    # ==========================

    def is_target_available(self, position):

        position = tuple(position)

        if position in self.blocked_targets:

            return False

        failures = self.target_failures.get(
            position,
            0
        )

        if failures >= MAX_TARGET_FAILURES:

            return False

        return True


    # ==========================
    # 判断探索边界是否可用
    # ==========================

    def is_frontier_available(self, position):

        position = tuple(position)

        if not self.is_target_available(position):

            return False

        if position in self.observed_frontiers:

            return False

        failures = self.frontier_failures.get(
            position,
            0
        )

        if failures >= MAX_TARGET_FAILURES:

            return False

        visits = self.frontier_visits.get(
            position,
            0
        )

        # 已经访问过的边界不永久禁止
        # 地图发生变化后可以重新考虑

        if visits >= MAX_FRONTIER_VISITS:

            if not self.get_unknown_neighbors(
                position
            ):

                return False

        return True


    # ==========================
    # 选择最佳探索边界
    # ==========================

    def choose_best_frontier(self, goal=None):

        frontiers = self.find_frontiers()

        current = self.fog_map.robot_position

        candidates = []

        for position, distance in frontiers:

            if position == current:

                continue

            if not self.is_frontier_available(
                position
            ):

                continue

            candidates.append(
                (position, distance)
            )

        if not candidates:

            return None

        best_position, best_distance = min(
            candidates,

            key=lambda item: (
                self.calculate_score(
                    item[0],
                    item[1],
                    goal
                ),
                item[1],
                item[0]
            )
        )

        print(
            f"Fronteira selecionada: "
            f"{best_position}"
        )

        print(
            f"Distância: {best_distance}"
        )

        return best_position


    # ==========================
    # 寻找尚未探索的已知道路
    # ==========================

    def choose_unexplored_position(
        self,
        goal=None
    ):

        reachable = self.get_reachable_cells()

        current = self.fog_map.robot_position

        candidates = []

        for position, distance in reachable.items():

            if position == current:

                continue

            if not self.is_target_available(
                position
            ):

                continue

            if self.fog_map.is_explored(*position):

                continue

            candidates.append(
                (position, distance)
            )

        if not candidates:

            return None

        best_position, _ = min(
            candidates,

            key=lambda item: (
                self.calculate_score(
                    item[0],
                    item[1],
                    goal
                ),
                item[1],
                item[0]
            )
        )

        return best_position


    # ==========================
    # 记录目标失败
    # ==========================

    def register_target_failure(
        self,
        position,
        frontier=False
    ):

        if position is None:

            return

        position = tuple(position)

        self.target_failures[position] = (
            self.target_failures.get(
                position,
                0
            ) + 1
        )

        if frontier:

            self.frontier_failures[position] = (
                self.frontier_failures.get(
                    position,
                    0
                ) + 1
            )

        failures = self.target_failures[position]

        if failures >= MAX_TARGET_FAILURES:

            self.blocked_targets.add(position)

            print(
                f"Objetivo temporariamente "
                f"bloqueado: {position}"
            )

        self.no_progress_count += 1


    # ==========================
    # 记录成功到达目标
    # ==========================

    def register_target_success(self, position):

        position = tuple(position)

        self.target_failures.pop(
            position,
            None
        )

        self.frontier_failures.pop(
            position,
            None
        )

        self.blocked_targets.discard(position)

        self.no_progress_count = 0


    # ==========================
    # 规划探索边界路径
    # ==========================

    def plan_frontier(self, goal=None):

        self.update_clues()

        # ?????????????????
        if not self.fog_map.is_position_valid():

            self.mode = "RELOCALIZING"

            return None

        start = tuple(
            self.fog_map.robot_position
        )

        # ????????
        frontier = self.choose_best_frontier(goal)

        # ????????????????
        if frontier is None or frontier == start:

            frontier = self.choose_unexplored_position(
                goal
            )

        # ????????????
        if frontier is not None and frontier != start:

            path = self.planner.find_path(
                start,
                frontier,
                heading=self.fog_map.heading,
                exploration=True
            )

            if path is not None and len(path) > 1:

                self.current_frontier = frontier

                self.mode = "FRONTIER"

                self.fog_map.set_planned_path(path)

                print(f"Fronteira: {frontier}")
                print(f"Caminho Frontier: {path}")

                return path

        # ???????????????
        candidates = []

        for y, row in enumerate(
            self.fog_map.known_map
        ):

            for x, value in enumerate(row):

                position = (x, y)

                if value != 1:
                    continue

                if position == start:
                    continue

                if position in self.fog_map.explored:
                    continue

                if not self.planner.is_walkable(position):
                    continue

                candidates.append(position)

        target, path, cost = (
            self.planner.find_best_target(
                start,
                candidates,
                heading=self.fog_map.heading,
                exploration=True
            )
        )

        if path is not None and len(path) > 1:

            self.current_frontier = target

            self.mode = "FRONTIER"

            self.fog_map.set_planned_path(path)

            print(f"Novo alvo: {target}")
            print(f"Caminho Frontier: {path}")

            return path

        # ??????????
        self.current_frontier = None

        self.fog_map.set_planned_path([])

        # ?????????????
        if self.is_frontier(start):

            self.mode = "OBSERVE"

            print(
                "Observacao do ambiente necessaria."
            )

        else:

            self.mode = "BLOCKED"

            print(
                "Sem caminhos conhecidos disponiveis."
            )

        return None


    # ==========================
    # 处理探索边界观测结果
    # ==========================

    def complete_observation(
        self,
        position=None,
        success=False
    ):

        if position is None:

            position = self.fog_map.robot_position

        position = tuple(position)

        changed = self.refresh_map_state()

        if changed:

            self.register_target_success(position)

            self.mode = "REPLANNING"

            return True

        # 没有新地图信息时
        # 不反复观测同一个位置

        self.observed_frontiers.add(position)

        if not success:

            self.register_target_failure(
                position,
                frontier=True
            )

        else:

            self.no_progress_count += 1

        self.mode = "REPLANNING"

        return False


    # ==========================
    # 检查是否到达探索边界
    # ==========================

    def check_frontier_reached(self):

        # ??????????????
        if not self.fog_map.is_position_valid():

            return False

        if self.current_frontier is None:

            return False

        position = tuple(
            self.fog_map.robot_position
        )

        if position != self.current_frontier:

            return False

        self.frontier_visits[position] = (
            self.frontier_visits.get(
                position,
                0
            ) + 1
        )

        print(
            f"Fronteira alcancada: {position}"
        )

        self.current_frontier = None

        self.fog_map.set_planned_path([])

        self.mode = "OBSERVE"

        return True


    # ==========================
    # 设置当前探索阶段
    # ==========================

    def set_phase(self, phase):

        valid_phases = (
            EXPLORING,
            PUZZLE,
            FIND_EXIT,
            EXITING,
            FINISHED
        )

        if phase not in valid_phases:

            raise ValueError(
                "Fase de exploração inválida."
            )

        if phase == self.phase:

            return False

        self.phase = phase

        self.current_frontier = None

        self.fog_map.set_planned_path([])

        self.blocked_targets.clear()
        self.target_failures.clear()
        self.frontier_failures.clear()
        self.observed_frontiers.clear()

        self.no_progress_count = 0

        # 进入机关和出口阶段后
        # 不再使用普通方向线索

        if phase != EXPLORING:

            self.clear_hint()

        self.mode = phase

        print(
            f"Nova fase de exploração: {phase}"
        )

        return True


    # ==========================
    # 进入机关阶段
    # ==========================

    def begin_puzzle(self):

        self.set_phase(PUZZLE)

        self.mode = "PUZZLE"

        print(
            "Exploração normal suspensa."
        )


    # ==========================
    # 获得钥匙后开始寻找出口
    # ==========================

    def begin_exit_search(self):

        if not self.fog_map.has_key:

            return False

        self.set_phase(FIND_EXIT)

        self.fog_map.set_priority_target(
            EXIT_TARGET
        )

        print(
            "Chave obtida. "
            "A procurar a saída."
        )

        return True


    # ==========================
    # 验证钥匙后开始离开迷宫
    # ==========================

    def begin_final_exit(self):

        if not self.fog_map.has_key:

            return False

        if not self.fog_map.is_qr_scanned(
            "QR15"
        ):

            return False

        self.set_phase(EXITING)

        self.fog_map.set_priority_target(EXIT)

        print(
            "Chave validada. "
            "A dirigir-se para a saída."
        )

        return True


    # ==========================
    # 规划出口探索路径
    # ==========================

    def plan_exit_search(self):

        if not self.fog_map.has_key:

            self.mode = "BLOCKED"

            return None

        if not self.fog_map.is_position_valid():

            self.mode = "RELOCALIZING"

            self.fog_map.set_planned_path([])

            return None

        start = self.fog_map.robot_position

        # 已到达二维码的地图参考位置
        # 仍需要实际识别二维码

        if start == EXIT_TARGET:

            self.mode = "SCAN_EXIT"

            self.fog_map.set_planned_path([])

            return None

        path = self.planner.plan_exit_path()

        if path is not None and len(path) > 1:

            self.mode = "EXIT_ASTAR"

            self.current_frontier = None

            self.fog_map.set_planned_path(path)

            return path

        # 出口区域尚未完全探索
        # 选择靠近出口的探索边界

        path = self.plan_frontier(EXIT_TARGET)

        if path is not None:

            self.mode = "EXIT_FRONTIER"

        return path


    # ==========================
    # 规划最后离开迷宫的路径
    # ==========================

    def plan_final_exit(self):

        if not self.fog_map.has_key:

            self.mode = "BLOCKED"

            return None

        if not self.fog_map.is_qr_scanned(
            "QR15"
        ):

            self.mode = "SCAN_EXIT"

            return None

        if not self.fog_map.is_position_valid():

            self.mode = "RELOCALIZING"

            return None

        path = self.planner.plan_final_exit()

        if path is None:

            self.mode = "BLOCKED"

            return None

        if len(path) == 1:

            # 到达地图出口位置
            # 不代表实体机器人已经离开迷宫

            self.mode = "EXIT_GATE_REACHED"

            return path

        self.mode = "EXITING"

        self.fog_map.set_planned_path(path)

        return path


    # ==========================
    # 选择普通探索目标
    # ==========================

    def select_exploration_target(self):

        # 检查原有目标是否完成

        self.fog_map.check_target_reached()

        current = self.fog_map.current_target

        if current is not None:

            if self.is_target_available(current):

                return current

            self.fog_map.current_target = None

        # 从随机解锁区域的等待列表中选择目标
        # 使用有限次数，避免无限循环

        pending_count = len(
            self.fog_map.pending_targets
        )

        for _ in range(pending_count):

            self.fog_map.select_next_target()

            target = self.fog_map.current_target

            if target is None:

                break

            if self.is_target_available(target):

                return target

            self.fog_map.current_target = None

        return None


    # ==========================
    # 规划下一步行动
    # ==========================

    def plan_next_action(self):

        self.update_clues()

        # ?????????
        if self.fog_map.finished:

            self.mode = "FINISHED"

            self.fog_map.set_planned_path([])

            return None

        # ?????????????
        # ???????????????
        if not self.fog_map.is_position_valid():

            remaining = self.planner.get_remaining_path()

            if (
                remaining
                and len(remaining) > 1
                and self.planner.validate_path(remaining)
            ):

                self.mode = "ESTIMATED"

                self.fog_map.set_planned_path(
                    remaining
                )

                return remaining

            self.mode = "RELOCALIZING"

            self.fog_map.set_planned_path([])

            return None

        # ????????????????
        self.fog_map.check_target_reached()

        self.check_frontier_reached()

        start = tuple(
            self.fog_map.robot_position
        )

        phase = self.fog_map.mission_phase

        # ==========================
        # ??????
        # ==========================

        if self.fog_map.exit_authorized:

            path = self.planner.plan_final_exit()

            if path is not None and len(path) > 1:

                self.mode = "EXITING"

                return path

            return self.plan_frontier(
                self.fog_map.current_target
            )

        # ==========================
        # ????????????
        # ==========================

        if self.fog_map.has_key:

            path = self.planner.plan_exit_path()

            if path is not None and len(path) > 1:

                self.mode = "EXIT_SEARCH"

                return path

            from maze import EXIT_TARGET

            return self.plan_frontier(
                EXIT_TARGET
            )

        # ==========================
        # ??????
        # ==========================

        if phase == "MECHANISM":

            self.mode = "PUZZLE"

            self.fog_map.set_planned_path([])

            # ????? puzzle ??????
            return None

        # ==========================
        # ????????
        # ==========================

        if self.fog_map.current_target is None:

            self.fog_map.select_next_target()

        goal = self.fog_map.current_target

        # ???????????????
        if goal is not None:

            path = self.planner.find_path(
                start,
                goal,
                heading=self.fog_map.heading,
                exploration=False
            )

            if path is not None and len(path) > 1:

                self.current_frontier = None

                self.mode = "ASTAR"

                self.fog_map.set_planned_path(path)

                print(f"Objetivo A*: {goal}")
                print(f"Caminho A*: {path}")
                print(f"Passos: {len(path) - 1}")

                return path

        # ???????????
        # ??????????
        path = self.planner.plan_current_target()

        if path is not None and len(path) > 1:

            self.current_frontier = None

            self.mode = "ASTAR"

            return path

        # ???????????
        # ?? Frontier ????
        return self.plan_frontier(goal)


    # ==========================
    # 获取下一步位置
    # ==========================

    def get_next_step(self):

        path = self.fog_map.planned_path

        if not path:

            return None

        current = tuple(
            self.fog_map.robot_position
        )

        remaining = self.planner.get_remaining_path(
            path=path,
            current=current
        )

        if not remaining or len(remaining) <= 1:

            return None

        if not self.planner.validate_path(remaining):

            self.fog_map.set_planned_path([])

            return None

        next_position = tuple(
            remaining[1]
        )

        if not self.planner.is_walkable(
            next_position
        ):

            self.fog_map.set_planned_path([])

            return None

        self.fog_map.set_planned_path(
            remaining
        )

        return next_position


    # ==========================
    # 获取当前规划路径
    # ==========================

    def get_planned_path(self):

        return list(
            self.fog_map.planned_path or []
        )


    # ==========================
    # 处理成功执行的导航步骤
    # ==========================

    def handle_step_success(self, position=None):

        if position is None:

            position = self.fog_map.robot_position

        self.register_position(position)

        self.no_progress_count = 0

        self.refresh_map_state()

        self.check_frontier_reached()

        if self.phase == EXPLORING:

            self.fog_map.check_target_reached()

        return True


    # ==========================
    # 处理导航失败
    # ==========================

    def handle_navigation_failure(
        self,
        position=None
    ):

        if position is None:

            position = self.current_frontier

        if position is None:

            position = self.fog_map.current_target

        if position is not None:

            self.register_target_failure(
                position,

                frontier=(
                    position == self.current_frontier
                )
            )

        else:

            self.no_progress_count += 1

        self.current_frontier = None

        self.fog_map.set_planned_path([])

        if not self.fog_map.is_position_valid():

            self.mode = "RELOCALIZING"

            return None

        self.mode = "REPLANNING"

        self.replanning_count += 1

        return self.plan_next_action()


    # ==========================
    # 障碍物出现后重新规划
    # ==========================

    def handle_obstacle(
        self,
        position=None,
        confirmed=False
    ):

        # 只有确认障碍物坐标后
        # 才能写入动态障碍物地图

        if position is not None and confirmed:

            self.fog_map.add_obstacle(
                tuple(position)
            )

        self.refresh_map_state()

        self.current_frontier = None

        self.fog_map.set_planned_path([])

        self.mode = "REPLANNING"

        self.replanning_count += 1

        print(
            "Obstáculo encontrado. "
            "A recalcular o caminho."
        )

        return self.handle_navigation_failure(
            position
        )


    # ==========================
    # 重新定位后的处理
    # ==========================

    def on_relocalized(self):

        if not self.fog_map.is_position_valid():

            return None

        self.last_position = None

        self.register_position()

        self.current_frontier = None

        self.no_progress_count = 0

        self.fog_map.set_planned_path([])

        self.refresh_map_state()

        self.mode = "REPLANNING"

        print(
            "Localização recuperada."
        )

        if self.phase == PUZZLE:

            return None

        return self.plan_next_action()


    # ==========================
    # 推箱子完成后的处理
    # ==========================

    def on_box_moved(self):

        if not self.fog_map.box_moved:

            return False

        if not self.fog_map.has_key:

            return False

        # 保留地图记忆和历史路线
        # 只清除旧规划结果

        self.current_frontier = None

        self.fog_map.set_planned_path([])

        self.refresh_map_state()

        self.clear_hint()

        self.planner.reset()

        self.begin_exit_search()

        print(
            "Mapa preservado após "
            "o movimento da caixa."
        )

        if not self.fog_map.is_position_valid():

            self.mode = "RELOCALIZING"

        return True


    # ==========================
    # 标记游戏完成
    # ==========================

    def finish(self):

        self.set_phase(FINISHED)

        self.mode = "FINISHED"

        self.fog_map.set_planned_path([])

        print(
            "Exploração concluída."
        )


    # ==========================
    # 获取当前探索模式
    # ==========================

    def get_mode(self):

        return self.mode


    # ==========================
    # 获取当前任务阶段
    # ==========================

    def get_phase(self):

        return self.phase


    # ==========================
    # 获取当前探索边界
    # ==========================

    def get_current_frontier(self):

        return self.current_frontier


    # ==========================
    # 获取当前方向线索
    # ==========================

    def get_direction_hint(self):

        return self.direction_hint


    # ==========================
    # 获取探索统计信息
    # ==========================

    def get_status(self):

        return {

            "phase": self.phase,

            "mode": self.mode,

            "current_frontier": (
                self.current_frontier
            ),

            "current_target": (
                self.fog_map.current_target
            ),

            "direction_hint": (
                self.direction_hint
            ),

            "frontier_visits": dict(
                self.frontier_visits
            ),

            "position_visits": dict(
                self.position_visits
            ),

            "target_failures": dict(
                self.target_failures
            ),

            "blocked_targets": list(
                self.blocked_targets
            ),

            "map_revision": (
                self.map_revision
            ),

            "no_progress_count": (
                self.no_progress_count
            ),

            "planning_count": (
                self.planning_count
            ),

            "frontier_count": (
                self.frontier_count
            ),

            "replanning_count": (
                self.replanning_count
            )
        }


    # ==========================
    # 重置探索算法
    # 不直接清除地图记忆
    # ==========================

    def reset(self):

        self.planner.reset()

        self.__init__(self.fog_map)

        self.fog_map.set_planned_path([])

        print(
            "Exploração reiniciada."
        )