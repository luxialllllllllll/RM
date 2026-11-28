from collections import deque

from path_planner import PathPlanner


# ==========================
# 探索算法配置
# ==========================

# 目标距离权重
GOAL_WEIGHT = 1.0

# 信息收益权重
INFORMATION_WEIGHT = 0.5

# 重复访问惩罚
VISIT_PENALTY = 2.0

# 四个移动方向
DIRECTIONS = [
    (0, -1),
    (1, 0),
    (0, 1),
    (-1, 0)
]


# ==========================
# 边界探索算法
# ==========================

class Exploration:

    def __init__(self, fog_map):

        self.fog_map = fog_map

        self.planner = PathPlanner(fog_map)

        # 当前探索边界
        self.current_frontier = None

        # 探索边界访问次数
        self.frontier_visits = {}

        # 当前规划模式
        self.mode = "IDLE"

    # ==========================
    # 获取相邻格子
    # ==========================

    def get_neighbors(self, position):

        x, y = position

        return [
            (x + dx, y + dy)
            for dx, dy in DIRECTIONS
        ]

    # ==========================
    # 获取相邻的未知格子
    # ==========================

    def get_unknown_neighbors(self, position):

        return [
            (x, y)
            for x, y in self.get_neighbors(position)
            if self.fog_map.is_unknown(x, y)
        ]

    # ==========================
    # 判断是否为探索边界
    # ==========================

    def is_frontier(self, position):

        if not self.fog_map.is_known_walkable(
            *position
        ):
            return False

        return bool(
            self.get_unknown_neighbors(position)
        )

    # ==========================
    # 使用 BFS 寻找当前可以到达的格子
    # 不允许穿越未知区域
    # ==========================

    def get_reachable_cells(self):

        start = self.fog_map.robot_position

        if not self.fog_map.is_known_walkable(
            *start
        ):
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

                if not self.fog_map.is_known_walkable(
                    *neighbor
                ):
                    continue

                distances[neighbor] = (
                    distances[current] + 1
                )

                queue.append(neighbor)

        return distances

    # ==========================
    # 获取所有可到达的探索边界
    # ==========================

    def find_frontiers(self):

        reachable = self.get_reachable_cells()

        frontiers = []

        for position in reachable:

            if self.is_frontier(position):

                frontiers.append(position)

        return frontiers

    # ==========================
    # 计算探索的信息收益
    # 未知相邻格子越多，探索价值越高
    # ==========================

    def get_information_gain(self, position):

        return len(
            self.get_unknown_neighbors(position)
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

        # 到达边界的实际移动成本
        movement_cost = distance

        # 边界到目标的预计距离
        goal_distance = 0

        if goal is not None:

            goal_distance = self.planner.heuristic(
                frontier,
                goal
            )

        # 探索的信息收益
        information_gain = (
            self.get_information_gain(frontier)
        )

        # 重复探索惩罚
        visits = self.frontier_visits.get(
            frontier,
            0
        )

        score = (
            movement_cost
            + GOAL_WEIGHT * goal_distance
            - INFORMATION_WEIGHT * information_gain
            + VISIT_PENALTY * visits
        )

        from clues import hint_bonus
        return score - hint_bonus(self.fog_map.clues, frontier, self.fog_map.robot_position)

    # ==========================
    # 选择最佳探索边界
    # ==========================

    def choose_best_frontier(self, goal=None):

        reachable = self.get_reachable_cells()

        candidates = []

        for position, distance in reachable.items():

            if not self.is_frontier(position):
                continue

            score = self.calculate_score(
                position,
                distance,
                goal
            )

            candidates.append(
                (score, distance, position)
            )

        # 没有可以到达的探索边界
        if not candidates:

            return None

        # 选择评分最低的边界
        candidates.sort()

        best_score, _, best_frontier = candidates[0]

        print(
            f"Melhor fronteira: "
            f"{best_frontier}"
        )

        print(
            f"Pontuação: "
            f"{best_score:.2f}"
        )

        return best_frontier

    # ==========================
    # 规划前往探索边界的路线
    # ==========================

    def plan_frontier(self, goal=None):

        frontier = self.choose_best_frontier(goal)

        if frontier is None:

            self.current_frontier = None

            self.mode = "BLOCKED"

            self.fog_map.set_planned_path(None)

            print(
                "Não existem fronteiras acessíveis."
            )

            return None

        start = self.fog_map.robot_position

        path = self.planner.find_path(
            start,
            frontier
        )

        if path is None:

            self.current_frontier = None

            self.mode = "BLOCKED"

            self.fog_map.set_planned_path(None)

            return None

        self.current_frontier = frontier

        self.mode = "FRONTIER"

        self.fog_map.set_planned_path(path)

        print(
            f"Caminho de exploração: {path}"
        )

        return path

    # ==========================
    # 自动选择路径规划策略
    # ==========================

    def plan_next_action(self):

        start = self.fog_map.robot_position

        goal = self.fog_map.current_target

        # 优先获取等待中的目标
        if goal is None:

            goal = self.fog_map.select_next_target()

        # 存在明确目标时，优先使用 A*
        if goal is not None:

            path = self.planner.find_path(
                start,
                goal
            )

            if path is not None:

                self.mode = "TARGET"

                self.current_frontier = None

                self.fog_map.set_planned_path(path)

                print(
                    "Modo: Navegação até ao objetivo"
                )

                print(f"Objetivo: {goal}")

                print(f"Caminho: {path}")

                return path

            print(
                "Objetivo sem caminho conhecido."
            )

            print(
                "A iniciar exploração de fronteiras."
            )

        # 没有完整路线时，探索未知区域
        return self.plan_frontier(goal)

    # ==========================
    # 判断是否到达当前探索边界
    # ==========================

    def check_frontier_reached(self):

        if self.current_frontier is None:

            return False

        if (
            self.fog_map.robot_position
            != self.current_frontier
        ):

            return False

        frontier = self.current_frontier

        self.frontier_visits[frontier] = (
            self.frontier_visits.get(frontier, 0)
            + 1
        )

        print(
            f"Fronteira alcançada: {frontier}"
        )

        self.current_frontier = None

        self.fog_map.set_planned_path(None)

        self.mode = "IDLE"

        return True

    # ==========================
    # 获取下一步移动坐标
    # ==========================

    def get_next_step(self):

        path = self.fog_map.planned_path

        if not path:

            return None

        current = self.fog_map.robot_position

        if current not in path:

            return None

        index = path.index(current)

        if index + 1 >= len(path):

            return None

        next_position = path[index + 1]

        if not self.fog_map.is_known_walkable(
            *next_position
        ):

            return None

        return next_position

    # ==========================
    # 获取当前运行模式
    # ==========================

    def get_mode(self):

        return self.mode

    # ==========================
    # 重置探索状态
    # ==========================

    def reset(self):

        self.current_frontier = None

        self.frontier_visits.clear()

        self.mode = "IDLE"