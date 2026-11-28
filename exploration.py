from collections import deque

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


class Exploration:

    def __init__(self, fog_map):

        self.fog_map = fog_map

        self.planner = PathPlanner(fog_map)

        # 当前探索边界
        self.current_frontier = None

        # 探索边界访问次数
        self.frontier_visits = {}

        # 当前探索模式
        self.mode = "IDLE"

        # 当前方向线索
        self.direction_hint = None

        # 线索获得时的位置
        self.hint_origin = None

        # 已经使用的线索
        self.used_clues = set()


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
            and not self.fog_map.is_exit_locked(*neighbor)

            and not self.fog_map.is_dynamic_obstacle(
                *neighbor
            )
        ]


    # ==========================
    # 判断是否属于探索边界
    # ==========================

    def is_frontier(self, position):

        if not self.fog_map.is_navigation_walkable(
            *position
        ):

            return False

        return bool(
            self.get_unknown_neighbors(position)
        )


    # ==========================
    # BFS 搜索当前可到达的位置
    # ==========================

    def get_reachable_cells(self):

        start = self.fog_map.robot_position

        if not self.fog_map.is_navigation_walkable(
            *start
        ):

            return {}

        queue = deque([start])

        distances = {
            start: 0
        }

        while queue:

            current = queue.popleft()

            for neighbor in self.get_neighbors(current):

                if neighbor in distances:

                    continue

                if not self.fog_map.is_navigation_walkable(
                    *neighbor
                ):

                    continue

                distances[neighbor] = (
                    distances[current] + 1
                )

                queue.append(neighbor)

        if self.fog_map.physical_mode:
            distances = {p: len(path)-1 for p in distances
                         if (path := self.planner.find_path(start,p)) is not None}
        return distances


    # ==========================
    # 寻找所有可到达的探索边界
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

        # 限制线索的影响范围
        # 避免线索完全控制路径规划

        return max(
            -3,
            min(3, projection)
        )


    # ==========================
    # 清除当前方向线索
    # ==========================

    def clear_hint(self):

        self.direction_hint = None

        self.hint_origin = None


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

        # 到达探索边界的距离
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

        # 二维码方向线索奖励
        hint = self.get_hint_bonus(frontier)

        score = (
            DISTANCE_WEIGHT * g

            + GOAL_WEIGHT * h

            - INFORMATION_WEIGHT * information

            + VISIT_WEIGHT * visits

            - HINT_WEIGHT * hint
        )

        return score


    # ==========================
    # 选择最佳探索边界
    # ==========================

    def choose_best_frontier(self, goal=None):

        frontiers = self.find_frontiers()

        current = self.fog_map.robot_position

        candidates = [
            (position, distance)

            for position, distance in frontiers

            if position != current and self.frontier_visits.get(position,0) == 0
        ]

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

        candidates = [

            (position, distance)

            for position, distance
            in reachable.items()

            if position != current

            and not self.fog_map.is_explored(
                *position
            )
        ]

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
    # 规划探索边界路径
    # ==========================

    def plan_frontier(self, goal=None):

        self.update_clues()

        frontier = self.choose_best_frontier(
            goal
        )

        # 没有探索边界时
        # 寻找尚未经过的已知道路

        if frontier is None:

            frontier = (
                self.choose_unexplored_position(
                    goal
                )
            )

        # 没有任何可用目标
        if frontier is None:

            self.current_frontier = None

            self.fog_map.set_planned_path(None)

            # 当前格子可能就是探索边界
            # 需要先观测，再继续规划

            if self.is_frontier(
                self.fog_map.robot_position
            ):

                self.mode = "OBSERVE"

                print(
                    "É necessário observar "
                    "o ambiente."
                )

            else:

                self.mode = "BLOCKED"

                print(
                    "Não existem caminhos "
                    "disponíveis."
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
    # 规划下一步行动
    # ==========================

    def plan_next_action(self):

        self.update_clues()

        # 检查是否已经到达目标
        self.fog_map.check_target_reached()

        # 检查是否已经到达探索边界
        self.check_frontier_reached()

        # 如果没有当前目标
        # 从等待列表中选择一个

        if self.fog_map.current_target is None:

            self.fog_map.select_next_target()

        goal = self.fog_map.current_target

        start = self.fog_map.robot_position

        # ==========================
        # 优先尝试 A*
        # ==========================

        if goal is not None:

            path = self.planner.find_path(
                start,
                goal
            )

            if path is not None and len(path) > 1:

                self.current_frontier = None

                self.mode = "ASTAR"

                self.fog_map.set_planned_path(path)

                print(
                    f"Modo A*: {goal}"
                )

                return path

        # ==========================
        # 无法到达目标
        # 使用 Frontier Exploration
        # ==========================

        return self.plan_frontier(goal)


    # ==========================
    # 判断是否到达探索边界
    # ==========================

    def check_frontier_reached(self):

        if self.current_frontier is None:

            return False

        if (
            self.fog_map.robot_position
            != self.current_frontier
        ):

            return False

        position = self.current_frontier

        self.frontier_visits[position] = (

            self.frontier_visits.get(
                position,
                0
            ) + 1
        )

        print(
            f"Fronteira alcançada: {position}"
        )

        self.current_frontier = None

        self.fog_map.set_planned_path(None)

        self.mode = "OBSERVE"

        return True


    # ==========================
    # 获取下一步位置
    # ==========================

    def get_next_step(self):

        path = self.fog_map.planned_path

        current = self.fog_map.robot_position

        if not path:

            return None

        if current not in path:

            self.fog_map.set_planned_path(None)

            return None

        index = path.index(current)

        if index + 1 >= len(path):

            return None

        next_position = path[index + 1]

        if not self.fog_map.is_navigation_walkable(
            *next_position
        ):

            self.fog_map.set_planned_path(None)

            return None

        return next_position


    # ==========================
    # 障碍物出现后重新规划
    # 仅登记已经确认位置的障碍物
    # ==========================

    def handle_obstacle(self, position):

        if not self.fog_map.add_obstacle(
            position
        ):

            return None

        self.current_frontier = None

        self.fog_map.set_planned_path(None)

        self.mode = "REPLANNING"

        print(
            "A recalcular o caminho."
        )

        return self.plan_next_action()


    # ==========================
    # 获取当前探索模式
    # ==========================

    def get_mode(self):

        return self.mode


    # ==========================
    # 获取当前探索边界
    # ==========================

    def get_current_frontier(self):

        return self.current_frontier


    # ==========================
    # 重置探索算法
    # ==========================

    def reset(self):

        self.current_frontier = None

        self.frontier_visits.clear()

        self.mode = "IDLE"

        self.direction_hint = None

        self.hint_origin = None

        self.used_clues.clear()

        self.fog_map.set_planned_path(None)