import heapq

from itertools import count

from maze import (
    EXIT,
    EXIT_TARGET,
    EXIT_GATE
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


# ==========================
# 路径规划权重
# ==========================

# 前进一个地图单位的基础成本
MOVE_COST = 1.0

# 旋转90度的额外成本
TURN_COST = 0.3

# 后退一个地图单位的额外成本
BACKWARD_COST = 0.2

# 默认不惩罚已经访问过的位置
VISITED_COST = 0.0

# 探索模式下重复访问位置的额外成本
EXPLORATION_VISITED_COST = 0.2


class PathPlanner:

    def __init__(self, fog_map):

        self.fog_map = fog_map

        # 最近一次规划结果

        self.last_path = []

        self.last_cost = float("inf")

        self.last_goal = None

        self.last_start = None

        self.last_heading = NORTH

        # 路径搜索统计

        self.expanded_nodes = 0

        self.planning_count = 0

        self.failed_planning_count = 0


    # ==========================
    # 曼哈顿距离
    # ==========================

    def heuristic(self, position, goal):

        x1, y1 = position

        x2, y2 = goal

        return (
            abs(x1 - x2)
            + abs(y1 - y2)
        )


    # ==========================
    # 判断是否可以通行
    # ==========================

    def is_walkable(self, position):

        x, y = position

        # ??????????A*??
        if not self.fog_map.is_navigation_walkable(
            x, y
        ):
            return False

        # ???????
        if self.fog_map.is_dynamic_obstacle(
            x, y
        ):
            return False

        # ?????????????
        # ????QR15??
        if position in EXIT_GATE:

            if not self.fog_map.exit_authorized:
                return False

        return True


    # ==========================
    # 获取相邻节点
    # ==========================

    def get_neighbors(self, position):

        x, y = position

        neighbors = []

        for dx, dy in DIRECTIONS:

            neighbor = (
                x + dx,
                y + dy
            )

            if self.is_walkable(neighbor):

                neighbors.append(neighbor)

        return neighbors


    # ==========================
    # 获取相邻位置的方向
    # ==========================

    def get_direction(self, current, target):

        delta = (
            target[0] - current[0],
            target[1] - current[1]
        )

        if delta not in DIRECTIONS:

            raise ValueError(
                "Posições não adjacentes."
            )

        return DIRECTIONS.index(delta)


    # ==========================
    # 获取运动指令
    # 必须与 navigation.py 保持一致
    # ==========================

    def get_commands(
        self,
        current,
        target,
        heading
    ):

        direction = self.get_direction(
            current,
            target
        )

        delta = (
            direction - heading
        ) % 4

        if delta == 0:

            return ["FORWARD"]

        if delta == 1:

            return [
                "RIGHT",
                "FORWARD"
            ]

        if delta == 2:

            return ["BACKWARD"]

        return [
            "LEFT",
            "FORWARD"
        ]


    # ==========================
    # 计算运动后的方向
    # ==========================

    def get_next_heading(
        self,
        current,
        target,
        heading
    ):

        direction = self.get_direction(
            current,
            target
        )

        delta = (
            direction - heading
        ) % 4

        # 后退时机器人朝向不变

        if delta == 2:

            return heading

        return direction


    # ==========================
    # 计算单步运动成本
    # ==========================

    def get_step_cost(
        self,
        current,
        target,
        heading,
        exploration=False
    ):

        commands = self.get_commands(
            current,
            target,
            heading
        )

        cost = MOVE_COST

        for command in commands:

            if command in (
                "LEFT",
                "RIGHT"
            ):

                cost += TURN_COST

            elif command == "BACKWARD":

                cost += BACKWARD_COST

        # 探索时适当减少重复访问
        # 正常最优路径不使用额外访问惩罚

        if exploration:

            if self.fog_map.is_explored(*target):

                cost += EXPLORATION_VISITED_COST

        return cost


    # ==========================
    # 重建完整状态路径
    # ==========================

    def reconstruct_path(
        self,
        came_from,
        current
    ):

        path = [current]

        while current in came_from:

            current = came_from[current]

            path.append(current)

        path.reverse()

        return path


    # ==========================
    # 保存路径规划结果
    # ==========================

    def save_result(
        self,
        start,
        goal,
        heading,
        path,
        cost
    ):

        self.last_start = start

        self.last_goal = goal

        self.last_heading = heading

        self.last_path = (
            list(path)
            if path is not None
            else []
        )

        self.last_cost = cost

        if path is None:

            self.failed_planning_count += 1


    # ==========================
    # A* 最优路径规划
    # ==========================

    def find_path(
        self,
        start,
        goal,
        heading=None,
        exploration=False
    ):

        self.planning_count += 1

        self.expanded_nodes = 0

        if start is None or goal is None:

            self.save_result(
                start,
                goal,
                NORTH,
                None,
                float("inf")
            )

            return None

        start = tuple(start)

        goal = tuple(goal)

        if heading is None:

            heading = getattr(
                self.fog_map,
                "heading",
                NORTH
            )

        if heading not in range(4):

            return None

        # 起点和终点必须是已知可通行位置

        if (
            not self.is_walkable(start)
            or not self.is_walkable(goal)
        ):

            self.save_result(
                start,
                goal,
                heading,
                None,
                float("inf")
            )

            return None

        # 已经到达目标

        if start == goal:

            path = [start]

            self.save_result(
                start,
                goal,
                heading,
                path,
                0.0
            )

            return path

        # 搜索状态包含坐标和机器人朝向
        # 同一个坐标可以具有不同的朝向

        initial_state = (
            start,
            heading
        )

        # 用于处理优先级相同的节点

        sequence = count()

        # 优先队列
        # 格式：(f, h, 序号, g, 状态)

        queue = []

        initial_h = self.heuristic(
            start,
            goal
        ) * MOVE_COST

        heapq.heappush(
            queue,
            (
                initial_h,
                initial_h,
                next(sequence),
                0.0,
                initial_state
            )
        )

        # 到达每个状态的最低成本

        costs = {
            initial_state: 0.0
        }

        # 保存父节点

        parents = {}

        # 已完成搜索的状态

        closed = set()

        while queue:

            (
                _,
                _,
                _,
                current_cost,
                state
            ) = heapq.heappop(queue)

            # 跳过已经被更优路径替代的节点

            if current_cost > costs.get(
                state,
                float("inf")
            ):

                continue

            if state in closed:

                continue

            closed.add(state)

            self.expanded_nodes += 1

            position, current_heading = state

            # ==========================
            # 找到目标
            # ==========================

            if position == goal:

                state_path = self.reconstruct_path(
                    parents,
                    state
                )

                path = [
                    p
                    for p, h in state_path
                ]

                self.save_result(
                    start,
                    goal,
                    heading,
                    path,
                    current_cost
                )

                return path

            # ==========================
            # 搜索相邻节点
            # ==========================

            for neighbor in self.get_neighbors(
                position
            ):

                next_heading = (
                    self.get_next_heading(
                        position,
                        neighbor,
                        current_heading
                    )
                )

                next_state = (
                    neighbor,
                    next_heading
                )

                step_cost = self.get_step_cost(
                    position,
                    neighbor,
                    current_heading,
                    exploration=exploration
                )

                new_cost = (
                    current_cost
                    + step_cost
                )

                old_cost = costs.get(
                    next_state,
                    float("inf")
                )

                if new_cost >= old_cost:

                    continue

                costs[next_state] = new_cost

                parents[next_state] = state

                # 如果发现更优路径
                # 允许重新打开该状态

                closed.discard(next_state)

                h = self.heuristic(
                    neighbor,
                    goal
                ) * MOVE_COST

                f = new_cost + h

                heapq.heappush(
                    queue,
                    (
                        f,
                        h,
                        next(sequence),
                        new_cost,
                        next_state
                    )
                )

        # ==========================
        # 无法到达目标
        # ==========================

        self.save_result(
            start,
            goal,
            heading,
            None,
            float("inf")
        )

        return None


    # ==========================
    # 获取路径长度
    # 保留原来的接口
    # ==========================

    def get_path_cost(self, path):

        if not path:

            return float("inf")

        return len(path) - 1


    # ==========================
    # 获取考虑旋转后的实际规划成本
    # ==========================

    def get_weighted_path_cost(
        self,
        path,
        heading=None,
        exploration=False
    ):

        if not path:

            return float("inf")

        if heading is None:

            heading = getattr(
                self.fog_map,
                "heading",
                NORTH
            )

        if heading not in range(4):

            return float("inf")

        if not self.validate_path(path):

            return float("inf")

        cost = 0.0

        for current, target in zip(
            path,
            path[1:]
        ):

            cost += self.get_step_cost(
                current,
                target,
                heading,
                exploration=exploration
            )

            heading = self.get_next_heading(
                current,
                target,
                heading
            )

        return cost


    # ==========================
    # 将完整路径转换为运动指令
    # ==========================

    def path_to_commands(
        self,
        path,
        heading=None
    ):

        if not path:

            return []

        if heading is None:

            heading = getattr(
                self.fog_map,
                "heading",
                NORTH
            )

        if heading not in range(4):

            return []

        if not self.validate_path(path):

            return []

        result = []

        for current, target in zip(
            path,
            path[1:]
        ):

            commands = self.get_commands(
                current,
                target,
                heading
            )

            next_heading = (
                self.get_next_heading(
                    current,
                    target,
                    heading
                )
            )

            result.append({
                "from": current,
                "to": target,
                "commands": commands,
                "heading_before": heading,
                "heading_after": next_heading
            })

            heading = next_heading

        return result


    # ==========================
    # 规划当前目标
    # ==========================

    def plan_current_target(self):

        if not self.fog_map.is_position_valid():

            self.fog_map.set_planned_path([])

            print(
                "A aguardar localizacao do robo."
            )

            return None

        start = tuple(
            self.fog_map.robot_position
        )

        heading = self.fog_map.heading

        goal = self.fog_map.current_target

        # ????????????
        if goal is None:

            goal = self.fog_map.select_next_target()

        if goal is None:

            self.fog_map.set_planned_path([])

            return None

        goal = tuple(goal)

        path = self.find_path(
            start,
            goal,
            heading=heading
        )

        if path is not None and len(path) > 1:

            self.fog_map.set_planned_path(path)

            print(f"Posicao atual: {start}")
            print(f"Objetivo: {goal}")
            print(f"Caminho A*: {path}")
            print(f"Passos: {len(path) - 1}")

            return path

        # ???????????????
        if self.fog_map.priority_target is not None:

            self.fog_map.set_planned_path([])

            return path

        # ??????????????
        if self.fog_map.mission_phase != "EXPLORATION":

            self.fog_map.set_planned_path([])

            return path

        candidates = set(
            self.fog_map.pending_targets
        )

        # ??????????
        if goal != start:

            if goal not in self.fog_map.explored:

                if goal not in self.fog_map.pending_targets:

                    self.fog_map.pending_targets.append(goal)

        # ???????????????
        for y, row in enumerate(
            self.fog_map.known_map
        ):

            for x, value in enumerate(row):

                position = (x, y)

                if value != 1:
                    continue

                if position == start:
                    continue

                if position in self.fog_map.completed_targets:
                    continue

                if position in self.fog_map.explored:
                    continue

                if self.is_walkable(position):

                    candidates.add(position)

        candidates = sorted(
            position
            for position in candidates
            if position != start
            and position not in self.fog_map.explored
            and position not in self.fog_map.completed_targets
            and self.is_walkable(position)
        )

        target, path, cost = self.find_best_target(
            start,
            candidates,
            heading=heading,
            exploration=False
        )

        if target is None or path is None:

            self.fog_map.current_target = None

            self.fog_map.set_planned_path([])

            print(
                "Sem caminho conhecido. "
                "Exploracao Frontier necessaria."
            )

            return None

        self.fog_map.current_target = target

        if target in self.fog_map.pending_targets:

            self.fog_map.pending_targets.remove(target)

        self.fog_map.set_planned_path(path)

        print(f"Novo objetivo acessivel: {target}")
        print(f"Caminho A*: {path}")
        print(f"Custo: {cost:.2f}")

        return path


    # ==========================
    # 在多个目标中选择最优目标
    # ==========================

    def find_best_target(
        self,
        start,
        targets,
        heading=None,
        exploration=False
    ):

        if heading is None:

            heading = getattr(
                self.fog_map,
                "heading",
                NORTH
            )

        best_target = None

        best_path = None

        best_cost = float("inf")

        for target in targets:

            if target is None:

                continue

            target = tuple(target)

            if not self.is_walkable(target):

                continue

            path = self.find_path(
                start,
                target,
                heading=heading,
                exploration=exploration
            )

            if path is None:

                continue

            cost = self.get_weighted_path_cost(
                path,
                heading=heading,
                exploration=exploration
            )

            if cost < best_cost:

                best_target = target

                best_path = path

                best_cost = cost

        self.last_start = start

        self.last_goal = best_target

        self.last_heading = heading

        self.last_path = (
            list(best_path)
            if best_path is not None
            else []
        )

        self.last_cost = best_cost

        return (
            best_target,
            best_path,
            best_cost
        )


    # ==========================
    # 规划前往出口二维码的路径
    # ==========================

    def plan_exit_path(self):

        if not self.fog_map.has_key:

            print(
                "A saída continua bloqueada. "
                "É necessário obter a chave."
            )

            self.fog_map.set_planned_path([])

            return None

        if not self.fog_map.is_position_valid():

            print(
                "Posição desconhecida. "
                "É necessário localizar o robô."
            )

            self.fog_map.set_planned_path([])

            return None

        start = self.fog_map.robot_position

        # 首先前往出口二维码
        # 而不是直接穿过出口

        goal = EXIT_TARGET

        path = self.find_path(
            start,
            goal
        )

        self.fog_map.set_planned_path(
            path if path is not None else []
        )

        if path is None:

            print(
                "O caminho para a saída "
                "ainda não é conhecido."
            )

            return None

        print(
            f"Caminho para QR15: {path}"
        )

        return path


    # ==========================
    # 验证钥匙后规划离开迷宫
    # ==========================

    def plan_final_exit(self):

        if not self.fog_map.has_key:

            self.fog_map.set_planned_path([])

            print("Chave ainda nao obtida.")

            return None

        if not self.fog_map.exit_authorized:

            self.fog_map.set_planned_path([])

            print(
                "E necessario validar a chave no QR15."
            )

            return None

        if not self.fog_map.is_position_valid():

            self.fog_map.set_planned_path([])

            return None

        start = self.fog_map.robot_position

        path = self.find_path(
            start,
            EXIT,
            heading=self.fog_map.heading
        )

        # ??????????
        # ?????????????
        if path is None:

            _, path, _ = self.find_best_target(
                start,
                sorted(EXIT_GATE),
                heading=self.fog_map.heading
            )

        self.fog_map.set_planned_path(
            path if path is not None else []
        )

        if path is not None:

            print(f"Caminho final: {path}")

        else:

            print(
                "Caminho para a saida ainda desconhecido."
            )

        return path


    # ==========================
    # 箱子移动后重新规划
    # ==========================

    def replan_after_box_move(self):

        # 清除旧路径
        # 不清除地图记忆

        self.fog_map.set_planned_path([])

        self.last_path = []

        self.last_cost = float("inf")

        if not self.fog_map.box_moved:

            print(
                "A caixa ainda não foi deslocada."
            )

            return None

        if not self.fog_map.has_key:

            print(
                "A chave ainda não foi obtida."
            )

            return None

        # 推箱子之后必须先恢复定位

        if not self.fog_map.is_position_valid():

            print(
                "A aguardar nova localização "
                "após o movimento da caixa."
            )

            return None

        print(
            "A recalcular o caminho "
            "após mover a caixa."
        )

        return self.plan_exit_path()


    # ==========================
    # 检查原有路径是否仍然有效
    # ==========================

    def validate_path(self, path):

        if not path:

            return False

        for position in path:

            if not self.is_walkable(
                tuple(position)
            ):

                return False

        for current, target in zip(
            path,
            path[1:]
        ):

            if self.heuristic(
                current,
                target
            ) != 1:

                return False

        return True


    # ==========================
    # 获取路径中的下一步
    # ==========================

    def get_next_step(
        self,
        path=None,
        current=None
    ):

        if path is None:

            path = self.fog_map.planned_path

        if not path:

            return None

        if current is None:

            current = self.fog_map.robot_position

        current = tuple(current)

        path = [
            tuple(position)
            for position in path
        ]

        if current not in path:

            return None

        index = path.index(current)

        if index + 1 >= len(path):

            return None

        target = path[index + 1]

        if not self.is_walkable(target):

            return None

        return target


    # ==========================
    # 获取剩余路径
    # ==========================

    def get_remaining_path(
        self,
        path=None,
        current=None
    ):

        if path is None:

            path = self.fog_map.planned_path

        if not path:

            return []

        if current is None:

            current = self.fog_map.robot_position

        current = tuple(current)

        path = [
            tuple(position)
            for position in path
        ]

        if current not in path:

            return []

        index = path.index(current)

        return path[index:]


    # ==========================
    # 判断是否需要重新规划
    # ==========================

    def needs_replanning(self):

        path = self.fog_map.planned_path

        if not path:
            return True

        remaining = self.get_remaining_path(
            path
        )

        if not remaining:
            return True

        # ??????????????
        if not self.validate_path(remaining):

            return True

        target = self.fog_map.current_target

        if target is not None:

            if remaining[-1] != tuple(target):

                return True

        if len(remaining) <= 1:

            return True

        return False


    # ==========================
    # 重新规划当前路径
    # ==========================

    def replan(self):

        self.fog_map.set_planned_path([])

        print("A recalcular o caminho.")

        return self.plan_current_target()


    # ==========================
    # 获取最近一次规划结果
    # ==========================

    def get_last_path(self):

        return list(self.last_path)


    # ==========================
    # 获取最近一次规划成本
    # ==========================

    def get_last_cost(self):

        return self.last_cost


    # ==========================
    # 获取规划统计信息
    # ==========================

    def get_status(self):

        return {
            "start": self.last_start,

            "goal": self.last_goal,

            "heading": self.last_heading,

            "path": list(self.last_path),

            "path_length": (
                self.get_path_cost(
                    self.last_path
                )
            ),

            "weighted_cost": self.last_cost,

            "expanded_nodes": (
                self.expanded_nodes
            ),

            "planning_count": (
                self.planning_count
            ),

            "failed_planning_count": (
                self.failed_planning_count
            )
        }


    # ==========================
    # 重置规划器
    # 不修改地图记忆
    # ==========================

    def reset(self):

        self.last_path = []

        self.last_cost = float("inf")

        self.last_goal = None

        self.last_start = None

        self.last_heading = NORTH

        self.expanded_nodes = 0

        self.planning_count = 0

        self.failed_planning_count = 0

        self.fog_map.set_planned_path([])

        print(
            "Planeador de caminhos reiniciado."
        )