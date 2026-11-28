import heapq


# ==========================
# 地图方向
# ==========================

DIRECTIONS = (
    (0, -1),
    (1, 0),
    (0, 1),
    (-1, 0)
)


class PathPlanner:

    def __init__(self, fog_map):

        self.fog_map = fog_map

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

        return self.fog_map.is_navigation_walkable(
            *position
        )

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
    # 重建路径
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
    # A* 路径规划
    # ==========================

    def find_path(self, start, goal):
        start, goal = tuple(start), tuple(goal)
        if not self.is_walkable(start) or not self.is_walkable(goal):
            return None
        physical = self.fog_map.physical_mode
        initial = (start, getattr(self.fog_map, "heading", 0))
        queue = [(self.heuristic(start, goal), 0, initial)]
        costs = {initial: 0}
        parents = {}
        while queue:
            _, cost, state = heapq.heappop(queue)
            if cost != costs[state]:
                continue
            position, heading = state
            if position == goal:
                return [p for p,h in self.reconstruct_path(parents,state)]
            for neighbor in self.get_neighbors(position):
                direction = DIRECTIONS.index((neighbor[0]-position[0],neighbor[1]-position[1]))
                delta = (direction-heading)%4
                # 后退保持原朝向，横向移动需要安全转向
                if physical and delta in (1,3) and not self.fog_map.can_rotate(position):
                    continue
                new_heading = heading if physical and delta == 2 else direction
                next_state = (neighbor,new_heading)
                new_cost = cost + 1
                if new_cost < costs.get(next_state,float('inf')):
                    costs[next_state] = new_cost
                    parents[next_state] = state
                    heapq.heappush(queue,(new_cost+self.heuristic(neighbor,goal),new_cost,next_state))
        return None

    # ==========================
    # 路径长度
    # ==========================

    def get_path_cost(self, path):

        if not path:

            return float("inf")

        return len(path) - 1

    # ==========================
    # 规划当前目标
    # ==========================

    def plan_current_target(self):

        start = self.fog_map.robot_position

        goal = self.fog_map.current_target

        if goal is None:

            self.fog_map.set_planned_path(None)

            return None

        path = self.find_path(
            start,
            goal
        )

        self.fog_map.set_planned_path(path)

        if path is None:

            print(
                "Não existe um caminho conhecido "
                "até ao objetivo."
            )

            return None

        print(f"Posição atual: {start}")
        print(f"Objetivo: {goal}")
        print(f"Caminho: {path}")

        print(
            f"Custo: {self.get_path_cost(path)}"
        )

        return path

    # ==========================
    # 检查原有路径是否仍然有效
    # ==========================

    def validate_path(self, path):

        if not path:
            return False

        for position in path:

            if not self.is_walkable(position):

                return False

        for current, target in zip(
            path,
            path[1:]
        ):

            if self.heuristic(current, target) != 1:

                return False

        return True