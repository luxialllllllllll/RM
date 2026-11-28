import heapq


# ==========================
# 地图状态
# ==========================

UNKNOWN = -1
WALL = 0
REVEALED = 1
EXPLORED = 2


# ==========================
# A* 路径规划
# ==========================

class PathPlanner:

    def __init__(self, fog_map):

        self.fog_map = fog_map

    # ==========================
    # 曼哈顿距离
    # ==========================

    def heuristic(self, position, goal):

        x1, y1 = position
        x2, y2 = goal

        return abs(x1 - x2) + abs(y1 - y2)

    # ==========================
    # 获取可通行的相邻格子
    # 只允许上下左右移动
    # ==========================

    def get_neighbors(self, position):

        x, y = position

        directions = [
            (0, -1),   # 上
            (1, 0),    # 右
            (0, 1),    # 下
            (-1, 0)    # 左
        ]

        neighbors = []

        for dx, dy in directions:

            nx = x + dx
            ny = y + dy

            if self.fog_map.is_known_walkable(nx, ny):

                neighbors.append((nx, ny))

        return neighbors

    # ==========================
    # 重建完整路径
    # ==========================

    def reconstruct_path(self, came_from, current):

        path = [current]

        while current in came_from:

            current = came_from[current]

            path.append(current)

        path.reverse()

        return path

    # ==========================
    # A* 搜索算法
    # ==========================

    def find_path(self, start, goal):

        start = tuple(start)
        goal = tuple(goal)

        # 检查起点是否可以通行
        if not self.fog_map.is_known_walkable(*start):

            return None

        # 检查目标是否可以通行
        if not self.fog_map.is_known_walkable(*goal):

            return None

        # 起点就是目标
        if start == goal:

            return [start]

        # 优先队列
        open_set = []

        heapq.heappush(
            open_set,
            (
                self.heuristic(start, goal),
                0,
                start
            )
        )

        # 记录每个节点的来源
        came_from = {}

        # 从起点到各节点的实际成本
        g_score = {
            start: 0
        }

        # 开始搜索
        while open_set:

            _, current_cost, current = heapq.heappop(
                open_set
            )

            # 忽略已经过期的队列记录
            if current_cost > g_score.get(
                current,
                float("inf")
            ):

                continue

            # 到达目标
            if current == goal:

                return self.reconstruct_path(
                    came_from,
                    current
                )

            # 检查相邻节点
            for neighbor in self.get_neighbors(current):

                # 每移动一个格子，成本为1
                tentative_g = g_score[current] + 1

                # 找到了更短的路线
                if tentative_g < g_score.get(
                    neighbor,
                    float("inf")
                ):

                    came_from[neighbor] = current

                    g_score[neighbor] = tentative_g

                    # A* 评估函数
                    f_score = (
                        tentative_g
                        + self.heuristic(neighbor, goal)
                    )

                    heapq.heappush(
                        open_set,
                        (
                            f_score,
                            tentative_g,
                            neighbor
                        )
                    )

        # 当前已知地图中不存在完整路线
        return None

    # ==========================
    # 计算路径长度
    # ==========================

    def get_path_cost(self, path):

        if not path:

            return float("inf")

        return len(path) - 1

    # ==========================
    # 规划前往当前目标的路线
    # ==========================

    def plan_current_target(self):

        start = self.fog_map.robot_position

        goal = self.fog_map.current_target

        # 当前没有探索目标
        if goal is None:

            self.fog_map.set_planned_path(None)

            print("Nenhum objetivo definido.")

            return None

        # 使用 A* 搜索路线
        path = self.find_path(start, goal)

        # 找不到完整路线
        if path is None:

            self.fog_map.set_planned_path(None)

            print(
                "Não existe um caminho conhecido "
                "até ao objetivo."
            )

            return None

        # 保存规划结果
        self.fog_map.set_planned_path(path)

        print(f"Posição atual: {start}")

        print(f"Objetivo: {goal}")

        print(f"Caminho encontrado: {path}")

        print(
            f"Custo do caminho: "
            f"{self.get_path_cost(path)}"
        )

        return path