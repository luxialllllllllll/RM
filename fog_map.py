
from regions import (
    get_nearby_regions,
    get_reachable_cells,
    get_region_connection_score
)

import random

from maze import (
    MAZE,
    START,
    EXIT,
    BOX,
    BOX_left,
    BOX_right,
    BOX_FINAL,
    ROBOT_AFTER_PUSH,
    BOX_PUSH_HEADING,
    QR_POSITIONS,
    QR_STOP_POSITIONS,
    QR_HEADINGS,
    BOX_QR_HEADINGS,
    INITIAL_HEADING,
    INITIAL_REVEAL_AREA,
    EXIT_GATE,
    EXIT_TARGET,
    NORMAL_QRS,
    SPECIAL_QRS,
    BOX_QRS,
    DIRECTIONS,
    ROWS,
    COLS,
    is_walkable
)

from clues import (
    CLUES,
    get_clue,
    should_unlock_region
)

from regions import (
    REGION_NAMES,
    get_region_cells,
    get_region_target,
    choose_random_region,
    get_qr_region
)


# ==========================
# 地图状态
# ==========================

UNKNOWN = -1
WALL = 0
REVEALED = 1
EXPLORED = 2


# ==========================
# 游戏任务阶段
# ==========================

EXPLORATION = "EXPLORATION"
MECHANISM = "MECHANISM"
EXIT_SEARCH = "EXIT_SEARCH"
EXIT_AUTHORIZED = "EXIT_AUTHORIZED"
FINISHED = "FINISHED"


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

        # 随机解锁区域

        self.unlocked_regions = set()
        self.rewarded_qrs = set()

        # 普通探索目标

        self.pending_targets = []
        self.current_target = None
        self.completed_targets = set()

        # 优先任务目标

        self.priority_target = None

        # 暂停普通探索时保存的目标

        self.suspended_targets = []

        # 路径记录

        self.planned_path = []
        self.visited_path = []
        self.estimated_path = []
        # 独立保存每段路线，避免把定位跳变错误连接成实际轨迹。
        self.estimated_history = []
        self.reconciled_paths = []
        self.motion_anchor = START
        self.motion_legs = []
        self.motion_trace_reliable = True
        self.motion_trace_reconstructable = True
        self.motion_history_start = 0
        self.explored = set()

        # 二维码记录

        self.scanned_qrs = set()
        self.scanned_box_qrs = set()
        self.qr_history = []

        self.last_qr = "START"
        self.last_reward = None

        self.clues = {}

        # 机器人位置与朝向

        self.robot_position = START
        self.heading = INITIAL_HEADING

        # 位置是否具有可靠的定位参考

        self.position_valid = True

        self.position_source = "START"

        self.last_confirmed_position = START

        # 游戏任务状态

        self.mission_phase = EXPLORATION

        self.mechanism_found = False
        self.mechanism_activated = False

        self.box_moved = False
        self.has_key = False

        self.exit_authorized = False
        self.finished = False

        # 是否通过定时推动模拟机关成功

        self.mechanism_simulated = False

        # 动态障碍物

        self.dynamic_obstacles = set()

        self.box_position = None
        self.box_cells = set()

        self.box_position_estimated = False

        # 保留旧版导航接口
        # 不再要求提前登记所有导航位置

        self.safe_turn_positions = set()
        self.navigation_positions = set()

        self.physical_mode = False

        # 初始化入口附近地图

        self.reveal_area(
            *INITIAL_REVEAL_AREA
        )

        self.update_position(
            *START,
            heading=INITIAL_HEADING,
            confirmed=True,
            source="START"
        )


    # ==========================
    # 判断坐标是否有效
    # ==========================

    def in_bounds(self, x, y):

        return (
            0 <= x < COLS
            and 0 <= y < ROWS
        )


    # ==========================
    # 获取格子状态
    # ==========================

    def get_cell(self, x, y):

        if not self.in_bounds(x, y):

            return WALL

        return self.known_map[y][x]


    # ==========================
    # 更新观测到的格子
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

                    self.observe_cell(
                        x,
                        y,
                        value
                    )


    # ==========================
    # 模拟观测周围环境
    # ==========================

    def observe_surroundings(self, radius=1):

        # 实体模式不能直接读取完整地图
        # 来代替真实传感器观测

        if self.physical_mode:

            return False

        x, y = self.robot_position

        self.reveal_area(
            x - radius,
            y - radius,
            x + radius,
            y + radius
        )

        return True


    # ==========================
    # 记录前方观测信息
    # ==========================

    def observe_front(
        self,
        obstacle=False,
        distance=1,
        permanent=False
    ):

        if not self.position_valid:

            return None

        if self.heading not in range(4):

            return None

        x, y = self.robot_position

        dx, dy = DIRECTIONS[self.heading]

        position = (
            x + dx * distance,
            y + dy * distance
        )

        if not self.in_bounds(*position):

            return None

        if obstacle:

            # 已知墙壁不需要重复登记

            if self.is_wall(*position):

                return position

            # 只有明确确认是固定墙壁
            # 才修改静态地图

            if permanent:

                if not self.observe_cell(
                    *position,
                    WALL
                ):

                    self.add_obstacle(position)

            else:

                self.add_obstacle(position)

        else:

            # 不直接覆盖已经确认的墙壁

            if self.is_wall(*position):

                return None

            self.observe_cell(
                *position,
                REVEALED
            )

        return position


    # ==========================
    # 判断出口是否锁定
    # ==========================

    def is_exit_locked(self, x, y):

        return (
            (x, y) in EXIT_GATE
            and not self.exit_authorized
        )


    # ==========================
    # 标记已经探索的格子
    # ==========================

    def mark_explored(self, x, y):

        if not self.in_bounds(x, y):

            return False

        if self.is_exit_locked(x, y):

            return False

        if self.is_dynamic_obstacle(x, y):

            return False

        if self.get_cell(x, y) == WALL:

            return False

        if not self.physical_mode:

            if not is_walkable(x, y):

                return False

        self.known_map[y][x] = EXPLORED

        self.explored.add((x, y))

        return True


        # ==========================
    # 记录已经经过的路径
    # ==========================

    def is_trace_walkable(self, position):
        # 静态地图只用于限制显示和 QR 校正，不替代 A* 的已知地图。
        x, y = position
        return (self.in_bounds(x, y) and is_walkable(x, y)
                and not self.is_wall(x, y)
                and not self.is_exit_locked(x, y)
                and not self.is_dynamic_obstacle(x, y))

    def record_motion_progress(self, direction, delta_cells):
        # 记录已下发运动的方向与时间估计，而不是 A* 的未来路线。
        if direction not in range(4) or delta_cells <= 0:
            return
        if self.motion_legs and self.motion_legs[-1][0] == direction:
            old_direction, length = self.motion_legs[-1]
            self.motion_legs[-1] = (old_direction, length + delta_cells)
        else:
            self.motion_legs.append((direction, float(delta_cells)))

    def archive_estimated_path(self):
        if self.estimated_path:
            self.estimated_history.append(list(self.estimated_path))
            self.estimated_path.clear()

    def break_motion_trace(self, allow_reconstruction=False):
        # 保护后退、推箱子和失败的旋转等没有完整方向记录。
        # 不把这些动作前后的估算轨迹拼成一条已确认路线。
        self.archive_estimated_path()
        self.motion_trace_reliable = False
        self.motion_trace_reconstructable &= allow_reconstruction

    def infer_motion_path(self, destination, allow_uncertain=False):
        # 使用 QR 两端位置与实际下发的直线运动方向重建路线。
        # 不运行 A* 猜测历史；多个候选时保持估算状态。
        origin = tuple(self.motion_anchor)
        destination = tuple(destination)
        if ((not self.motion_trace_reliable and not allow_uncertain) or not self.motion_legs
                or not self.is_trace_walkable(origin)
                or not self.is_trace_walkable(destination)):
            return None
        if allow_uncertain and not self.motion_trace_reconstructable:
            return None

        if origin == destination:
            return None

        legs = [direction for direction, length in self.motion_legs if length > 0]
        if not legs or len(legs) > 8:
            return None

        def line_to_qr(position, direction, lateral_limit=1):
            # QR 停车坐标可能与通道实际行驶的横向位置相差一格。
            # 允许最后一格的横向校正，但所有格子必须是合法通道。
            dx, dy = DIRECTIONS[direction]
            rx, ry = destination[0] - position[0], destination[1] - position[1]
            forward = rx * dx + ry * dy
            lateral = rx * (-dy) + ry * dx
            if forward < 1 or abs(lateral) > lateral_limit:
                return None
            points = []
            for step in range(1, forward + 1):
                cell = (position[0] + dx * step, position[1] + dy * step)
                if not self.is_trace_walkable(cell):
                    return None
                points.append(cell)
            if lateral:
                # Include every lateral cell; never jump across walls or hide a gap.
                sign = 1 if lateral > 0 else -1
                end = points[-1]
                for step in range(1, abs(lateral) + 1):
                    cell = (end[0] - dy * sign * step, end[1] + dx * sign * step)
                    if not self.is_trace_walkable(cell):
                        return None
                    points.append(cell)
            return points

        # 纯直线运动直接由 QR 两端校正，避免时间偏差造成中间缺格。
        if len(legs) == 1:
            # QR13 moved left in the physical layout. Bridge the two-cell
            # offset for display only, never promote it to a confirmed path.
            qr8_to_qr13 = (allow_uncertain
                and origin == QR_STOP_POSITIONS['QR8']
                and destination == QR_STOP_POSITIONS['QR13']
                and legs[0] == 0)
            suffix = line_to_qr(origin, legs[0], 2 if qr8_to_qr13 else 1)
            return [origin] + suffix if suffix else None

        # 多次转向时仅接受与记录方向完全一致、且唯一的地图路线。
        # 搜索只是验证历史方向，不给机器人提供新的未知地图规划。
        candidates = set()
        budget = 3000
        exhausted = False

        def search(index, position, path):
            nonlocal budget, exhausted
            if len(candidates) > 1 or exhausted:
                return
            budget -= 1
            if budget < 0:
                exhausted = True
                return
            direction = legs[index]
            if index == len(legs) - 1:
                suffix = line_to_qr(position, direction, lateral_limit)
                if suffix:
                    candidates.add(tuple(path + suffix))
                return
            dx, dy = DIRECTIONS[direction]
            extension = []
            for step in range(1, max(ROWS, COLS) + 1):
                cell = (position[0] + dx * step, position[1] + dy * step)
                if not self.is_trace_walkable(cell):
                    break
                extension.append(cell)
                search(index + 1, cell, path + extension)
                if len(candidates) > 1 or exhausted:
                    return

        # 优先选择不需要横向修正的唯一方向一致路线。
        lateral_limit = 0
        search(0, origin, [origin])
        if not candidates and not exhausted:
            lateral_limit = 1
            search(0, origin, [origin])
        if exhausted or len(candidates) != 1:
            return None
        return list(next(iter(candidates)))

    def reveal_reconciled_corridor(self, path):
        # 补全 QR 校正路线两侧连续的通道，最多向每侧扩展两格。
        # 遇到墙壁即停止，避免穿墙解锁；不将其他区域整块解锁。
        if not path or not all(self.is_trace_walkable(p) for p in path):
            return False
        for a, b in zip(path, path[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            if abs(dx) + abs(dy) != 1:
                return False
        for a, b in zip(path, path[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            for x, y in (a, b):
                self.observe_cell(x, y, REVEALED)
                for side in (-1, 1):
                    for distance in (1, 2):
                        offset = side * distance
                        nx, ny = x - dy * offset, y + dx * offset
                        if not self.in_bounds(nx, ny):
                            break
                        if self.is_exit_locked(nx, ny) or self.is_dynamic_obstacle(nx, ny):
                            break
                        value = int(MAZE[ny][nx])
                        self.observe_cell(nx, ny, value)
                        if value == WALL:
                            break
        self.reveal_path(path)
        print(f'Percurso conciliado por QR: {len(path) - 1} células.')
        return True

    def reconcile_motion_trace(self, position):
        position = tuple(position)
        if (not self.motion_legs and not self.estimated_path
                and position == self.motion_anchor):
            # process_qr 和 sync_from_qr 会重复设置同一个 QR 位置。
            return
        path = self.infer_motion_path(position)
        if path and self.reveal_reconciled_corridor(path):
            self.estimated_path.clear()
            del self.estimated_history[self.motion_history_start:]
        else:
            # 路线不唯一或有未记录的移动：保留估算历史，不编造连接线。
            self.archive_estimated_path()
            # 短退等动作使历史失去确认资格，但唯一的方向一致路线
            # 仍可作为显示用估算线，不能用于解锁地图或导航。
            estimated_connection = self.infer_motion_path(position, allow_uncertain=True)
            if estimated_connection:
                del self.estimated_history[self.motion_history_start:]
                self.estimated_history.append(estimated_connection)
            if self.motion_legs:
                print('Percurso não verificável; histórico mantido como estimado.')
        self.motion_anchor = position
        self.motion_legs.clear()
        self.motion_trace_reliable = True
        self.motion_trace_reconstructable = True
        self.motion_history_start = len(self.estimated_history)

    def reveal_path(self, path):
        if path is None:
            return
        continuous = []
        for x, y in path:
            position = (x, y)
            if not self.is_trace_walkable(position) or not self.mark_explored(x, y):
                if continuous:
                    self.reconciled_paths.append(continuous)
                    continuous = []
                continue
            self.navigation_positions.add(position)
            if not self.visited_path or self.visited_path[-1] != position:
                self.visited_path.append(position)
            if continuous:
                previous = continuous[-1]
                distance = abs(previous[0] - x) + abs(previous[1] - y)
                if distance == 0:
                    continue
                if distance != 1:
                    self.reconciled_paths.append(continuous)
                    continuous = []
            continuous.append(position)
        if continuous:
            if not self.reconciled_paths or self.reconciled_paths[-1] != continuous:
                self.reconciled_paths.append(continuous)


    # ==========================
    # 补全入口到第一个二维码的通道
    # ==========================

    def reveal_start_corridor(self):

        start_x, start_y = START

        end_x, end_y = QR_STOP_POSITIONS["QR4"]

        if start_x != end_x:
            return False

        step = 1 if end_y > start_y else -1

        path = [
            (start_x, y)
            for y in range(
                start_y,
                end_y + step,
                step
            )
        ]

        # 检查整条直线路径是否有效

        for x, y in path:

            if not is_walkable(x, y):
                return False

            if self.is_dynamic_obstacle(x, y):
                return False

            if self.is_exit_locked(x, y):
                return False

        # 显示入口通道两侧的地图

        self.reveal_area(
            start_x - 1,
            min(start_y, end_y),
            start_x + 1,
            max(start_y, end_y)
        )

        # 记录机器人经过的中心路线

        self.reveal_path(path)

        print("Corredor inicial revelado.")

        return True

    # ==========================
    # 解锁指定区域
    # ==========================

    def unlock_region(
        self,
        region_id,
        add_target=True,
        reward=True
    ):

        if region_id in self.unlocked_regions:
            return None

        cells = get_region_cells(region_id)

        if not cells:
            return None

        # ???????????????
        for (x, y), value in cells.items():

            if self.known_map[y][x] == UNKNOWN:

                self.observe_cell(x, y, value)

        self.unlocked_regions.add(region_id)

        if reward:
            self.last_reward = region_id

        blocked = set(
            self.get_dynamic_obstacles()
        )

        if not self.exit_authorized:
            blocked.update(EXIT_GATE)

        # ???????????
        target = get_region_target(
            region_id,
            known_map=self.known_map,
            blocked_positions=blocked,
            current_position=self.robot_position,
            reachable_only=True
        )

        # ??????????
        # ???? Frontier ??????
        if target is None:

            target = get_region_target(
                region_id,
                known_map=self.known_map,
                blocked_positions=blocked,
                current_position=self.robot_position
            )

        if (
            add_target
            and target is not None
            and self.mission_phase == EXPLORATION
        ):

            self.add_target(target)

        print(
            f"Regiao desbloqueada: {region_id}"
        )

        if target is not None and add_target:

            print(
                f"Novo objetivo: {target}"
            )

        return target


    # ==========================
    # 随机解锁普通区域
    # ==========================

    def unlock_random_region(self):

        if self.mission_phase != EXPLORATION:
            return None

        blocked = set(
            self.get_dynamic_obstacles()
        )

        if not self.exit_authorized:
            blocked.update(EXIT_GATE)

        # ??????????????
        nearby = get_nearby_regions(
            self.robot_position,
            radius=2,
            include_special=False
        )

        for region_id in nearby:

            self.unlock_region(
                region_id,
                add_target=False,
                reward=False
            )

        # ??????????
        region_id = choose_random_region(
            self.known_map,
            rng=self.rng,
            current_position=self.robot_position,
            blocked_positions=blocked,
            excluded_regions=self.unlocked_regions
        )

        target = None

        if region_id is not None:

            target = self.unlock_region(
                region_id,
                add_target=True,
                reward=True
            )

            print(
                f"Recompensa do QR: {region_id}"
            )

        else:

            print(
                "Nao existem mais regioes "
                "para desbloquear."
            )

        # ????????????
        reachable = get_reachable_cells(
            self.known_map,
            self.robot_position,
            blocked
        )

        # ???????????????
        if (
            target is not None
            and target in reachable
            and target not in self.explored
            and target not in self.completed_targets
        ):

            previous = self.current_target

            if (
                previous is not None
                and previous != target
                and previous not in self.explored
                and previous not in self.pending_targets
            ):

                self.pending_targets.append(previous)

            if target in self.pending_targets:

                self.pending_targets.remove(target)

            self.current_target = target

        else:

            self.select_next_target()

        # ????????????
        self.clear_planned_path()

        print(
            f"Posicao atual: {self.robot_position}"
        )

        print(
            f"Objetivo atual: {self.current_target}"
        )

        print(
            f"Regioes desbloqueadas: "
            f"{sorted(self.unlocked_regions)}"
        )

        return target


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

        if target in self.explored:

            self.completed_targets.add(target)

            return False

        self.pending_targets.append(target)

        if (
            self.current_target is None
            and self.mission_phase == EXPLORATION
        ):

            self.select_next_target()

        return True


    # ==========================
    # 选择下一个探索目标
    # ==========================

    def select_next_target(self):

        # ??????????????
        if self.priority_target is not None:

            self.current_target = self.priority_target

            return self.current_target

        if self.mission_phase != EXPLORATION:

            return self.current_target

        # ???????????????
        if not self.is_position_valid():

            return self.current_target

        blocked = set(
            self.get_dynamic_obstacles()
        )

        if not self.exit_authorized:

            blocked.update(EXIT_GATE)

        reachable = get_reachable_cells(
            self.known_map,
            self.robot_position,
            blocked
        )

        previous = self.current_target

        if previous is not None:

            if previous in self.explored:

                self.completed_targets.add(previous)

            elif (
                previous not in self.completed_targets
                and previous not in self.pending_targets
            ):

                self.pending_targets.append(previous)

        self.current_target = None

        # ?????????
        self.pending_targets = [

            target

            for target in self.pending_targets

            if target not in self.explored
            and target not in self.completed_targets

        ]

        # ???????????
        candidates = [

            target

            for target in self.pending_targets

            if target in reachable
            and target != self.robot_position
            and self.is_navigation_walkable(*target)

        ]

        # ????????????????????
        if not candidates:

            candidates = [

                position

                for position in reachable

                if position != self.robot_position
                and position not in self.explored
                and position not in self.completed_targets
                and self.is_navigation_walkable(*position)

            ]

        # ????????? Frontier
        if not candidates:

            print(
                "Sem objetivos acessiveis. "
                "Exploracao Frontier necessaria."
            )

            return None

        target = min(
            candidates,
            key=lambda position: (
                reachable[position],
                position
            )
        )

        if target in self.pending_targets:

            self.pending_targets.remove(target)

        self.current_target = target

        print(
            f"Objetivo acessivel: {target}"
        )

        return target


    # ==========================
    # 设置优先任务目标
    # ==========================

    def set_priority_target(
        self,
        target,
        allow_unknown=True
    ):

        if target is None:

            return False

        target = tuple(target)

        if not self.in_bounds(*target):

            return False

        if self.is_exit_locked(*target):

            return False

        if self.is_wall(*target):

            return False

        if target in self.dynamic_obstacles:

            return False

        # 允许将未知位置作为任务目标
        # 但不允许 A* 直接穿越未知区域

        if not allow_unknown:

            if not self.is_known_walkable(*target):

                return False

        previous = self.current_target

        # 保存未完成的普通探索目标

        if (
            self.mission_phase == EXPLORATION
            and previous is not None
            and previous != target
            and previous != self.priority_target
            and previous not in self.completed_targets
            and previous not in self.pending_targets
        ):

            self.pending_targets.append(previous)

        if target in self.pending_targets:

            self.pending_targets.remove(target)

        self.priority_target = target

        self.current_target = target

        self.planned_path.clear()

        print(f"Objetivo prioritário: {target}")

        return True


    # ==========================
    # 清除优先任务目标
    # ==========================

    def clear_priority_target(self):

        if self.current_target == self.priority_target:

            self.current_target = None

        self.priority_target = None

        self.planned_path.clear()


    # ==========================
    # 检查是否到达目标
    # ==========================

    def check_target_reached(self):

        if self.current_target is None:

            return False

        if not self.position_valid:

            return False

        if self.robot_position != self.current_target:

            return False

        target = self.current_target

        # 机关和出口目标不能只根据坐标完成
        # 必须由对应的二维码或任务事件确认

        if self.mission_phase != EXPLORATION:

            return True

        print(f"Objetivo alcançado: {target}")

        self.completed_targets.add(target)

        self.current_target = None

        if self.priority_target == target:

            self.priority_target = None

        self.planned_path.clear()

        self.select_next_target()

        return True


    # ==========================
    # 暂停普通探索任务
    # ==========================

    def suspend_exploration(self):

        targets = self.pending_targets.copy()

        if (
            self.current_target is not None
            and self.current_target != self.priority_target
            and self.current_target not in targets
        ):

            targets.append(self.current_target)

        for target in targets:

            if target not in self.suspended_targets:

                self.suspended_targets.append(target)

        self.pending_targets.clear()

        self.current_target = None

        self.priority_target = None

        self.planned_path.clear()

        print("Exploração normal suspensa.")


    # ==========================
    # 恢复普通探索任务
    # ==========================

    def resume_exploration(self):

        self.mission_phase = EXPLORATION

        self.clear_priority_target()

        targets = self.suspended_targets.copy()

        self.suspended_targets.clear()

        for target in targets:

            self.add_target(target)

        self.select_next_target()

        print("Exploração normal retomada.")


    # ==========================
    # 保存二维码记录
    # ==========================

    def record_qr(self, qr_id):

        if qr_id in BOX_QRS:

            self.scanned_box_qrs.add(qr_id)

        else:

            self.scanned_qrs.add(qr_id)

        clue = get_clue(qr_id)

        if clue is not None:

            self.clues[qr_id] = clue

        if qr_id != self.last_qr:

            self.qr_history.append(qr_id)

        self.last_qr = qr_id

        self.last_reward = None

        self.planned_path.clear()

        print(f"Código QR registado: {qr_id}")


    # ==========================
    # 处理动态箱子二维码
    # ==========================

    def process_box_qr(self, qr_id):

        if qr_id not in BOX_QRS:

            return False

        # 必须先发现机关

        if not self.mechanism_found:

            print("O mecanismo ainda não foi descoberto.")

            return False

        # 箱子移动后不能使用原始坐标重新定位

        if self.box_moved:

            self.record_qr(qr_id)

            print("A caixa já foi deslocada.")

            return True

        # 记录箱子的初始位置

        if self.box_position is None:

            if not self.register_box(BOX):

                return False

        # 根据箱子两侧二维码进行逻辑定位

        if qr_id == "BOX_right":

            position = BOX_right

        else:

            position = BOX_left

        heading = BOX_QR_HEADINGS[qr_id]

        # 解锁箱子所在的任务区域

        region_id = get_qr_region(qr_id)

        if region_id is not None:

            self.unlock_region(
                region_id,
                add_target=False,
                reward=False
            )

        if not self.update_position(
            *position,
            heading=heading,
            confirmed=True,
            source=qr_id
        ):

            return False

        self.record_qr(qr_id)

        print(f"Código QR da caixa: {qr_id}")

        return True


    # ==========================
    # 处理固定二维码
    # ==========================

    def process_qr(
        self,
        qr_id,
        robot_position=None,
        path=None
    ):

        # 箱子二维码单独处理

        if qr_id in BOX_QRS:

            return self.process_box_qr(qr_id)

        if qr_id not in QR_POSITIONS:

            print("Código QR inválido.")

            return False

        # 获取二维码对应的停车位置

        if robot_position is None:

            robot_position = (
                QR_STOP_POSITIONS.get(qr_id)
            )

        if robot_position is None:

            return False

        robot_position = tuple(robot_position)

        if not self.in_bounds(*robot_position):

            return False

        if robot_position in self.dynamic_obstacles:

            return False

        if self.is_exit_locked(*robot_position):

            return False

        if not is_walkable(*robot_position):

            print(
                f"Posição inválida: {robot_position}"
            )

            return False

        # 记录已经确认经过的路径
        # 不自动补全两个二维码之间的未知路线

                # 首次到达 QR4 时补全入口直线通道

        if (
            not self.physical_mode
            and qr_id == "QR4"
            and self.last_qr == "START"
            and self.last_confirmed_position == START
            and robot_position == QR_STOP_POSITIONS["QR4"]
        ):

            self.reveal_start_corridor()

        # 记录其他已经确认的移动路径

        if path is not None:

            self.reveal_path(path)

        # 固定二维码作为定位参考

        self.observe_cell(
            *robot_position,
            REVEALED
        )

        heading = QR_HEADINGS.get(qr_id)

        if not self.update_position(
            *robot_position,
            heading=heading,
            confirmed=True,
            source=qr_id
        ):

            return False

        self.record_qr(qr_id)

        # ==========================
        # 普通探索二维码
        # ==========================

        if should_unlock_region(qr_id):

            if qr_id not in self.rewarded_qrs:

                self.rewarded_qrs.add(qr_id)

                self.unlock_random_region()

            else:

                print(
                    "Código QR já registado. "
                    "Sem nova recompensa."
                )

        # ==========================
        # QR13：启动机关任务
        # ==========================

        elif qr_id == "QR13":

            # The one-row entrance (R9) lies between the vertical corridor
            # and the mechanism room. Reveal it only after confirming QR13;
            # do not mark it explored or promote the estimated approach trace.
            self.unlock_region("R9", add_target=False, reward=False)

            if not self.mechanism_found:

                self.start_mechanism()

        # ==========================
        # 箱子绕行线索
        # ==========================

        elif qr_id in (
            "QR14",
            "QR16",
            "QR17"
        ):

            if self.mechanism_found:

                region_id = get_qr_region(qr_id)

                if region_id is not None:

                    self.unlock_region(
                        region_id,
                        add_target=False,
                        reward=False
                    )

        # ==========================
        # QR18：出口辅助定位
        # ==========================

        elif qr_id in ("QR18", "QR19"):

            if self.has_key:

                print(
                    "Pista da saída encontrada."
                )

                # 只解锁二维码附近的道路
                # 不直接显示整个出口区域

                x, y = robot_position

                self.reveal_area(
                    x - 1,
                    y - 1,
                    x + 1,
                    y + 1
                )

                self.set_priority_target(
                    EXIT_TARGET,
                    allow_unknown=True
                )

        # ==========================
        # QR15：出口钥匙验证
        # ==========================

        elif qr_id == "QR15":

            if self.has_key:

                self.authorize_exit()

            else:

                print(
                    "Saída bloqueada. "
                    "É necessário obter a chave."
                )

        self.planned_path.clear()

        print(
            f"Posição do robô: "
            f"{self.robot_position}"
        )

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
    # 启动机关任务
    # ==========================

    def start_mechanism(self):

        if self.mechanism_found:

            return False

        self.suspend_exploration()

        self.mechanism_found = True

        self.mission_phase = MECHANISM

        # 解锁机关区域

        region_id = get_qr_region("QR13")

        if region_id is not None:

            self.unlock_region(
                region_id,
                add_target=False,
                reward=False
            )

        # 下一目标是箱子右侧

        self.set_priority_target(
            BOX_right,
            allow_unknown=True
        )

        print("Mecanismo descoberto!")

        print("Novo objetivo: encontrar a caixa.")

        return True


    # ==========================
    # 更新机器人位置
    # ==========================

    def update_position(
        self,
        x,
        y,
        heading=None,
        confirmed=True,
        source="MOVEMENT"
    ):

        position = (x, y)

        if not self.in_bounds(x, y):

            return False

        if self.is_exit_locked(x, y):

            return False

        if position in self.dynamic_obstacles:

            return False

        if self.is_wall(x, y):

            return False

        if not self.physical_mode:

            if not is_walkable(x, y):

                return False

        if heading is not None:

            if heading not in range(4):

                return False

        # 确认位置才能登记为已探索

        if confirmed:

            if not self.mark_explored(x, y):

                return False

        if confirmed:
            if source in QR_POSITIONS or source in BOX_QRS:
                self.reconcile_motion_trace(position)
            elif source != "START":
                # 其他确认方式没有二维码提供的固定参考。
                self.archive_estimated_path()
                self.motion_anchor = position
                self.motion_legs.clear()
                self.motion_trace_reliable = True
                self.motion_trace_reconstructable = True
                self.motion_history_start = len(self.estimated_history)

        elif source == "AFTER_PUSH":
            self.break_motion_trace()

        self.robot_position = position

        if heading is not None:

            self.heading = heading

        self.position_valid = confirmed

        self.position_source = source

        if confirmed:

            self.last_confirmed_position = position

            self.navigation_positions.add(position)

            if (
                not self.visited_path
                or self.visited_path[-1] != position
            ):

                self.visited_path.append(position)

        else:

            if (
                not self.estimated_path
                or self.estimated_path[-1] != position
            ):

                self.estimated_path.append(position)

        self.check_target_reached()

        return True


    # ==========================
    # 更新估计位置
    # ==========================

    def start_estimated_motion(self):
        position = tuple(self.robot_position)
        if not self.estimated_path:
            self.estimated_path.append(position)
        elif self.estimated_path[-1] != position:
            self.archive_estimated_path()
            self.estimated_path.append(position)

    def update_estimated_position(
        self,
        position,
        heading=None,
        source="ESTIMATED"
    ):

        return self.update_position(
            *position,
            heading=heading,
            confirmed=False,
            source=source
        )


    # ==========================
    # 通过二维码重新定位
    # ==========================

    def relocalize(self, qr_id):

        if qr_id in BOX_QRS:

            return self.process_box_qr(qr_id)

        position = QR_STOP_POSITIONS.get(qr_id)

        heading = QR_HEADINGS.get(qr_id)

        if position is None:

            return False

        if not self.update_position(
            *position,
            heading=heading,
            confirmed=True,
            source=qr_id
        ):

            return False

        self.estimated_path.clear()

        self.planned_path.clear()

        print(
            f"Posição atualizada através de {qr_id}."
        )

        return True


    # ==========================
    # 标记位置不确定
    # ==========================

    def invalidate_position(
        self,
        source="UNKNOWN"
    ):

        if source not in ("CONTINUOUS_MOVEMENT", "SEGMENT_INTERRUPTED", "TURN_CLEARANCE", "TURN_NOT_STARTED"):
            self.break_motion_trace(allow_reconstruction=source == "TURN_RETREAT")
        self.position_valid = False

        self.position_source = source

        self.planned_path.clear()

        print(
            "Posição do robô não confirmada."
        )


    # ==========================
    # 获取位置可信状态
    # ==========================

    def is_position_valid(self):

        return self.position_valid


    # ==========================
    # 获取定位信息
    # ==========================

    def get_position_info(self):

        return {
            "position": self.robot_position,
            "heading": self.heading,
            "confirmed": self.position_valid,
            "source": self.position_source,
            "last_confirmed": (
                self.last_confirmed_position
            )
        }


    # ==========================
    # 更新机器人朝向
    # ==========================

    def update_heading(self, heading):

        if heading not in range(4):

            return False

        self.heading = heading

        return True


    # ==========================
    # 获取机器人朝向
    # ==========================

    def get_heading(self):

        return self.heading


    # ==========================
    # 判断格子状态
    # ==========================

    def is_explored(self, x, y):

        return self.get_cell(x, y) == EXPLORED


    def is_revealed(self, x, y):

        return self.get_cell(x, y) == REVEALED


    def is_unknown(self, x, y):

        return self.get_cell(x, y) == UNKNOWN


    def is_wall(self, x, y):

        return self.get_cell(x, y) == WALL


    # ==========================
    # 判断已知道路是否可通行
    # ==========================

    def is_known_walkable(self, x, y):

        if not self.in_bounds(x, y):

            return False

        if self.is_exit_locked(x, y):

            return False

        if self.is_dynamic_obstacle(x, y):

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
    # 保存规划路径
    # ==========================

    def set_planned_path(self, path):

        self.planned_path = (
            list(path)
            if path is not None
            else []
        )


    # ==========================
    # 获取规划路径
    # ==========================

    def get_planned_path(self):

        return self.planned_path.copy()


    # ==========================
    # 清除规划路径
    # ==========================

    def clear_planned_path(self):

        self.planned_path.clear()


    # ==========================
    # 添加动态障碍物
    # ==========================

    def add_obstacle(self, position):

        position = tuple(position)

        if not self.in_bounds(*position):

            return False

        if position == self.robot_position:

            return False

        self.dynamic_obstacles.add(position)

        # 普通目标被阻挡时重新选择目标

        if (
            position == self.current_target
            and position != self.priority_target
        ):

            if position not in self.pending_targets:

                self.pending_targets.append(position)

            self.current_target = None

            self.select_next_target()

        self.planned_path.clear()

        print(
            f"Obstáculo registado: {position}"
        )

        return True


    # ==========================
    # 删除动态障碍物
    # ==========================

    def remove_obstacle(self, position):

        position = tuple(position)

        # 箱子占据的位置必须通过箱子更新函数删除

        if position in self.box_cells:

            return False

        self.dynamic_obstacles.discard(position)

        self.planned_path.clear()

        return True


    # ==========================
    # 判断动态障碍物
    # ==========================

    def is_dynamic_obstacle(self, x, y=None):

        if y is None:
            x, y = x

        return (
            (x, y) in self.dynamic_obstacles
        )


    # ==========================
    # 获取动态障碍物
    # ==========================

    def get_dynamic_obstacles(self):

        return self.dynamic_obstacles.copy()


    # ==========================
    # 登记箱子位置
    # ==========================

    def register_box(
        self,
        position=BOX,
        occupied_cells=None
    ):

        position = tuple(position)

        if occupied_cells is None:

            cells = {position}

        else:

            cells = {
                tuple(p)
                for p in occupied_cells
            }

            cells.add(position)

        # 检查箱子占据的全部位置

        for cell in cells:

            if not self.in_bounds(*cell):

                return False

            if not is_walkable(*cell):

                return False

            if cell == self.robot_position:

                return False

            if (
                cell in self.dynamic_obstacles
                and cell not in self.box_cells
            ):

                return False

        # 删除箱子旧的占用范围

        self.dynamic_obstacles.difference_update(
            self.box_cells
        )

        # 登记箱子新的占用范围

        self.box_cells = cells

        self.dynamic_obstacles.update(cells)

        self.box_position = position

        self.box_position_estimated = False

        self.planned_path.clear()

        print(
            f"Caixa localizada: {position}"
        )

        return True


    # ==========================
    # 更新箱子位置
    # ==========================

    def update_box_position(
        self,
        new_position,
        occupied_cells=None,
        estimated=True
    ):

        if self.box_position is None:

            return False

        new_position = tuple(new_position)

        if new_position == self.box_position:

            return False

        old_position = self.box_position

        old_cells = self.box_cells.copy()

        # 如果没有提供新的占用范围
        # 保持箱子原来的形状并进行平移

        if occupied_cells is None:

            dx = new_position[0] - old_position[0]

            dy = new_position[1] - old_position[1]

            new_cells = {
                (x + dx, y + dy)
                for x, y in old_cells
            }

        else:

            new_cells = {
                tuple(p)
                for p in occupied_cells
            }

        new_cells.add(new_position)

        # 验证新的箱子位置

        for cell in new_cells:

            if not self.in_bounds(*cell):

                return False

            if not is_walkable(*cell):

                return False

            if cell == self.robot_position:

                return False

            if (
                cell in self.dynamic_obstacles
                and cell not in old_cells
            ):

                return False

        # 更新动态障碍物

        self.dynamic_obstacles.difference_update(
            old_cells
        )

        self.dynamic_obstacles.update(
            new_cells
        )

        self.box_cells = new_cells

        self.box_position = new_position

        self.box_position_estimated = estimated

        self.box_moved = True

        # 箱子原来占据的道路恢复可通行
        # 但不直接标记为机器人已经探索

        if not estimated:

            for x, y in old_cells - new_cells:

                self.observe_cell(
                    x,
                    y,
                    REVEALED
                )

        self.planned_path.clear()

        print(
            f"Nova posição da caixa: "
            f"{new_position}"
        )

        if estimated:

            print(
                "Posição da caixa estimada."
            )

        return True


    # ==========================
    # 获取箱子当前位置
    # ==========================

    def get_box_position(self):

        return self.box_position


    # ==========================
    # 获取箱子占据的位置
    # ==========================

    def get_box_cells(self):

        return self.box_cells.copy()


    # ==========================
    # 完成推动任务
    # ==========================

    def complete_push(
        self,
        success,
        box_position=BOX_FINAL,
        robot_position=ROBOT_AFTER_PUSH,
        occupied_cells=None,
        simulated=False
    ):

        if not success:

            self.invalidate_position(
                source="PUSH_FAILED"
            )

            print(
                "Não foi possível concluir "
                "o movimento da caixa."
            )

            return False

        if not self.mechanism_found:

            return False

        if "BOX_left" not in self.scanned_box_qrs:

            return False

        if self.mechanism_activated:

            return False

        robot_position = tuple(robot_position)

        if not self.in_bounds(*robot_position):

            return False

        if not is_walkable(*robot_position):

            return False

        # 推动后的位置不能直接视为精确定位

        if not self.update_box_position(
            box_position,
            occupied_cells=occupied_cells,
            estimated=simulated
        ):

            self.invalidate_position(
                source="PUSH_POSITION_ERROR"
            )

            return False

        if not self.update_estimated_position(
            robot_position,
            heading=BOX_PUSH_HEADING,
            source="AFTER_PUSH"
        ):

            self.invalidate_position(
                source="PUSH_POSITION_ERROR"
            )

            return False

        self.mechanism_activated = True

        self.mechanism_simulated = simulated

        self.planned_path.clear()

        if simulated:

            print(
                "Ativação simulada do mecanismo."
            )

        else:

            print(
                "Mecanismo ativado."
            )

        return self.obtain_key()


    # ==========================
    # 获取虚拟钥匙
    # ==========================

    def obtain_key(self):

        if self.has_key:

            return True

        # 必须先发现机关

        if not self.mechanism_found:

            print(
                "O mecanismo ainda não foi descoberto."
            )

            return False

        # 必须先完成推动任务

        if not self.box_moved:

            print(
                "A caixa ainda não foi deslocada."
            )

            return False

        # 必须确认机关任务成功

        if not self.mechanism_activated:

            print(
                "O mecanismo ainda não foi ativado."
            )

            return False

        # 必须读取过箱子左侧二维码

        if "BOX_left" not in self.scanned_box_qrs:

            print(
                "Código BOX_left não encontrado."
            )

            return False

        self.has_key = True

        self.planned_path.clear()

        print("Chave obtida!")

        self.start_exit_search()

        return True


    # ==========================
    # 获取钥匙状态
    # ==========================

    def get_key_status(self):

        return self.has_key


    # ==========================
    # 开始寻找出口
    # ==========================

    def start_exit_search(self):

        if not self.has_key:

            return False

        if self.exit_authorized:

            return False

        self.mission_phase = EXIT_SEARCH

        self.clear_priority_target()

        # 不清除已经探索的地图
        # 不清除二维码和历史路径
        # 不直接解锁整个出口区域

        self.set_priority_target(
            EXIT_TARGET,
            allow_unknown=True
        )

        print(
            "Novo objetivo: encontrar a saída."
        )

        print(
            "A calcular um novo caminho "
            "com base no mapa conhecido."
        )

        return True


    # ==========================
    # 验证钥匙并解锁出口
    # ==========================

    def authorize_exit(self):

        if not self.has_key:

            return False

        if "QR15" not in self.scanned_qrs:

            return False

        # 必须在获得钥匙后实际读取 QR15
        # 不能使用之前保存的扫描记录直接开门

        if self.last_qr != "QR15":

            return False

        self.exit_authorized = True

        self.mission_phase = EXIT_AUTHORIZED

        # 出口验证成功后解锁出口区域

        region_id = get_qr_region("QR15")

        if region_id is not None:

            self.unlock_region(
                region_id,
                add_target=False,
                reward=False
            )

        self.clear_priority_target()

        self.set_priority_target(
            EXIT,
            allow_unknown=False
        )

        print("Chave validada com sucesso.")

        print("Saída desbloqueada!")

        return True


    # ==========================
    # 获取出口授权状态
    # ==========================

    def is_exit_authorized(self):

        return self.exit_authorized


    # ==========================
    # 获取当前任务阶段
    # ==========================

    def get_mission_phase(self):

        return self.mission_phase


    # ==========================
    # 登记确认的导航位置
    # 保留旧版兼容接口
    # ==========================

    def register_navigation_position(
        self,
        position
    ):

        position = tuple(position)

        if not self.is_known_walkable(*position):

            return False

        self.navigation_positions.add(position)

        return True


    # ==========================
    # 登记旋转位置
    # 保留旧版兼容接口
    # ==========================

    def register_safe_turn(self, position):

        position = tuple(position)

        if not self.is_known_walkable(*position):

            return False

        self.safe_turn_positions.add(position)

        return True


    # ==========================
    # 删除旋转位置记录
    # ==========================

    def remove_safe_turn(self, position):

        self.safe_turn_positions.discard(
            tuple(position)
        )


    # ==========================
    # 判断逻辑位置是否允许旋转
    # ==========================

    def can_rotate(self, position=None):

        if position is None:

            position = self.robot_position

        position = tuple(position)

        # 不再要求提前登记旋转位置
        # 实际旋转安全由 robot.py 检测

        return self.is_known_walkable(
            *position
        )


    # ==========================
    # 判断位置是否允许导航
    # ==========================

    def is_navigation_walkable(self, x, y):

        # A* 允许规划所有已知可通行道路
        # 不要求机器人已经经过该位置

        return self.is_known_walkable(x, y)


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
    # 启用逻辑地图测试模式
    # ==========================

    def enable_simulation_mode(self):

        self.physical_mode = False

        self.planned_path.clear()

        print(
            "Modo de simulação ativado."
        )


    # ==========================
    # 获取二维码线索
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

            return 0.0

        explored_count = sum(
            1
            for x, y in self.explored
            if is_walkable(x, y)
        )

        return (
            explored_count / total
        ) * 100


    # ==========================
    # 获取已知地图百分比
    # ==========================

    def get_known_progress(self):

        known = sum(
            self.known_map[y][x] != UNKNOWN

            for y in range(ROWS)

            for x in range(COLS)
        )

        total = ROWS * COLS

        if total == 0:

            return 0.0

        return (
            known / total
        ) * 100


    # ==========================
    # 获取已知道路百分比
    # ==========================

    def get_known_walkable_progress(self):

        total = sum(
            row.count("1")
            for row in MAZE
        )

        if total == 0:

            return 0.0

        known = sum(
            1

            for y in range(ROWS)

            for x in range(COLS)

            if (
                is_walkable(x, y)
                and self.get_cell(x, y) in (
                    REVEALED,
                    EXPLORED
                )
            )
        )

        return (
            known / total
        ) * 100


    # ==========================
    # 获取二维码扫描历史
    # ==========================

    def get_qr_history(self):

        return self.qr_history.copy()


    # ==========================
    # 获取二维码扫描数量
    # ==========================

    def get_scanned_count(self):

        return (
            len(self.scanned_qrs)
            + len(self.scanned_box_qrs)
        )


    # ==========================
    # 获取游戏统计数据
    # ==========================

    def get_statistics(self):

        return {
            "exploration_progress": (
                self.get_progress()
            ),

            "known_progress": (
                self.get_known_progress()
            ),

            "known_walkable_progress": (
                self.get_known_walkable_progress()
            ),

            "scanned_qrs": (
                self.get_scanned_count()
            ),

            "unlocked_regions": (
                len(self.unlocked_regions)
            ),

            "visited_cells": (
                len(self.explored)
            ),

            "path_length": (
                len(self.visited_path)
            ),

            "has_key": self.has_key,

            "box_moved": self.box_moved,

            "mechanism_activated": (
                self.mechanism_activated
            ),

            "mechanism_simulated": (
                self.mechanism_simulated
            ),

            "exit_authorized": (
                self.exit_authorized
            ),

            "position_valid": (
                self.position_valid
            ),

            "mission_phase": (
                self.mission_phase
            ),

            "finished": self.finished
        }


    # ==========================
    # 确认到达出口
    # ==========================

    def reach_exit(
        self,
        confirmed=False
    ):

        if not self.has_key:

            print(
                "A saída necessita de uma chave."
            )

            return False

        if not self.exit_authorized:

            print(
                "A saída ainda não foi autorizada."
            )

            return False

        if self.robot_position != EXIT:

            return False

        # 实体模式不能仅凭估计坐标结束游戏

        if self.physical_mode and not confirmed:

            print(
                "Chegada física à saída "
                "ainda não confirmada."
            )

            return False

        self.finished = True

        self.mission_phase = FINISHED

        self.clear_priority_target()

        print("Escape Room concluído!")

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
