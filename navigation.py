from robot import (
    OBSTACLE,
    COMPLETED,
    CANCELLED,
    BLOCKED,
    TIMEOUT,
    RETREAT_TIME,
    TURN_RETREAT_TIME,
    QR13_TURN_RETREAT_TIME,
    QR5_TURN_90_TIME,
    QR4_TURN_90_TIME,
    QR7_TURN_90_TIME,
    QR8_TURN_90_TIME,
    QR16_TURN_90_TIME,
    BOX_RIGHT_TURN_90_TIME,
    MAX_TURN_RETREATS,
    MAX_FORWARD_TIME,
    CELL_MOVE_TIME,
    MAX_SEGMENT_TIME,
    MAX_MOVE_TIME
)
from robot import ROTATE_THRESHOLD
from maze import QR_STOP_POSITIONS, BOX_right


# ==========================
# 方向配置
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

DIRECTION_NAMES = (
    "NORTH",
    "EAST",
    "SOUTH",
    "WEST"
)


# ==========================
# 定位状态
# ==========================

CONFIRMED = "CONFIRMED"
ESTIMATED = "ESTIMATED"
UNKNOWN = "UNKNOWN"


# ==========================
# 导航状态
# ==========================

IDLE = "IDLE"
MOVING = "MOVING"
ROTATING = "ROTATING"
RELOCALIZING = "RELOCALIZING"
REPLANNING = "REPLANNING"
RECOVERING = "RECOVERING"
ERROR = "ERROR"


# ==========================
# 连续导航配置
# ==========================

# 每次最多连续移动六个逻辑格子
MAX_CONTINUOUS_CELLS = 6

# 两次二维码定位之间允许的最大估计步数
MAX_ESTIMATED_STEPS = 6
POST_PUSH_RETREAT_STEP = 0.20
POST_PUSH_RETREAT_ATTEMPTS = 10
POST_PUSH_FRONT_CLEARANCE = 4400


# ==========================
# 导航控制器
# ==========================

class Navigation:

    def __init__(self, heading=NORTH):

        if heading not in range(4):

            raise ValueError(
                "Direção inicial inválida."
            )

        self.heading = heading

        self.heading_valid = True
        self.position_valid = True

        self.position_status = CONFIRMED

        self.state = IDLE

        self.last_command = None
        self.last_result = None
        self.last_target = None

        self.executed_steps = 0
        self.failed_steps = 0

        self.relocalization_count = 0

        self.estimated_steps = 0

        self.max_estimated_steps = (
            MAX_ESTIMATED_STEPS
        )

        # 连续路径执行记录

        self.last_segment = []

        self.last_segment_steps = 0

        self.completed_segments = 0

        self.failed_segments = 0


    # ==========================
    # 检查取消操作
    # ==========================

    def is_cancelled(self, cancelled=None):

        if cancelled is None:
            return False

        return bool(cancelled())


    # ==========================
    # 计算目标方向
    # ==========================

    def get_desired_heading(
        self,
        current,
        target
    ):

        delta = (
            target[0] - current[0],
            target[1] - current[1]
        )

        if delta not in DIRECTIONS:

            raise ValueError("Passo inválido.")

        return DIRECTIONS.index(delta)


    # ==========================
    # 计算单步运动指令
    # ==========================

    def commands(self, current, target):

        desired = self.get_desired_heading(
            current,
            target
        )

        turn = (
            desired - self.heading
        ) % 4

        if turn == 0:

            return ["FORWARD"]

        if turn == 1:

            return [
                "RIGHT",
                "FORWARD"
            ]

        if turn == 2:

            return ["BACKWARD"]

        return [
            "LEFT",
            "FORWARD"
        ]


    # ==========================
    # 计算转向指令
    # ==========================

    def get_turn_commands(self, desired):

        if isinstance(desired, str):

            desired = desired.upper()

            if desired not in DIRECTION_NAMES:

                raise ValueError(
                    "Direção inválida."
                )

            desired = DIRECTION_NAMES.index(
                desired
            )

        if desired not in range(4):

            raise ValueError(
                "Direção inválida."
            )

        turn = (
            desired - self.heading
        ) % 4

        return {
            0: [],
            1: ["RIGHT"],
            2: ["RIGHT", "RIGHT"],
            3: ["LEFT"]
        }[turn]


    # ==========================
    # 更新旋转后的逻辑方向
    # ==========================

    def confirm_turn(self, command):

        if command == "RIGHT":

            self.heading = (
                self.heading + 1
            ) % 4

        elif command == "LEFT":

            self.heading = (
                self.heading - 1
            ) % 4

        elif command == "UTURN":

            self.heading = (
                self.heading + 2
            ) % 4

        else:

            return False

        return True


    # ==========================
    # 同步地图中的方向
    # ==========================

    def sync_heading(self, fog_map):

        return fog_map.update_heading(
            self.heading
        )


    # ==========================
    # 执行90度旋转
    # ==========================

    async def execute_turn(
        self,
        client,
        robot,
        fog_map,
        direction,
        cancelled=None,
        on_update=None,
        after_push_retreat=False
    ):

        direction = direction.upper()

        if after_push_retreat and not (
                fog_map.has_key and self.heading_valid
                and self.heading == EAST and direction == "RIGHT"):
            raise ValueError("Rotação após afastamento: requer chave e direção este -> sul.")

        if direction not in (
            "LEFT",
            "RIGHT"
        ):

            raise ValueError(
                "Rotação inválida."
            )

        if self.is_cancelled(cancelled):

            await robot.stop()

            self.last_result = CANCELLED

            return False

        if not self.heading_valid:

            await robot.stop()

            print(
                "Orientação não confirmada."
            )

            return False

        self.state = ROTATING

        self.last_command = direction

        try:

            # 不再额外等待0.3秒
            # 底层rotate负责必要的停车等待

            await robot.stop()

            if not robot.sensors_available():

                self.last_result = "SENSOR_ERROR"

                self.state = ERROR

                return False

            # 使用独立的转向保护阈值
            # 不再使用普通前进减速阈值

            at_qr5 = (
                self.position_valid
                and tuple(fog_map.robot_position) == QR_STOP_POSITIONS["QR5"]
                and self.heading == EAST
            )
            pre_turn_retreat = 0.0
            at_qr17_right = (
                self.position_valid
                and tuple(fog_map.robot_position) == QR_STOP_POSITIONS["QR17"]
                and self.heading == NORTH
                and direction == "RIGHT"
            )
            short_pre_turn_retreat = 0.0
            at_box_right_left = (
                self.position_valid
                and getattr(fog_map, "last_qr", None) == "BOX_right"
                and tuple(fog_map.robot_position) == BOX_right
                and self.heading == WEST
                and direction == "LEFT"
            )
            at_qr7 = (
                self.position_valid
                and tuple(fog_map.robot_position) == QR_STOP_POSITIONS["QR7"]
                and self.heading == SOUTH
            )
            retreat_required = (
                pre_turn_retreat > 0 or short_pre_turn_retreat > 0
                or (not (after_push_retreat or at_box_right_left or at_qr7 or at_qr5) and robot.needs_turn_retreat())
            )
            retreat_duration = TURN_RETREAT_TIME
            at_qr13 = (
                self.position_valid
                and tuple(fog_map.robot_position) == QR_STOP_POSITIONS["QR13"]
                and self.heading == NORTH
            )
            if at_qr13:
                retreat_duration = QR13_TURN_RETREAT_TIME

            qr8_left_turn = (
                self.position_valid
                and tuple(fog_map.robot_position) == QR_STOP_POSITIONS["QR8"]
                and self.heading == EAST
                and direction == "LEFT"
            )
            qr5_right_turn = (
                self.position_valid
                and tuple(fog_map.robot_position) == QR_STOP_POSITIONS["QR5"]
                and self.heading == EAST
                and direction == "RIGHT"
            )
            turn_90_time = (
                QR4_TURN_90_TIME if (
                    self.position_valid
                    and tuple(fog_map.robot_position) == QR_STOP_POSITIONS["QR4"]
                    and self.heading == NORTH and direction == "RIGHT"
                )
                else QR5_TURN_90_TIME if qr5_right_turn
                else QR7_TURN_90_TIME if at_qr7 and direction == "LEFT"
                else BOX_RIGHT_TURN_90_TIME if at_box_right_left
                else QR16_TURN_90_TIME if (
                    self.position_valid
                    and getattr(fog_map, "last_qr", None) == "QR16"
                    and tuple(fog_map.robot_position) == QR_STOP_POSITIONS["QR16"]
                    and self.heading == SOUTH and direction == "RIGHT"
                )
                else QR8_TURN_90_TIME if qr8_left_turn else None
            )

            if retreat_required:

                print(
                    "A rotação pode alterar "
                    "a posição do robô."
                )

                self.invalidate_position(
                    fog_map,
                    source="TURN_CLEARANCE"
                )

                fog_map.clear_planned_path()

            success = await robot.rotate(
                client,
                direction,
                angle=90,
                cancelled=cancelled,
                on_update=on_update,
                retreat_duration=retreat_duration,
                pre_turn_retreat=pre_turn_retreat,
                retreat_attempts=0 if (after_push_retreat or at_qr17_right or at_box_right_left or at_qr7 or at_qr5) else 1 if at_qr13 else MAX_TURN_RETREATS,
                turn_90_time=turn_90_time,
                short_pre_turn_retreat=short_pre_turn_retreat,
                qr5_rotation_filter=qr5_right_turn,
                allow_box_contact=(at_qr17_right
                    and getattr(fog_map, "last_qr", None) == "QR17")
            )

            self.last_result = (
                robot.get_motion_result()
            )

            # 检查旋转过程中是否实际发生后退

            if robot.did_retreat_during_rotation():

                self.invalidate_position(
                    fog_map,
                    source="TURN_RETREAT"
                )

                fog_map.clear_planned_path()

                print(
                    "Recuo de preparação antes da rotação."
                )

            if not success:

                rotation_started = getattr(robot, "rotation_started", True)
                if rotation_started:
                    self.heading_valid = False

                self.invalidate_position(
                    fog_map,
                    source="TURN_FAILED" if rotation_started else "TURN_NOT_STARTED"
                )

                fog_map.clear_planned_path()

                print(
                    "Rotação interrompida." if rotation_started
                    else "Rotação não iniciada; orientação anterior mantida."
                )

                return False

            # 更新旋转后的方向

            self.confirm_turn(direction)

            self.sync_heading(fog_map)

            if not self.position_valid:

                self.state = RELOCALIZING

                fog_map.clear_planned_path()

                print(
                    "A aguardar nova localização."
                )

            else:

                self.state = IDLE

            print(
                f"Orientação estimada: "
                f"{self.get_heading()}"
            )

            return True

        except Exception:

            self.heading_valid = False

            self.invalidate_position(
                fog_map,
                source="TURN_ERROR"
            )

            fog_map.clear_planned_path()

            self.state = ERROR

            raise

        finally:

            # 只保证停车，不重复等待

            await robot.stop()


    # ==========================
    # 执行180度旋转
    # ==========================

    async def execute_uturn(
        self,
        client,
        robot,
        fog_map,
        direction="RIGHT",
        cancelled=None,
        on_update=None
    ):

        for _ in range(2):

            success = await self.execute_turn(
                client,
                robot,
                fog_map,
                direction,
                cancelled=cancelled,
                on_update=on_update
            )

            if not success:

                return False

        return True


    # ==========================
    # 转向指定绝对方向
    # ==========================

    async def face_direction(
        self,
        client,
        robot,
        fog_map,
        desired,
        cancelled=None,
        on_update=None
    ):

        if not self.heading_valid:

            await robot.stop()

            return False

        commands = self.get_turn_commands(
            desired
        )

        for command in commands:

            success = await self.execute_turn(
                client,
                robot,
                fog_map,
                command,
                cancelled=cancelled,
                on_update=on_update
            )

            if not success:

                return False

        return True


    # ==========================
    # 检查是否可以执行地图导航
    # ==========================

    def can_navigate(self):

        if not self.position_valid:

            return False

        if not self.heading_valid:

            return False

        if (
            self.estimated_steps
            >= self.max_estimated_steps
        ):

            return False

        return True


    # ==========================
    # 获取剩余估计步数
    # ==========================

    def get_remaining_estimated_steps(self):

        return max(
            0,
            self.max_estimated_steps
            - self.estimated_steps
        )


    # ==========================
    # 获取连续运动允许的最大步数
    # ==========================

    def get_max_segment_steps(self):

        time_limit = min(
            MAX_SEGMENT_TIME,
            MAX_MOVE_TIME
        )

        time_steps = int(
            time_limit / CELL_MOVE_TIME
        )

        return max(
            0,
            min(
                MAX_CONTINUOUS_CELLS,
                time_steps,
                self.get_remaining_estimated_steps()
            )
        )


    # ==========================
    # 更新估计位置
    # ==========================

    def update_estimated_position(
        self,
        fog_map,
        position,
        source="TIMED_MOVEMENT"
    ):

        success = (
            fog_map.update_estimated_position(
                position,
                heading=self.heading,
                source=source
            )
        )

        if not success:

            self.invalidate_position(
                fog_map,
                source="POSITION_UPDATE_FAILED"
            )

            return False

        self.position_status = ESTIMATED

        self.position_valid = True

        self.estimated_steps += 1

        print(
            f"Posição estimada: {position}"
        )

        return True


    # ==========================
    # 验证连续路径是否合法
    # ==========================

    def validate_path(
        self,
        fog_map,
        path
    ):

        if not path:

            return False

        path = [
            tuple(position)
            for position in path
        ]

        current = tuple(
            fog_map.robot_position
        )

        if path[0] != current:

            print(
                "O caminho não começa "
                "na posição atual."
            )

            return False

        for previous, target in zip(
            path,
            path[1:]
        ):

            delta = (
                target[0] - previous[0],
                target[1] - previous[1]
            )

            if delta not in DIRECTIONS:

                print(
                    "Caminho inválido."
                )

                return False

            if not fog_map.is_navigation_walkable(
                *target
            ):

                print(
                    f"Posição bloqueada "
                    f"ou desconhecida: {target}"
                )

                return False

        return True


    # ==========================
    # 提取连续同方向的路径
    # ==========================

    def get_straight_segment(
        self,
        fog_map,
        path,
        max_steps=None
    ):

        if not path or len(path) < 2:

            return []

        if not self.can_navigate():

            return []

        path = [
            tuple(position)
            for position in path
        ]

        current = tuple(
            fog_map.robot_position
        )

        if path[0] != current:

            return []

        limit = self.get_max_segment_steps()

        if max_steps is not None:

            limit = min(
                limit,
                max(0, int(max_steps))
            )

        if limit <= 0:

            return []

        direction = (
            path[1][0] - path[0][0],
            path[1][1] - path[0][1]
        )

        if direction not in DIRECTIONS:

            return []

        segment = [path[0]]

        for previous, target in zip(
            path,
            path[1:]
        ):

            if len(segment) - 1 >= limit:

                break

            delta = (
                target[0] - previous[0],
                target[1] - previous[1]
            )

            # 遇到拐角就结束当前连续路径

            if delta != direction:

                break

            # 不允许经过未知区域或障碍物

            if not fog_map.is_navigation_walkable(
                *target
            ):

                break

            segment.append(target)

        if len(segment) < 2:

            return []

        return segment


    # ==========================
    # 清除连续路径执行记录
    # ==========================

    def clear_segment(self):

        self.last_segment = []

        self.last_segment_steps = 0


    # ==========================
    # 处理连续路径失败
    # ==========================

    def fail_segment(
        self,
        fog_map,
        result,
        source=None
    ):

        self.last_result = result

        self.failed_steps += 1

        self.failed_segments += 1

        # 保留本段已经执行并显示的格数，失败时不跳到目标。

        fog_map.clear_planned_path()

        if source is not None:

            self.invalidate_position(
                fog_map,
                source=source
            )

        elif not self.position_valid:

            self.state = RELOCALIZING

        else:

            self.state = REPLANNING

        return False


    # ==========================
    # 执行连续直线路径
    # ==========================

    async def execute_segment(
        self,
        client,
        robot,
        fog_map,
        path,
        cancelled=None,
        on_update=None,
        max_steps=None
    ):

        self.clear_segment()

        try:

            if self.is_cancelled(cancelled):

                self.last_result = CANCELLED

                return False

            if not self.can_navigate():

                self.state = RELOCALIZING

                print(
                    "É necessário localizar "
                    "novamente o robô."
                )

                return False

            if not robot.sensors_available():

                return self.fail_segment(
                    fog_map,
                    "SENSOR_ERROR"
                )

            segment = self.get_straight_segment(
                fog_map,
                path,
                max_steps=max_steps
            )

            if not segment:

                return self.fail_segment(
                    fog_map,
                    BLOCKED
                )

            self.last_segment = list(segment)

            cells = len(segment) - 1

            current = segment[0]

            target = segment[-1]

            self.last_target = target

            desired = self.get_desired_heading(
                current,
                segment[1]
            )

            print("============================")

            print(
                f"Segmento planeado: {segment}"
            )

            print(
                f"Células consecutivas: {cells}"
            )

            # 计算目标方向与当前方向的差值

            difference = (
                desired - self.heading
            ) % 4

            backward = difference == 2

            # 保留原来的反向路径后退逻辑

            if not backward:

                success = await self.face_direction(
                    client,
                    robot,
                    fog_map,
                    desired,
                    cancelled=cancelled,
                    on_update=on_update
                )

                if not success:

                    return self.fail_segment(
                        fog_map,
                        robot.get_motion_result()
                    )

            # 旋转过程中发生后退时
            # 旧路径不再有效

            if not self.can_navigate():

                print(
                    "Segmento interrompido "
                    "para nova localização."
                )

                return self.fail_segment(
                    fog_map,
                    BLOCKED
                )

            # 再次检查取消操作

            if self.is_cancelled(cancelled):

                return self.fail_segment(
                    fog_map,
                    CANCELLED
                )

            # 再次检查传感器

            if not robot.sensors_available():

                return self.fail_segment(
                    fog_map,
                    "SENSOR_ERROR"
                )

            # 确认旋转后地图位置没有发生变化

            if tuple(
                fog_map.robot_position
            ) != current:

                return self.fail_segment(
                    fog_map,
                    BLOCKED,
                    source="SEGMENT_POSITION_CHANGED"
                )

            # 重新检查整个直线段

            if not self.validate_path(
                fog_map,
                segment
            ):

                return self.fail_segment(
                    fog_map,
                    BLOCKED
                )

            # 前进或后退前的障碍物检测
            robot.configure_forward_stop(
                not backward and self.heading == EAST
                and getattr(fog_map, "last_qr", None) == "QR4",
                approaching_qr7=(not backward and self.heading == SOUTH
                    and getattr(fog_map, "last_qr", None) == "QR5"))

            if backward:

                if robot.has_rear_obstacle():

                    print(
                        "Passagem traseira bloqueada."
                    )

                    return self.fail_segment(
                        fog_map,
                        OBSTACLE
                    )

                self.last_command = "BACKWARD"

            else:

                if robot.has_obstacle():
                    print("Passagem frontal bloqueada.")
                    if robot.is_close_to_wall():
                        robot.latch_wall_stop()
                        return self.fail_segment(fog_map, OBSTACLE)
                    return self.fail_segment(fog_map, BLOCKED)

                self.last_command = "FORWARD"

            self.state = MOVING

            print(
                f"A executar {cells} "
                "células sem paragens intermédias."
            )

            # 实际电机连续运行，进度回调在运动中逐格更新地图。
            # 后退时记录实际行进方向，而不是机器人头部朝向。
            reported_cells = 0.0
            progress_failed = False
            fog_map.start_estimated_motion()

            def update_progress(progress):
                nonlocal reported_cells, progress_failed
                progress = max(reported_cells, min(float(cells), progress))
                fog_map.record_motion_progress(desired, progress - reported_cells)
                reported_cells = progress
                completed = min(cells, int(progress + 1e-8))
                while self.last_segment_steps < completed:
                    position = segment[self.last_segment_steps + 1]
                    if not self.update_estimated_position(
                            fog_map, position, source="CONTINUOUS_SEGMENT"):
                        progress_failed = True
                        return False
                    self.executed_steps += 1
                    self.last_segment_steps += 1
                    # 已走过的部分从未来 A* 路径中移除。
                    remaining = fog_map.get_planned_path()
                    if position in remaining:
                        fog_map.set_planned_path(remaining[remaining.index(position):])
                return True

            success = await robot.move_cells(
                client, cells, backward=backward, cancelled=cancelled,
                on_update=on_update, on_progress=update_progress)

            self.last_result = robot.get_motion_result()

            if not success or progress_failed:
                print("Movimento contínuo interrompido.")
                return self.fail_segment(
                    fog_map, self.last_result,
                    source="SEGMENT_UPDATE_FAILED" if progress_failed else "SEGMENT_INTERRUPTED")

            if self.last_segment_steps != cells:
                return self.fail_segment(fog_map, BLOCKED, source="SEGMENT_UPDATE_FAILED")

            self.completed_segments += 1

            self.last_result = COMPLETED

            if self.can_navigate():

                self.state = IDLE

            else:

                self.state = RELOCALIZING

                print(
                    "Limite de posição "
                    "estimada atingido."
                )

            print(
                f"Segmento concluído: "
                f"{self.last_segment_steps} células."
            )

            print(
                f"Posição estimada final: "
                f"{fog_map.robot_position}"
            )

            print("============================")

            return True

        except Exception:

            self.failed_steps += 1

            self.failed_segments += 1

            self.invalidate_position(
                fog_map,
                source="SEGMENT_ERROR"
            )

            fog_map.clear_planned_path()

            self.state = ERROR

            raise

        finally:

            # 底层运动已经完成停车等待
            # 不再增加额外等待时间

            await robot.stop()


    # ==========================
    # 执行单个逻辑格子
    # ==========================

    async def execute_step(
        self,
        client,
        robot,
        fog_map,
        target,
        cancelled=None,
        clearance_confirmed=False,
        on_update=None
    ):

        target = tuple(target)

        current = tuple(
            fog_map.robot_position
        )

        # 保留原来的单步导航接口
        # 内部统一使用连续路径执行器

        return await self.execute_segment(
            client,
            robot,
            fog_map,
            [
                current,
                target
            ],
            cancelled=cancelled,
            on_update=on_update,
            max_steps=1
        )


    # ==========================
    # 执行完整规划路径
    # ==========================

    async def execute_path(
        self,
        client,
        robot,
        fog_map,
        path,
        cancelled=None,
        on_update=None,
        max_steps=None
    ):

        if not path:

            return False

        path = [
            tuple(position)
            for position in path
        ]

        if not self.validate_path(
            fog_map,
            path
        ):

            return False

        if len(path) == 1:

            self.last_result = COMPLETED

            return True

        total_steps = len(path) - 1

        if max_steps is not None:

            total_steps = min(
                total_steps,
                max(0, int(max_steps))
            )

        index = 0

        fog_map.set_planned_path(path)

        try:

            while index < total_steps:

                if self.is_cancelled(cancelled):

                    self.last_result = CANCELLED

                    return False

                if not self.can_navigate():

                    self.state = RELOCALIZING

                    fog_map.clear_planned_path()

                    return False

                remaining_steps = (
                    total_steps - index
                )

                remaining_path = path[index:]

                success = await self.execute_segment(
                    client,
                    robot,
                    fog_map,
                    remaining_path,
                    cancelled=cancelled,
                    on_update=on_update,
                    max_steps=remaining_steps
                )

                if not success:

                    fog_map.clear_planned_path()

                    return False

                moved = self.last_segment_steps

                if moved <= 0:

                    fog_map.clear_planned_path()

                    self.state = REPLANNING

                    return False

                index += moved

                fog_map.set_planned_path(
                    path[index:]
                )

                # 当前位置与路径估计位置不一致

                if tuple(
                    fog_map.robot_position
                ) != path[index]:

                    self.invalidate_position(
                        fog_map,
                        source="PATH_POSITION_MISMATCH"
                    )

                    fog_map.clear_planned_path()

                    return False

            return True

        finally:

            await robot.stop()


    # ==========================
    # 持续前进直到遇到障碍物
    # ==========================

    async def advance_until_obstacle(
        self,
        client,
        robot,
        fog_map,
        cancelled=None,
        on_update=None,
        max_duration=MAX_FORWARD_TIME
    ):

        self.state = MOVING

        self.last_command = "FORWARD"

        self.clear_segment()

        try:

            if self.is_cancelled(cancelled):

                self.last_result = CANCELLED

                return CANCELLED

            if not self.heading_valid:

                self.last_result = BLOCKED

                self.state = RELOCALIZING

                print(
                    "Orientação desconhecida."
                )

                return BLOCKED

            if not robot.sensors_available():

                self.last_result = "SENSOR_ERROR"

                self.state = ERROR

                return "SENSOR_ERROR"

            # 已经到达停车位置时
            # 不再启动电机
            robot.configure_forward_stop(self.heading == EAST
                and getattr(fog_map, "last_qr", None) == "QR4",
                approaching_qr7=(self.heading == SOUTH
                    and getattr(fog_map, "last_qr", None) == "QR5"))

            if robot.can_scan_at_wall():
                robot.latch_wall_stop()

                self.last_result = OBSTACLE

                print(
                    "Robô já se encontra "
                    "junto à parede."
                )

                return OBSTACLE

            # 无已知 A* 路径时仍按电机命令时间估算位置。
            # 静态地图只限制图标，未知格子不会因此变为已确认道路。
            dx, dy = DIRECTIONS[self.heading]
            reported_cells = 0.0
            displayed_cells = 0
            display_blocked = not fog_map.is_trace_walkable(tuple(fog_map.robot_position))
            fog_map.start_estimated_motion()
            self.position_valid = False
            self.position_status = ESTIMATED
            fog_map.position_valid = False
            fog_map.clear_planned_path()

            def update_progress(progress):
                nonlocal reported_cells, displayed_cells, display_blocked
                progress = max(reported_cells, progress)
                fog_map.record_motion_progress(self.heading, progress - reported_cells)
                reported_cells = progress
                while not display_blocked and displayed_cells < int(progress + 1e-8):
                    x, y = fog_map.robot_position
                    target = (x + dx, y + dy)
                    if not fog_map.is_trace_walkable(target):
                        # 显示不能穿墙；实体机器人仍由红外传感器停车。
                        display_blocked = True
                        break
                    if not fog_map.update_estimated_position(
                            target, heading=self.heading, source="FREE_ADVANCE"):
                        display_blocked = True
                        break
                    displayed_cells += 1
                    print(f"Posição estimada: {target}")

            result = await robot.move_until_obstacle(
                client, max_duration=max_duration, cancelled=cancelled,
                on_update=on_update, adaptive_speed=True,
                on_progress=update_progress)

            self.last_result = result

            # 持续运动没有精确距离信息
            # 必须重新通过二维码确认位置

            self.invalidate_position(
                fog_map,
                source="CONTINUOUS_MOVEMENT"
            )

            fog_map.clear_planned_path()

            if result == OBSTACLE:

                self.state = RELOCALIZING

                print(
                    "Obstáculo encontrado. "
                    "A aguardar leitura "
                    "do código QR."
                )

            elif result == TIMEOUT:

                self.state = RECOVERING

                print(
                    "Limite de avanço atingido."
                )

            elif result == BLOCKED:

                self.state = RECOVERING

                print(
                    "Passagem bloqueada."
                )

            elif result == CANCELLED:

                self.state = IDLE

            else:

                self.state = ERROR

            return result

        except Exception:

            self.invalidate_position(
                fog_map,
                source="CONTINUOUS_MOVEMENT_ERROR"
            )

            fog_map.clear_planned_path()

            self.state = ERROR

            raise

        finally:

            await robot.stop()


    # ==========================
    # 执行相对运动指令
    # ==========================

    async def execute_relative_action(
        self,
        client,
        robot,
        fog_map,
        action,
        cancelled=None,
        on_update=None
    ):

        action = action.upper()

        if action in (
            "LEFT",
            "TURN_LEFT",
            "COUNTERCLOCKWISE_90"
        ):

            return await self.execute_turn(
                client,
                robot,
                fog_map,
                "LEFT",
                cancelled=cancelled,
                on_update=on_update
            )

        if action in (
            "RIGHT",
            "TURN_RIGHT",
            "CLOCKWISE_90"
        ):

            return await self.execute_turn(
                client,
                robot,
                fog_map,
                "RIGHT",
                cancelled=cancelled,
                on_update=on_update
            )

        if action in (
            "UTURN",
            "TURN_180"
        ):

            return await self.execute_uturn(
                client,
                robot,
                fog_map,
                cancelled=cancelled,
                on_update=on_update
            )

        if action == "FORWARD":

            result = (
                await self.advance_until_obstacle(
                    client,
                    robot,
                    fog_map,
                    cancelled=cancelled,
                    on_update=on_update
                )
            )

            return result == OBSTACLE

        if action == "BACKWARD":

            return await self.retreat_from_obstacle(
                client,
                robot,
                fog_map,
                cancelled=cancelled,
                on_update=on_update
            )

        if action == "STOP":

            await robot.stop()

            self.state = IDLE

            return True

        print(
            f"Ação desconhecida: {action}"
        )

        return False


    # ==========================
    # 根据二维码方向线索移动
    # ==========================

    async def follow_direction_hint(
        self,
        client,
        robot,
        fog_map,
        direction,
        cancelled=None,
        on_update=None
    ):

        if direction not in DIRECTION_NAMES:

            return False

        success = await self.face_direction(
            client,
            robot,
            fog_map,
            direction,
            cancelled=cancelled,
            on_update=on_update
        )

        if not success:

            return False

        result = await self.advance_until_obstacle(
            client,
            robot,
            fog_map,
            cancelled=cancelled,
            on_update=on_update
        )

        return result == OBSTACLE


    # ==========================
    # 遇到障碍物后退
    # ==========================

    async def retreat_from_obstacle(
        self,
        client,
        robot,
        fog_map,
        duration=RETREAT_TIME,
        cancelled=None,
        on_update=None
    ):

        self.state = RECOVERING

        self.last_command = "BACKWARD"

        try:

            if self.is_cancelled(cancelled):

                self.last_result = CANCELLED

                return False

            if not robot.sensors_available():

                self.last_result = "SENSOR_ERROR"

                return False

            if robot.has_rear_obstacle():

                self.last_result = BLOCKED

                print(
                    "Não existe espaço para recuar."
                )

                return False

            success = await robot.retreat(
                client,
                duration=duration,
                cancelled=cancelled,
                on_update=on_update
            )

            self.last_result = (
                robot.get_motion_result()
            )

            self.invalidate_position(
                fog_map,
                source="RETREAT"
            )

            fog_map.clear_planned_path()

            if not success:

                return False

            print(
                "Recuo concluído."
            )

            self.state = RELOCALIZING

            return True

        except Exception:

            self.invalidate_position(
                fog_map,
                source="RETREAT_ERROR"
            )

            fog_map.clear_planned_path()

            self.state = ERROR

            raise

        finally:

            await robot.stop()


    # ==========================
    # 推箱子完成后后退
    # ==========================

    async def retreat_after_push(
        self,
        client,
        robot,
        fog_map,
        duration=RETREAT_TIME,
        cancelled=None,
        on_update=None
    ):

        if not fog_map.box_moved:

            print(
                "A caixa ainda não foi deslocada."
            )

            return False

        if not fog_map.has_key:

            print(
                "A chave ainda não foi obtida."
            )

            return False

        self.state = RECOVERING

        print(
            "A afastar o robô da caixa."
        )

        success = await self.retreat_from_obstacle(
            client,
            robot,
            fog_map,
            duration=duration,
            cancelled=cancelled,
            on_update=on_update
        )
        if not success:
            return False
        for attempt in range(POST_PUSH_RETREAT_ATTEMPTS + 1):
            if self.is_cancelled(cancelled):
                self.last_result = CANCELLED
                return False
            values = robot.get_proximity()
            if len(values) != 7:
                self.last_result = "SENSOR_ERROR"
                return False
            print("Afastamento após empurrar: sensores [0..6]:", values)
            if max(values[i] for i in (0, 4, 5, 6)) >= ROTATE_THRESHOLD:
                self.last_result = BLOCKED
                print("Afastamento bloqueado: obstáculo exterior/traseiro.")
                return False
            if max(values[1:4]) < POST_PUSH_FRONT_CLEARANCE:
                return True
            if attempt == POST_PUSH_RETREAT_ATTEMPTS:
                self.last_result = BLOCKED
                print("Afastamento limitado concluído sem margem para rodar; verificar a caixa.")
                return False
            print(f"Ajuste após empurrar: {attempt + 1}/{POST_PUSH_RETREAT_ATTEMPTS}, "
                  f"{POST_PUSH_RETREAT_STEP:.2f} s.")
            if not await self.retreat_from_obstacle(
                    client, robot, fog_map, duration=POST_PUSH_RETREAT_STEP,
                    cancelled=cancelled, on_update=on_update):
                return False


    # ==========================
    # 开始绕开箱子
    # ==========================

    async def begin_box_bypass(
        self,
        client,
        robot,
        fog_map,
        direction="RIGHT",
        cancelled=None,
        on_update=None
    ):

        if not fog_map.box_moved:

            return False

        if not fog_map.has_key:

            return False

        success = await self.retreat_after_push(
            client,
            robot,
            fog_map,
            cancelled=cancelled,
            on_update=on_update
        )

        if not success:

            return False

        success = await self.execute_turn(
            client,
            robot,
            fog_map,
            direction,
            cancelled=cancelled,
            on_update=on_update
        )

        if not success:

            return False

        fog_map.clear_planned_path()

        self.state = RELOCALIZING

        print(
            "A procurar uma passagem "
            "para contornar a caixa."
        )

        return True


    # ==========================
    # 使用二维码纠正位置
    # ==========================

    def correct_position(
        self,
        fog_map,
        position,
        heading,
        source="QR"
    ):

        if heading not in range(4):

            return False

        position = tuple(position)

        success = fog_map.update_position(
            *position,
            heading=heading,
            confirmed=True,
            source=source
        )

        if not success:

            return False

        self.heading = heading

        self.heading_valid = True

        self.position_valid = True

        self.position_status = CONFIRMED

        self.estimated_steps = 0

        self.relocalization_count += 1

        self.state = IDLE

        self.clear_segment()

        fog_map.estimated_path.clear()

        fog_map.clear_planned_path()

        print(
            f"Posição corrigida: {position}"
        )

        print(
            f"Orientação: {self.get_heading()}"
        )

        return True


    # ==========================
    # 根据二维码同步导航状态
    # ==========================

    def sync_from_qr(
        self,
        fog_map,
        qr_id
    ):

        if fog_map.last_qr != qr_id:

            return False

        if not fog_map.is_position_valid():

            return False

        # 箱子移动后不能使用原始箱子位置定位

        if (
            fog_map.box_moved
            and qr_id in (
                "BOX_left",
                "BOX_right"
            )
        ):

            return False

        return self.correct_position(
            fog_map,
            fog_map.robot_position,
            fog_map.heading,
            source=qr_id
        )


    # ==========================
    # 推箱子后的定位同步
    # ==========================

    def sync_after_push(self, fog_map):

        if not fog_map.box_moved:

            return False

        if not fog_map.mechanism_activated:

            return False

        self.heading = fog_map.heading

        self.heading_valid = True

        self.position_valid = False

        self.position_status = ESTIMATED

        self.estimated_steps = 0

        self.state = RELOCALIZING

        self.clear_segment()

        fog_map.invalidate_position(
            source="AFTER_PUSH"
        )

        fog_map.clear_planned_path()

        print(
            "Posição após o movimento "
            "da caixa estimada."
        )

        return True


    # ==========================
    # 处理导航障碍物
    # ==========================

    def handle_obstacle(
        self,
        fog_map,
        target=None,
        confirmed=False
    ):

        # 只有确认位置时才登记地图障碍物
        # 避免错误地封锁可通行区域

        if (
            target is not None
            and confirmed
            and self.position_status == CONFIRMED
        ):

            fog_map.add_obstacle(
                tuple(target)
            )

        fog_map.clear_planned_path()

        self.state = REPLANNING

        self.last_result = OBSTACLE

        print(
            "Obstáculo encontrado. "
            "A recalcular o caminho."
        )


    # ==========================
    # 将当前位置标记为未知
    # ==========================

    def invalidate_position(
        self,
        fog_map=None,
        source="UNKNOWN"
    ):

        self.position_valid = False

        self.position_status = UNKNOWN

        self.state = RELOCALIZING

        if fog_map is not None:

            fog_map.invalidate_position(
                source=source
            )

            fog_map.clear_planned_path()


    # ==========================
    # 将当前方向标记为未知
    # ==========================

    def invalidate_heading(
        self,
        fog_map=None
    ):

        self.heading_valid = False

        self.invalidate_position(
            fog_map,
            source="HEADING_UNKNOWN"
        )


    # ==========================
    # 获取当前方向
    # ==========================

    def get_heading(self):

        if not self.heading_valid:

            return "UNKNOWN"

        return DIRECTION_NAMES[
            self.heading
        ]


    def get_heading_value(self):

        return self.heading


    # ==========================
    # 获取定位状态
    # ==========================

    def get_position_status(self):

        return self.position_status


    # ==========================
    # 检查是否需要重新定位
    # ==========================

    def needs_relocalization(self):

        return (
            not self.position_valid
            or not self.heading_valid
            or self.estimated_steps
            >= self.max_estimated_steps
        )


    # ==========================
    # 获取连续路径执行结果
    # ==========================

    def get_last_segment(self):

        return list(
            self.last_segment
        )


    def get_last_segment_steps(self):

        return self.last_segment_steps


    def get_segment_status(self):

        return {
            "segment": list(
                self.last_segment
            ),

            "steps": (
                self.last_segment_steps
            ),

            "completed_segments": (
                self.completed_segments
            ),

            "failed_segments": (
                self.failed_segments
            ),

            "remaining_estimated_steps": (
                self.get_remaining_estimated_steps()
            ),

            "max_segment_steps": (
                self.get_max_segment_steps()
            )
        }


    # ==========================
    # 获取导航状态
    # ==========================

    def get_state(self):

        return self.state


    def get_last_result(self):

        return self.last_result


    # ==========================
    # 获取完整导航信息
    # ==========================

    def get_status(self):

        return {
            "state": self.state,

            "heading": self.get_heading(),

            "heading_value": self.heading,

            "heading_valid": self.heading_valid,

            "position_valid": self.position_valid,

            "position_status": (
                self.position_status
            ),

            "last_command": self.last_command,

            "last_result": self.last_result,

            "last_target": self.last_target,

            "executed_steps": self.executed_steps,

            "failed_steps": self.failed_steps,

            "estimated_steps": self.estimated_steps,

            "relocalizations": (
                self.relocalization_count
            ),

            "needs_relocalization": (
                self.needs_relocalization()
            ),

            "segment": (
                self.get_segment_status()
            )
        }


    # ==========================
    # 重置导航系统
    # ==========================

    def reset(self, heading=NORTH):

        self.__init__(heading)

        print(
            "Navegação reiniciada."
        )
