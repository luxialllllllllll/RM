from robot import (
    OBSTACLE,
    COMPLETED,
    CANCELLED,
    BLOCKED,
    TIMEOUT,
    RETREAT_TIME,
    MAX_FORWARD_TIME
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

DIRECTION_NAMES = (
    "NORTH",
    "EAST",
    "SOUTH",
    "WEST"
)


# ==========================
# 导航定位状态
# ==========================

CONFIRMED = "CONFIRMED"
ESTIMATED = "ESTIMATED"
UNKNOWN = "UNKNOWN"


# ==========================
# 导航执行状态
# ==========================

IDLE = "IDLE"
MOVING = "MOVING"
ROTATING = "ROTATING"
RELOCALIZING = "RELOCALIZING"
REPLANNING = "REPLANNING"
RECOVERING = "RECOVERING"
ERROR = "ERROR"


class Navigation:

    def __init__(self, heading=NORTH):

        if heading not in range(4):

            raise ValueError("Direção inicial inválida.")

        # 当前估计朝向

        self.heading = heading

        self.heading_valid = True

        # 当前位置是否具有可用的导航参考

        self.position_valid = True

        self.position_status = CONFIRMED

        # 导航状态

        self.state = IDLE

        self.last_command = None

        self.last_result = None

        self.last_target = None

        # 路径执行记录

        self.executed_steps = 0

        self.failed_steps = 0

        # 重新定位次数

        self.relocalization_count = 0

        # 连续估计运动次数

        self.estimated_steps = 0

        # 限制连续估计运动
        # 避免定时运动误差无限累积

        self.max_estimated_steps = 6


    # ==========================
    # 判断是否取消运动
    # ==========================

    def is_cancelled(self, cancelled=None):

        if cancelled is None:

            return False

        return bool(cancelled())


    # ==========================
    # 获取目标方向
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
    # 计算指定方向的旋转指令
    # ==========================

    def get_turn_commands(self, desired):

        if isinstance(desired, str):

            desired = desired.upper()

            if desired not in DIRECTION_NAMES:

                raise ValueError("Direção inválida.")

            desired = DIRECTION_NAMES.index(
                desired
            )

        if desired not in range(4):

            raise ValueError("Direção inválida.")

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
    # 更新机器人逻辑方向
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
    # 同步地图中的机器人方向
    # ==========================

    def sync_heading(self, fog_map):

        return fog_map.update_heading(
            self.heading
        )


    # ==========================
    # 执行90度旋转
    # ==========================

        # ==========================
    # 执行90度旋转并同步定位状态
    # ==========================

    async def execute_turn(
        self,
        client,
        robot,
        fog_map,
        direction,
        cancelled=None,
        on_update=None
    ):

        direction = direction.upper()

        if direction not in ("LEFT", "RIGHT"):

            raise ValueError("Rotação inválida.")

        if self.is_cancelled(cancelled):

            await robot.stop()

            self.last_result = CANCELLED

            return False

        if not self.heading_valid:

            await robot.stop()

            print("Orientação não confirmada.")

            return False

        self.state = ROTATING

        self.last_command = direction

        try:

            # 确保机器人已经完全停止

            await robot.stop_and_wait(client)

            # 检查传感器

            if not robot.sensors_available():

                await robot.stop()

                self.last_result = "SENSOR_ERROR"

                self.state = ERROR

                return False

            # 判断旋转时是否可能触发保护性后退

            retreat_required = robot.should_slow_down()

            if retreat_required:

                print(
                    "A rotação pode alterar "
                    "a posição do robô."
                )

                # 保留最后确认坐标
                # 但不再认为当前位置准确

                self.invalidate_position(
                    fog_map,
                    source="TURN_CLEARANCE"
                )

                fog_map.clear_planned_path()

            # 执行安全旋转

            success = await robot.rotate(
                client,
                direction,
                angle=90,
                cancelled=cancelled,
                on_update=on_update
            )

            self.last_result = (
                robot.get_motion_result()
            )

            if not success:

                # 旋转失败后不能假设方向准确

                self.heading_valid = False

                self.invalidate_position(
                    fog_map,
                    source="TURN_FAILED"
                )

                fog_map.clear_planned_path()

                print("Rotação interrompida.")

                return False

            # 更新机器人逻辑方向

            self.confirm_turn(direction)

            self.sync_heading(fog_map)

            # 根据定位状态决定下一步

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
    # 转向指定地图方向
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
    # 判断是否可以继续网格导航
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

        # 估计位置可以用于有限的导航
        # 但不代表已经精确定位

        self.position_valid = True

        self.estimated_steps += 1

        print(
            f"Posição estimada: {position}"
        )

        return True


    # ==========================
    # 执行一个地图路径单位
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

        # 保留旧参数以兼容其他模块
        # 不要求预先登记旋转位置

        target = tuple(target)

        self.last_target = target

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

            if not fog_map.is_navigation_walkable(
                *target
            ):

                self.state = REPLANNING

                self.last_result = BLOCKED

                print(
                    "Destino bloqueado ou desconhecido."
                )

                return False

            current = fog_map.robot_position

            commands = self.commands(
                current,
                target
            )

            self.state = MOVING

            for command in commands:

                self.last_command = command

                if self.is_cancelled(cancelled):

                    self.last_result = CANCELLED

                    return False

                # ==========================
                # 执行旋转
                # ==========================

                if command in (
                    "LEFT",
                    "RIGHT"
                ):

                    success = (
                        await self.execute_turn(
                            client,
                            robot,
                            fog_map,
                            command,
                            cancelled=cancelled,
                            on_update=on_update
                        )
                    )

                    if not success:

                        self.failed_steps += 1

                        fog_map.clear_planned_path()

                        return False

                    # 保护性后退后停止执行旧路径

                    if not self.position_valid:

                        self.state = RELOCALIZING

                        fog_map.clear_planned_path()

                        print(
                            "Caminho interrompido "
                            "para nova localização."
                        )

                        return False

                # ==========================
                # 执行前进
                # ==========================

                elif command == "FORWARD":

                    self.state = MOVING

                    if robot.has_obstacle():

                        self.last_result = OBSTACLE

                        self.state = REPLANNING

                        self.failed_steps += 1

                        print("Passagem bloqueada.")

                        return False

                    success = await robot.move_cell(
                        client,
                        cancelled=cancelled,
                        on_update=on_update
                    )

                    self.last_result = (
                        robot.get_motion_result()
                    )

                    if not success:

                        self.failed_steps += 1

                        self.invalidate_position(
                            fog_map,
                            source="FORWARD_INTERRUPTED"
                        )

                        return False

                # ==========================
                # 执行后退
                # ==========================

                elif command == "BACKWARD":

                    self.state = MOVING

                    if robot.has_rear_obstacle():

                        self.last_result = OBSTACLE

                        self.state = REPLANNING

                        self.failed_steps += 1

                        print(
                            "Passagem traseira bloqueada."
                        )

                        return False

                    success = (
                        await robot.move_cell_backward(
                            client,
                            cancelled=cancelled,
                            on_update=on_update
                        )
                    )

                    self.last_result = (
                        robot.get_motion_result()
                    )

                    if not success:

                        self.failed_steps += 1

                        self.invalidate_position(
                            fog_map,
                            source="BACKWARD_INTERRUPTED"
                        )

                        return False

            # ==========================
            # 更新运动后的逻辑位置
            # ==========================

            if not self.update_estimated_position(
                fog_map,
                target
            ):

                self.failed_steps += 1

                return False

            self.executed_steps += 1

            self.last_result = COMPLETED

            self.state = IDLE

            return True

        except Exception:

            self.failed_steps += 1

            self.invalidate_position(
                fog_map,
                source="NAVIGATION_ERROR"
            )

            self.state = ERROR

            raise

        finally:

            await robot.stop()


    # ==========================
    # 连续执行规划路径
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

        current = fog_map.robot_position

        # 路径必须从机器人当前位置开始

        if path[0] != current:

            print(
                "O caminho não começa "
                "na posição atual."
            )

            return False

        # 检查路径中每一步是否合法

        for previous, target in zip(
            path,
            path[1:]
        ):

            delta = (
                target[0] - previous[0],
                target[1] - previous[1]
            )

            if delta not in DIRECTIONS:

                print("Caminho inválido.")

                return False

        steps = path[1:]

        if max_steps is not None:

            steps = steps[:max_steps]

        fog_map.set_planned_path(path)

        try:

            for index, target in enumerate(steps, start=1):

                if self.is_cancelled(cancelled):

                    self.last_result = CANCELLED

                    return False

                success = await self.execute_step(
                    client,
                    robot,
                    fog_map,
                    target,
                    cancelled=cancelled,
                    on_update=on_update
                )

                if not success:

                    fog_map.clear_planned_path()

                    if self.position_valid:

                        self.state = REPLANNING

                    else:

                        self.state = RELOCALIZING

                    return False

                # 更新剩余路径


                fog_map.set_planned_path(
                    path[index:]
                )

            return True

        finally:

            await robot.stop()


    # ==========================
    # 沿直线前进直到遇到障碍物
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

        # 此模式不依赖精确网格坐标
        # 用于寻找墙壁、箱子和二维码

        self.state = MOVING

        self.last_command = "FORWARD"

        try:

            result = (
                await robot.move_until_obstacle(
                    client,
                    max_duration=max_duration,
                    cancelled=cancelled,
                    on_update=on_update
                )
            )

            self.last_result = result

            # 连续直线运动后无法确定准确坐标
            # 等待固定二维码重新定位

            self.invalidate_position(
                fog_map,
                source="CONTINUOUS_MOVEMENT"
            )

            if result == OBSTACLE:

                self.state = RELOCALIZING

                print(
                    "Obstáculo encontrado. "
                    "A aguardar leitura do código QR."
                )

            elif result == TIMEOUT:

                self.state = RECOVERING

                print(
                    "Limite de avanço atingido."
                )

            elif result == BLOCKED:

                self.state = RECOVERING

                print("Passagem bloqueada.")

            elif result == CANCELLED:

                self.state = IDLE

            else:

                self.state = ERROR

            return result

        finally:

            await robot.stop()


    # ==========================
    # 执行二维码提供的相对转向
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

        if not isinstance(action, str):

            return False

        action = action.upper()

        if action in (
            "LEFT",
            "TURN_LEFT"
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

        print(f"Ação desconhecida: {action}")

        return False


    # ==========================
    # 执行地图方向线索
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
    # 后退脱离墙壁或箱子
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

            # 后退距离没有经过精确测量
            # 不直接修改地图坐标

            self.invalidate_position(
                fog_map,
                source="RETREAT"
            )

            if not success:

                return False

            print("Recuo concluído.")

            self.state = RELOCALIZING

            return True

        finally:

            await robot.stop()


    # ==========================
    # 推完箱子后脱离箱子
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

            print("A chave ainda não foi obtida.")

            return False

        self.state = RECOVERING

        print(
            "A afastar o robô da caixa."
        )

        return await self.retreat_from_obstacle(
            client,
            robot,
            fog_map,
            duration=duration,
            cancelled=cancelled,
            on_update=on_update
        )


    # ==========================
    # 推完箱子后寻找绕行通道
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

        # 这里只负责脱离箱子并转向
        # 完整绕行路线由上层任务决定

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
    # 通过已确认的位置重新定位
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
    # 处理二维码后的导航状态同步
    # ==========================

    def sync_from_qr(
        self,
        fog_map,
        qr_id
    ):

        # 上层程序需要先成功调用
        # fog_map.process_qr(qr_id)

        if fog_map.last_qr != qr_id:

            return False

        if not fog_map.is_position_valid():

            return False

        # 箱子移动后不能使用箱子原始坐标定位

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
    # 同步推动箱子后的估计位置
    # ==========================

    def sync_after_push(self, fog_map):

        if not fog_map.box_moved:

            return False

        if not fog_map.mechanism_activated:

            return False

        self.heading = fog_map.heading

        # 推动过程中假设保持原方向
        # 但实际方向仍可能存在误差

        self.heading_valid = True

        self.position_valid = False

        self.position_status = ESTIMATED

        self.estimated_steps = 0

        self.state = RELOCALIZING

        fog_map.invalidate_position(
            source="AFTER_PUSH"
        )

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

        # 只有确认障碍物实际占据目标格子
        # 才将其写入动态障碍物地图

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
    # 标记位置完全不确定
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


    # ==========================
    # 标记朝向不确定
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
    # 获取机器人方向名称
    # ==========================

    def get_heading(self):

        if not self.heading_valid:

            return "UNKNOWN"

        return DIRECTION_NAMES[
            self.heading
        ]


    # ==========================
    # 获取机器人方向编号
    # ==========================

    def get_heading_value(self):

        return self.heading


    # ==========================
    # 获取定位状态
    # ==========================

    def get_position_status(self):

        return self.position_status


    # ==========================
    # 判断是否需要重新定位
    # ==========================

    def needs_relocalization(self):

        return (
            not self.position_valid
            or not self.heading_valid
            or self.estimated_steps
            >= self.max_estimated_steps
        )


    # ==========================
    # 获取导航状态
    # ==========================

    def get_state(self):

        return self.state


    # ==========================
    # 获取最近运动结果
    # ==========================

    def get_last_result(self):

        return self.last_result


    # ==========================
    # 获取导航统计信息
    # ==========================

    def get_status(self):

        return {
            "state": self.state,

            "heading": self.get_heading(),

            "heading_value": self.heading,

            "heading_valid": self.heading_valid,

            "position_valid": self.position_valid,

            "position_status": self.position_status,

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
            )
        }


    # ==========================
    # 重置导航状态
    # ==========================

    def reset(self, heading=NORTH):

        self.__init__(heading)

        print("Navegação reiniciada.")