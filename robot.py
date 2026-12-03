from time import monotonic
from math import isfinite


# ==========================
# 运动参数
# ==========================

SPEED = 220
TURN_SPEED = 70
SLOW_SPEED = 50
PUSH_SPEED = 60

TURN_RETREAT_SPEED = 100
TURN_RETREAT_TIME = 0.9
MAX_TURN_RETREATS = 3


# ==========================
# 传感器配置
# ==========================

FRONT_SENSOR_IDS = (1, 2, 3)
CENTER_SENSOR_ID = 2
OUTER_SENSOR_IDS = (0, 4)
SIDE_SENSOR_IDS = (0, 1, 3, 4)
SIDE_SLOW_THRESHOLD = 3500
SIDE_OBSTACLE_THRESHOLD = 4500
REAR_SENSOR_IDS = (5, 6)

SENSOR_COUNT = 7


# ==========================
# 红外传感器阈值
# ==========================

# 保留实际测试的扫码停车距离
OBSTACLE_THRESHOLD = 3000

# 正常前进减速阈值
SLOW_THRESHOLD = 1200

# 独立的转向保护阈值
TURN_CLEARANCE_THRESHOLD = 3500

# 独立的箱子接触阈值
BOX_CONTACT_THRESHOLD = 3500

REAR_THRESHOLD = 4500
ROTATE_THRESHOLD = 4500
PUSH_OBSTACLE_THRESHOLD = 4500


# ==========================
# 运动时间参数
# ==========================

CELL_MOVE_TIME = 1.5

TURN_90_TIME = 3.25

PUSH_TIME = 40.0
RETREAT_TIME = 0.5

MAX_FORWARD_TIME = 15.0
MAX_MOVE_TIME = 3.5

STOP_TIME = 0.3
CONTROL_INTERVAL = 0.05

AUTO_MOVEMENT = True


# ==========================
# 平滑运动参数
# ==========================

# 每次加速的最大速度变化
ACCELERATION_STEP = 40

# 每次减速的最大速度变化
DECELERATION_STEP = 60

# 减少传感器波动引起的速度变化
SPEED_CHANGE_THRESHOLD = 10

# 运动期间界面更新间隔
MOTION_UPDATE_INTERVAL = 0.15

# 连续逻辑路径最大运动时间
MAX_SEGMENT_TIME = 3.5


# ==========================
# 运动结果
# ==========================

COMPLETED = "COMPLETED"
OBSTACLE = "OBSTACLE"
CANCELLED = "CANCELLED"
TIMEOUT = "TIMEOUT"
BLOCKED = "BLOCKED"

SENSOR_ERROR = "SENSOR_ERROR"
DISABLED = "DISABLED"
ERROR = "ERROR"

MECHANISM_ACTIVATED = "MECHANISM_ACTIVATED"


# ==========================
# 机器人底层控制
# ==========================

class Robot:

    def __init__(self, node):

        self.node = node

        self.last_command = None
        self.last_motion_result = None
        self.last_motion_duration = 0.0
        self.last_stop_reason = None

        self.sensors_ready = False

        self.is_pushing = False
        self.push_completed = False
        self.push_elapsed = 0.0

        self.emergency_stopped = False

        self.current_speed = 0

        self.last_update_time = 0.0

        # 记录旋转时是否发生保护后退
        self.rotation_retreated = False

        # 连续路径运动记录
        self.segment_cells = 0
        self.segment_completed = False

        # 前方停车后锁定扫码资格，实际再次移动时自动清除
        self.wall_stop_latched = False


    # ==========================
    # 初始化传感器
    # ==========================

    async def init_sensors(self):

        await self.stop(force=True)

        await self.node.wait_for_variables({
            "prox.horizontal"
        })

        prox = self.get_proximity()

        if len(prox) != SENSOR_COUNT:

            raise RuntimeError(
                "Sensores de proximidade indisponíveis."
            )

        self.sensors_ready = True

        print("Sensores inicializados.")
        print(f"Valores dos sensores: {prox}")

        print(
            f"Sensores frontais: "
            f"{self.get_front_proximity()}"
        )

        print(
            f"Sensores traseiros: "
            f"{self.get_rear_proximity()}"
        )


    # ==========================
    # 电机控制
    # ==========================

    async def move(self, left, right):

        left = max(-500, min(500, int(left)))
        right = max(-500, min(500, int(right)))

        if self.emergency_stopped or not AUTO_MOVEMENT:

            await self.stop(force=True)

            return False

        command = (left, right)

        # 只在电机指令发生变化时发送
        if command != self.last_command:

            await self.node.set_variables({
                "motor.left.target": [left],
                "motor.right.target": [right]
            })

            self.last_command = command

        if command != (0, 0):
            self.wall_stop_latched = False

        return True


    # ==========================
    # 停止机器人
    # ==========================

    async def stop(self, force=False):

        # 避免重复发送相同的停车指令
        if force or self.last_command != (0, 0):

            await self.node.set_variables({
                "motor.left.target": [0],
                "motor.right.target": [0]
            })

            self.last_command = (0, 0)

        self.current_speed = 0


    async def stop_and_wait(self, client):

        await self.stop()

        await client.sleep(STOP_TIME)


    # ==========================
    # 基础运动
    # ==========================

    async def forward(self, speed=SPEED):

        success = await self.move(speed, speed)

        if success:

            self.current_speed = int(speed)

        return success


    async def slow_forward(self):

        return await self.forward(SLOW_SPEED)


    async def backward(self, speed=SLOW_SPEED):

        return await self.move(-speed, -speed)


    async def turn_left(self, speed=TURN_SPEED):

        return await self.move(-speed, speed)


    async def turn_right(self, speed=TURN_SPEED):

        return await self.move(speed, -speed)


    # ==========================
    # 获取传感器原始数据
    # ==========================

    def get_proximity(self):

        try:

            prox = list(
                self.node.v.prox.horizontal
            )

            if len(prox) != SENSOR_COUNT:

                return []

            values = [int(value) for value in prox]

            if any(value < 0 for value in values):

                return []

            return values

        except Exception:

            return []


    # ==========================
    # 判断传感器是否正常
    # ==========================

    def sensors_available(self):

        return (
            len(self.get_proximity())
            == SENSOR_COUNT
        )


    # ==========================
    # 获取指定传感器
    # ==========================

    def get_sensor_values(self, indices):

        prox = self.get_proximity()

        if len(prox) != SENSOR_COUNT:

            return []

        return [
            prox[index]
            for index in indices
        ]


    # ==========================
    # 获取前方三个传感器
    # ==========================

    def get_front_proximity(self):

        return self.get_sensor_values(
            FRONT_SENSOR_IDS
        )


    def get_center_proximity(self):
        return self.get_sensor_values((CENTER_SENSOR_ID,))


    def get_outer_proximity(self):
        return self.get_sensor_values(OUTER_SENSOR_IDS)

    def get_side_value(self):
        values = self.get_sensor_values(SIDE_SENSOR_IDS)
        return max(values) if values else None

    def has_side_obstacle(self):
        # 斜向传感器只负责保护，不代表正前方扫码墙壁
        value = self.get_side_value()
        return value is None or value >= SIDE_OBSTACLE_THRESHOLD


    # ==========================
    # 获取后方两个传感器
    # ==========================

    def get_rear_proximity(self):

        return self.get_sensor_values(
            REAR_SENSOR_IDS
        )


    # ==========================
    # 获取最大传感器读数
    # ==========================

    def get_front_value(self):
        # 正前方距离只取中央传感器
        values = self.get_center_proximity()
        return values[0] if values else None


    def get_rear_value(self):

        prox = self.get_rear_proximity()

        if not prox:

            return None

        return max(prox)


    # ==========================
    # 判断前方障碍物
    # ==========================

    def has_obstacle(self):
        # 移动安全判断包含侧面保护；扫码仍使用 is_close_to_wall
        values = self.get_proximity()
        if len(values) != SENSOR_COUNT:
            return True
        return (values[CENTER_SENSOR_ID] >= OBSTACLE_THRESHOLD
                or max(values[i] for i in SIDE_SENSOR_IDS) >= SIDE_OBSTACLE_THRESHOLD)


    # ==========================
    # 判断是否到达扫码停车位置
    # ==========================

    def is_close_to_wall(self):

        value = self.get_front_value()

        if value is None:

            return False

        return value >= OBSTACLE_THRESHOLD


    # ==========================
    # 判断是否需要减速
    # ==========================

    def can_scan_at_wall(self):
        # 只有停车时才可以使用已锁定的墙壁检测结果。
        return (self.last_command == (0, 0)
                and (self.wall_stop_latched or self.is_close_to_wall()))

    def latch_wall_stop(self):
        if self.last_command == (0, 0):
            self.wall_stop_latched = True

    def clear_wall_stop(self):
        self.wall_stop_latched = False

    def should_slow_down(self):
        front = self.get_front_value()
        side = self.get_side_value()
        if front is None or side is None:
            return True
        return front >= SLOW_THRESHOLD or side >= SIDE_SLOW_THRESHOLD


    # ==========================
    # 判断旋转前是否需要后退
    # ==========================

    def needs_turn_retreat(self):
        # 避免两侧平行墙壁一直触发旋转前后退
        value = self.get_front_value()
        return value is None or value >= TURN_CLEARANCE_THRESHOLD


    # ==========================
    # 判断后方障碍物
    # ==========================

    def has_rear_obstacle(self):

        value = self.get_rear_value()

        if value is None:

            return True

        return value >= REAR_THRESHOLD


    # ==========================
    # 判断旋转时的障碍物
    # ==========================

    def has_rotation_obstacle(self, direction=None):
        # 旋转过程中所有传感器均参与紧急碰撞保护
        values = self.get_proximity()
        return len(values) != SENSOR_COUNT or max(values) >= ROTATE_THRESHOLD


    # ==========================
    # 判断推箱子时的异常情况
    # ==========================

    def has_push_obstacle(self):

        value = self.get_rear_value()

        if value is None:

            return True

        return value >= PUSH_OBSTACLE_THRESHOLD


    # ==========================
    # 判断箱子是否仍位于前方
    # ==========================

    def has_box_contact(self):
        # 箱子接触仍使用原来的中央三个传感器
        values = self.get_front_proximity()
        return bool(values) and max(values) >= BOX_CONTACT_THRESHOLD


    # ==========================
    # 根据障碍物距离计算目标速度
    # ==========================

    def calculate_forward_speed(self):
        values = self.get_proximity()
        if len(values) != SENSOR_COUNT:
            return 0
        front = values[CENTER_SENSOR_ID]
        side = max(values[i] for i in SIDE_SENSOR_IDS)
        if front >= OBSTACLE_THRESHOLD or side >= SIDE_OBSTACLE_THRESHOLD:
            return 0
        if front <= SLOW_THRESHOLD:
            speed = SPEED
        else:
            ratio = (OBSTACLE_THRESHOLD - front) / (OBSTACLE_THRESHOLD - SLOW_THRESHOLD)
            speed = SLOW_SPEED + (SPEED - SLOW_SPEED) * max(0.0, min(1.0, ratio))
        if side >= SIDE_SLOW_THRESHOLD:
            speed = min(speed, SLOW_SPEED)
        return int(speed)


    # ==========================
    # 平滑调整前进速度
    # ==========================

    def calculate_smooth_speed(self, target_speed):

        target_speed = int(target_speed)

        if target_speed <= 0:

            return 0

        current = self.current_speed

        difference = target_speed - current

        # 减少小范围速度波动
        if (
            current > 0
            and abs(difference) < SPEED_CHANGE_THRESHOLD
        ):

            return current

        # 平滑加速
        if difference > 0:

            return min(
                target_speed,
                current + ACCELERATION_STEP
            )

        # 平滑减速
        return max(
            target_speed,
            current - DECELERATION_STEP
        )


    # ==========================
    # 平滑前进
    # ==========================

    async def smooth_forward(self, target_speed=None):

        if target_speed is None:

            target_speed = self.calculate_forward_speed()

        if target_speed <= 0:

            await self.stop()

            return False

        speed = self.calculate_smooth_speed(
            target_speed
        )

        return await self.forward(speed)


    # ==========================
    # 限制运动期间界面刷新频率
    # ==========================

    def notify_update(self, on_update=None, force=False):

        if on_update is None:

            return

        now = monotonic()

        if (
            force
            or now - self.last_update_time
            >= MOTION_UPDATE_INTERVAL
        ):

            self.last_update_time = now

            on_update()


    # ==========================
    # 获取传感器状态
    # ==========================

    def get_sensor_status(self):
        prox = self.get_proximity()
        if len(prox) != SENSOR_COUNT:
            return {"available": False, "values": []}
        front = [prox[i] for i in FRONT_SENSOR_IDS]
        rear = [prox[i] for i in REAR_SENSOR_IDS]
        center = prox[CENTER_SENSOR_ID]
        side = max(prox[i] for i in SIDE_SENSOR_IDS)
        return {
            "available": True, "values": prox,
            "front_values": front, "rear_values": rear,
            "front": center, "center": center, "rear": max(rear),
            "outer_left": prox[0], "outer_right": prox[4],
            "side_sensors_available": True, "side": side,
            "side_obstacle": side >= SIDE_OBSTACLE_THRESHOLD,
            "front_obstacle": center >= OBSTACLE_THRESHOLD,
            "rear_obstacle": max(rear) >= REAR_THRESHOLD,
            "close_to_wall": center >= OBSTACLE_THRESHOLD,
            "slow_down": center >= SLOW_THRESHOLD or side >= SIDE_SLOW_THRESHOLD,
            "turn_retreat": center >= TURN_CLEARANCE_THRESHOLD,
            "box_contact": max(front) >= BOX_CONTACT_THRESHOLD
        }


    # ==========================
    # 保存运动结果
    # ==========================

    def set_motion_result(self, result, start=None):

        self.last_motion_result = result
        self.last_stop_reason = result

        if start is not None:

            self.last_motion_duration = (
                monotonic() - start
            )


    def get_motion_result(self):

        return self.last_motion_result


    # ==========================
    # 检查取消操作
    # ==========================

    def is_cancelled(self, cancelled=None):

        if self.emergency_stopped:

            return True

        if cancelled is not None:

            return bool(cancelled())

        return False


    # ==========================
    # 紧急停止
    # ==========================

    async def emergency_stop(self):

        self.emergency_stopped = True

        self.set_motion_result(CANCELLED)

        await self.stop(force=True)

        print("Paragem de emergência ativada.")


    def reset_emergency_stop(self):

        self.emergency_stopped = False

        print("Paragem de emergência desativada.")


    # ==========================
    # 定时运动控制
    # ==========================

    async def timed_move(
        self,
        client,
        left,
        right,
        duration,
        mode="FRONT",
        cancelled=None,
        direction=None,
        on_update=None,
        mechanism_check=None,
        on_progress=None
    ):

        start = monotonic()

        self.last_motion_result = None
        self.last_motion_duration = 0.0

        # 只从电机指令成功发出后计时，停车等待不计入路线。
        motion_started = None

        def report_progress(completed=False):
            if on_progress is None or motion_started is None:
                return True
            elapsed = duration if completed else min(
                duration, max(0.0, monotonic() - motion_started))
            return on_progress(elapsed / CELL_MOVE_TIME) is not False

        try:

            if not AUTO_MOVEMENT:

                self.set_motion_result(
                    DISABLED,
                    start
                )

                return False

            if mode not in (
                "FRONT",
                "REAR",
                "ROTATE",
                "PUSH"
            ):

                raise ValueError("Modo inválido.")

            max_duration = (
                PUSH_TIME
                if mode == "PUSH"
                else MAX_MOVE_TIME
            )

            if (
                not isfinite(duration)
                or not 0 < duration <= max_duration
            ):

                raise ValueError("Duração inválida.")

            while monotonic() - start < duration:

                # 在安全检查前记录上一控制周期已经执行的运动。
                if not report_progress():
                    await self.stop()
                    self.set_motion_result(BLOCKED, start)
                    return False

                # 检查取消操作
                if self.is_cancelled(cancelled):

                    self.set_motion_result(
                        CANCELLED,
                        start
                    )

                    print("Movimento cancelado.")

                    return False

                # 检查传感器
                if not self.sensors_available():

                    self.set_motion_result(
                        SENSOR_ERROR,
                        start
                    )

                    print(
                        "Erro nos sensores "
                        "de proximidade."
                    )

                    return False

                # 普通前进
                if mode == "FRONT":

                    if self.is_close_to_wall():

                        await self.stop()
                        self.latch_wall_stop()

                        self.set_motion_result(
                            OBSTACLE,
                            start
                        )

                        print("Obstáculo frontal.")

                        return False

                # 后退
                    if self.has_side_obstacle():
                        await self.stop()
                        self.set_motion_result(BLOCKED, start)
                        print("Obstáculo lateral detetado.", self.get_proximity())
                        return False

                elif mode == "REAR":

                    if self.has_rear_obstacle():

                        await self.stop()

                        self.set_motion_result(
                            OBSTACLE,
                            start
                        )

                        print("Obstáculo traseiro.")

                        return False

                # 原地旋转
                elif mode == "ROTATE":

                    if self.has_rotation_obstacle(
                        direction
                    ):

                        await self.stop()

                        self.set_motion_result(
                            BLOCKED,
                            start
                        )

                        print("Rotação bloqueada.")

                        return False

                # 推箱子
                elif mode == "PUSH":

                    self.push_elapsed = (
                        monotonic() - start
                    )

                    if mechanism_check is not None:

                        if mechanism_check():

                            await self.stop()

                            self.set_motion_result(
                                MECHANISM_ACTIVATED,
                                start
                            )

                            print("Mecanismo detetado.")

                            return True

                    if self.has_push_obstacle():

                        await self.stop()

                        self.set_motion_result(
                            BLOCKED,
                            start
                        )

                        print(
                            "Movimento da caixa bloqueado."
                        )

                        return False

                    if not self.has_box_contact():

                        await self.stop()

                        self.set_motion_result(
                            BLOCKED,
                            start
                        )

                        print(
                            "Contacto com a caixa perdido."
                        )

                        return False

                # 定时运动保持原始速度
                # 不改变已测试的旋转及推箱子参数
                success = await self.move(
                    left,
                    right
                )

                if not success:

                    self.set_motion_result(
                        CANCELLED,
                        start
                    )

                    return False

                if motion_started is None:
                    motion_started = monotonic()
                    # 定时网格移动从电机命令成功后开始计算。
                    if on_progress is not None:
                        start = motion_started

                self.notify_update(on_update)

                remaining = (
                    duration
                    - (monotonic() - start)
                )

                if remaining > 0:

                    await client.sleep(
                        min(
                            CONTROL_INTERVAL,
                            remaining
                        )
                    )

            await self.stop()

            # 仅正常完成定时运动时结算最后一个格子，避免取消后跳到目标。
            if not report_progress(completed=True):
                self.set_motion_result(BLOCKED, start)
                return False

            self.set_motion_result(
                COMPLETED,
                start
            )

            return True

        except Exception:

            self.set_motion_result(
                ERROR,
                start
            )

            raise

        finally:

            # 每次运动只在这里统一停车等待
            await self.stop_and_wait(client)

            self.notify_update(
                on_update,
                force=True
            )


    # ==========================
    # 前进一个逻辑地图单位
    # ==========================

    async def move_cell(
        self,
        client,
        cancelled=None,
        on_update=None
    ):

        return await self.timed_move(
            client,
            SPEED,
            SPEED,
            CELL_MOVE_TIME,
            mode="FRONT",
            cancelled=cancelled,
            on_update=on_update
        )


    # ==========================
    # 后退一个逻辑地图单位
    # ==========================

    async def move_cell_backward(
        self,
        client,
        cancelled=None,
        on_update=None
    ):

        return await self.timed_move(
            client,
            -SPEED,
            -SPEED,
            CELL_MOVE_TIME,
            mode="REAR",
            cancelled=cancelled,
            on_update=on_update
        )


    # ==========================
    # 连续执行多个同方向逻辑单位
    # ==========================

    async def move_cells(
        self,
        client,
        cells,
        backward=False,
        cancelled=None,
        on_update=None,
        on_progress=None
    ):

        self.segment_cells = 0
        self.segment_completed = False

        if (
            not isinstance(cells, int)
            or isinstance(cells, bool)
            or cells <= 0
        ):

            raise ValueError(
                "Número de células inválido."
            )

        duration = cells * CELL_MOVE_TIME

        if duration > min(
            MAX_SEGMENT_TIME,
            MAX_MOVE_TIME
        ):

            raise ValueError(
                "Segmento demasiado longo."
            )

        speed = -SPEED if backward else SPEED

        mode = "REAR" if backward else "FRONT"

        print(
            f"Movimento contínuo: "
            f"{cells} células."
        )

        print(
            f"Tempo de movimento: "
            f"{duration:.2f} segundos."
        )

        success = await self.timed_move(
            client,
            speed,
            speed,
            duration,
            mode=mode,
            cancelled=cancelled,
            on_update=on_update,
            on_progress=on_progress
        )

        if success:

            # 这里只记录逻辑运动完成
            # 不代表实体位置已经确认
            self.segment_cells = cells

            self.segment_completed = True

        return success


    # ==========================
    # 持续前进直到遇到墙壁
    # ==========================

    async def move_until_obstacle(
        self,
        client,
        max_duration=MAX_FORWARD_TIME,
        cancelled=None,
        on_update=None,
        adaptive_speed=True,
        on_progress=None
    ):

        start = monotonic()

        self.last_motion_result = None
        self.last_motion_duration = 0.0

        # 仍然是定时估算，不读取编码器或实际电机速度反馈。
        # 连续减速时使用已发送的电机目标值修正显示进度。
        # 这样低速靠墙时不会按全速每 1.5 秒虚增一格。
        estimated_cells = 0.0
        progress_clock = None
        progress_speed = 0

        def report_progress():
            nonlocal estimated_cells, progress_clock
            if on_progress is None or progress_clock is None:
                return
            now = monotonic()
            elapsed = max(0.0, now - progress_clock)
            progress_clock = now
            estimated_cells += elapsed * abs(progress_speed) / (SPEED * CELL_MOVE_TIME)
            on_progress(estimated_cells)

        try:

            if not AUTO_MOVEMENT:

                self.set_motion_result(
                    DISABLED,
                    start
                )

                return DISABLED

            if (
                not isfinite(max_duration)
                or not 0 < max_duration <= MAX_FORWARD_TIME
            ):

                raise ValueError("Duração inválida.")

            print(
                "A avançar continuamente."
            )

            while monotonic() - start < max_duration:

                report_progress()

                if self.is_cancelled(cancelled):

                    self.set_motion_result(
                        CANCELLED,
                        start
                    )

                    return CANCELLED

                if not self.sensors_available():

                    self.set_motion_result(
                        SENSOR_ERROR,
                        start
                    )

                    return SENSOR_ERROR

                # 中央传感器达到停车阈值后锁定扫码状态
                if self.is_close_to_wall():

                    await self.stop()
                    self.latch_wall_stop()

                    self.set_motion_result(
                        OBSTACLE,
                        start
                    )

                    print(
                        "Parede ou objeto próximo."
                    )

                    print(
                        "Sensores frontais:",
                        self.get_front_proximity()
                    )

                    print(
                        "Robô parado. "
                        "Pronto para procurar código QR."
                    )

                    return OBSTACLE

                # 根据距离计算目标速度
                # 侧面保护停车，不进入扫码状态
                if self.has_side_obstacle():
                    await self.stop()
                    self.set_motion_result(BLOCKED, start)
                    print("Obstáculo lateral detetado.", self.get_proximity())
                    return BLOCKED

                if adaptive_speed:

                    target_speed = (
                        self.calculate_forward_speed()
                    )

                else:

                    target_speed = SPEED

                # 再次检查停车条件
                if target_speed <= 0:

                    await self.stop()

                    result = (OBSTACLE if self.is_close_to_wall() else
                              BLOCKED if self.has_side_obstacle() else SENSOR_ERROR)

                    if result == OBSTACLE:
                        self.latch_wall_stop()

                    self.set_motion_result(
                        result,
                        start
                    )

                    return result

                # 平滑调整速度，不进行中途停车
                success = await self.smooth_forward(
                    target_speed
                )

                if not success:

                    self.set_motion_result(
                        CANCELLED,
                        start
                    )

                    return CANCELLED

                # 更新目标速度前，先结算上一速度的执行时间。
                report_progress()
                if on_progress is not None:
                    progress_speed = self.current_speed
                    progress_clock = monotonic()

                self.notify_update(on_update)

                await client.sleep(
                    CONTROL_INTERVAL
                )

            report_progress()

            self.set_motion_result(
                TIMEOUT,
                start
            )

            print(
                "Tempo máximo de avanço atingido."
            )

            return TIMEOUT

        except Exception:

            self.set_motion_result(
                ERROR,
                start
            )

            raise

        finally:

            await self.stop_and_wait(client)

            self.notify_update(
                on_update,
                force=True
            )


    # ==========================
    # 普通后退
    # ==========================

    async def retreat(
        self,
        client,
        duration=RETREAT_TIME,
        cancelled=None,
        on_update=None
    ):

        print("A recuar.")

        return await self.timed_move(
            client,
            -SLOW_SPEED,
            -SLOW_SPEED,
            duration,
            mode="REAR",
            cancelled=cancelled,
            on_update=on_update
        )


    # ==========================
    # 旋转前保护后退
    # ==========================

    async def retreat_for_turn(
        self,
        client,
        cancelled=None,
        on_update=None
    ):

        try:

            for attempt in range(
                MAX_TURN_RETREATS
            ):

                if self.is_cancelled(cancelled):

                    self.set_motion_result(
                        CANCELLED
                    )

                    return False

                if not self.sensors_available():

                    self.set_motion_result(
                        SENSOR_ERROR
                    )

                    return False

                # 使用独立的转向保护阈值
                if not self.needs_turn_retreat():

                    return True

                if self.has_rear_obstacle():

                    self.set_motion_result(
                        BLOCKED
                    )

                    print(
                        "Obstáculo traseiro."
                    )

                    return False

                print(
                    f"A recuar para rodar: "
                    f"{attempt + 1}/"
                    f"{MAX_TURN_RETREATS}"
                )

                # 保守记录位置可能发生变化
                self.rotation_retreated = True

                success = await self.timed_move(
                    client,
                    -TURN_RETREAT_SPEED,
                    -TURN_RETREAT_SPEED,
                    TURN_RETREAT_TIME,
                    mode="REAR",
                    cancelled=cancelled,
                    on_update=on_update
                )

                if not success:

                    return False

                # timed_move已经完成停车等待
                # 不再重复等待

                if not self.sensors_available():

                    self.set_motion_result(
                        SENSOR_ERROR
                    )

                    return False

                print(
                    "Sensores frontais após recuar:",
                    self.get_front_proximity()
                )

                print(
                    "Sensores traseiros após recuar:",
                    self.get_rear_proximity()
                )

                if not self.needs_turn_retreat():

                    print(
                        "Espaço suficiente para rodar."
                    )

                    return True

            if self.needs_turn_retreat():

                self.set_motion_result(
                    BLOCKED
                )

                print(
                    "Espaço insuficiente para rodar."
                )

                return False

            return True

        finally:

            await self.stop()


    # ==========================
    # 原地旋转与安全保护
    # ==========================

    async def rotate(
        self,
        client,
        direction,
        angle=90,
        cancelled=None,
        clearance_confirmed=False,
        on_update=None
    ):

        self.rotation_retreated = False

        if direction not in ("LEFT", "RIGHT"):

            raise ValueError("Direção inválida.")

        if (
            not isfinite(angle)
            or not 0 < angle <= 90
        ):

            raise ValueError("Ângulo inválido.")

        try:

            # 如果正在运动，先停车并等待稳定
            if self.last_command != (0, 0):

                await self.stop_and_wait(client)

            else:

                await self.stop()

            if self.is_cancelled(cancelled):

                self.set_motion_result(CANCELLED)

                return False

            if not self.sensors_available():

                self.set_motion_result(SENSOR_ERROR)

                return False

            # 大角度旋转前检查保护距离
            if angle >= 45:

                if self.needs_turn_retreat():

                    print(
                        "Obstáculo próximo. "
                        "A preparar a rotação."
                    )

                    success = await self.retreat_for_turn(
                        client,
                        cancelled=cancelled,
                        on_update=on_update
                    )

                    if not success:

                        return False

            # 转向前最终安全检查
            if self.is_cancelled(cancelled):

                self.set_motion_result(CANCELLED)

                return False

            if not self.sensors_available():

                self.set_motion_result(SENSOR_ERROR)

                return False

            if self.has_rotation_obstacle(direction):

                self.set_motion_result(BLOCKED)

                print("Rotação bloqueada.")

                return False

            if (
                angle >= 45
                and self.needs_turn_retreat()
            ):

                self.set_motion_result(BLOCKED)

                print(
                    "Distância frontal insuficiente."
                )

                return False

            # 保留实际测试的旋转时间
            duration = TURN_90_TIME * angle / 90

            if direction == "LEFT":

                left = -TURN_SPEED
                right = TURN_SPEED

                print(
                    f"A rodar {angle} graus "
                    "à esquerda."
                )

            else:

                left = TURN_SPEED
                right = -TURN_SPEED

                print(
                    f"A rodar {angle} graus "
                    "à direita."
                )

            print(
                f"Tempo de rotação: "
                f"{duration:.2f} segundos."
            )

            success = await self.timed_move(
                client,
                left,
                right,
                duration,
                mode="ROTATE",
                direction=direction,
                cancelled=cancelled,
                on_update=on_update
            )

            if not success:

                print("Rotação interrompida.")

                return False

            print("Rotação concluída.")

            print(
                "Sensores frontais após rotação:",
                self.get_front_proximity()
            )

            return True

        finally:

            # timed_move已经完成停车等待
            # 这里仅保证停车，不重复等待
            await self.stop()


    # ==========================
    # 左转90度
    # ==========================

    async def rotate_left_90(
        self,
        client,
        cancelled=None,
        on_update=None
    ):

        return await self.rotate(
            client,
            "LEFT",
            angle=90,
            cancelled=cancelled,
            on_update=on_update
        )


    # ==========================
    # 右转90度
    # ==========================

    async def rotate_right_90(
        self,
        client,
        cancelled=None,
        on_update=None
    ):

        return await self.rotate(
            client,
            "RIGHT",
            angle=90,
            cancelled=cancelled,
            on_update=on_update
        )


    # ==========================
    # 原地旋转180度
    # ==========================

    async def rotate_180(
        self,
        client,
        direction="RIGHT",
        cancelled=None,
        on_update=None
    ):

        retreated = False

        for _ in range(2):

            success = await self.rotate(
                client,
                direction,
                angle=90,
                cancelled=cancelled,
                on_update=on_update
            )

            retreated = (
                retreated
                or self.rotation_retreated
            )

            if not success:

                self.rotation_retreated = retreated

                return False

        self.rotation_retreated = retreated

        return True


    # ==========================
    # 获取旋转保护后退状态
    # ==========================

    def did_retreat_during_rotation(self):

        return self.rotation_retreated


    # ==========================
    # 慢速接近箱子
    # ==========================

    async def approach_box(
        self,
        client,
        duration=0.15,
        cancelled=None,
        on_update=None
    ):

        if self.is_close_to_wall():

            await self.stop()

            return True

        success = await self.timed_move(
            client,
            SLOW_SPEED,
            SLOW_SPEED,
            duration,
            mode="FRONT",
            cancelled=cancelled,
            on_update=on_update
        )

        if self.is_close_to_wall():

            return True

        return success


    # ==========================
    # 推动箱子
    # ==========================

    async def push_box(
        self,
        client,
        aligned=False,
        clearance_confirmed=False,
        cancelled=None,
        on_update=None,
        mechanism_check=None
    ):

        self.push_completed = False
        self.push_elapsed = 0.0

        if not aligned:

            await self.stop()

            self.set_motion_result(BLOCKED)

            print(
                "A caixa ainda não está alinhada."
            )

            return False

        if not self.sensors_available():

            await self.stop()

            self.set_motion_result(SENSOR_ERROR)

            return False

        if not self.has_box_contact():

            await self.stop()

            self.set_motion_result(BLOCKED)

            print(
                "A caixa não está suficientemente próxima."
            )

            return False

        self.is_pushing = True

        start = monotonic()

        print("A empurrar a caixa.")

        print(
            f"Tempo máximo: "
            f"{PUSH_TIME} segundos."
        )

        try:

            success = await self.timed_move(
                client,
                PUSH_SPEED,
                PUSH_SPEED,
                PUSH_TIME,
                mode="PUSH",
                cancelled=cancelled,
                on_update=on_update,
                mechanism_check=mechanism_check
            )

            self.push_elapsed = min(
                PUSH_TIME,
                self.last_motion_duration
            )

            self.push_completed = success

            if success:

                if (
                    self.last_motion_result
                    == MECHANISM_ACTIVATED
                ):

                    print(
                        "Ativação do mecanismo detetada."
                    )

                else:

                    print(
                        "Tempo de movimento "
                        "da caixa concluído."
                    )

            else:

                print(
                    "Movimento da caixa interrompido."
                )

            return success

        finally:

            self.is_pushing = False

            if self.push_elapsed == 0:

                self.push_elapsed = min(
                    PUSH_TIME,
                    monotonic() - start
                )

            await self.stop()


    # ==========================
    # 获取推箱子进度
    # ==========================

    def get_push_progress(self):

        if PUSH_TIME <= 0:

            return 0.0

        return min(
            100.0,
            self.push_elapsed / PUSH_TIME * 100
        )


    # ==========================
    # 获取推箱子状态
    # ==========================

    def get_push_status(self):

        return {
            "is_pushing": self.is_pushing,
            "completed": self.push_completed,
            "elapsed": self.push_elapsed,
            "duration": PUSH_TIME,
            "progress": self.get_push_progress(),
            "result": self.last_motion_result
        }


    # ==========================
    # 获取连续运动状态
    # ==========================

    def get_segment_status(self):

        return {
            "cells": self.segment_cells,
            "completed": self.segment_completed,
            "duration": self.last_motion_duration,
            "result": self.last_motion_result
        }


    # ==========================
    # 获取机器人完整状态
    # ==========================

    def get_status(self):

        return {
            "motor_command": self.last_command,

            "current_speed": self.current_speed,

            "motion_result": self.last_motion_result,

            "motion_duration": (
                self.last_motion_duration
            ),

            "stop_reason": self.last_stop_reason,

            "emergency_stopped": (
                self.emergency_stopped
            ),

            "rotation_retreated": (
                self.rotation_retreated
            ),

            "sensors": self.get_sensor_status(),

            "push": self.get_push_status(),

            "segment": self.get_segment_status()
        }