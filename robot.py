from time import monotonic
from math import isfinite


# ==========================
# 默认运动参数
# ==========================

SPEED = 100
TURN_SPEED = 70
SLOW_SPEED = 50
PUSH_SPEED = 60


# ==========================
# 红外传感器阈值
# ==========================

# 正前方停车阈值
OBSTACLE_THRESHOLD = 4500

# 接近障碍物时开始减速
SLOW_THRESHOLD = 3500

# 后方障碍物阈值
REAR_THRESHOLD = 4500

# 旋转时外围传感器阈值
ROTATE_THRESHOLD = 4500

# 推动箱子时外围传感器阈值
PUSH_OBSTACLE_THRESHOLD = 4500


# ==========================
# 运动时间参数
# ==========================

# 前进一个逻辑地图单位的估计时间
CELL_MOVE_TIME = 0.5

# 旋转90度的估计时间
TURN_90_TIME = 1.5

# 推动箱子的最大持续时间
PUSH_TIME = 40.0

# 推完箱子后后退的初始时间
RETREAT_TIME = 0.5

# 单次寻找墙壁的最长时间
MAX_FORWARD_TIME = 15.0

# 普通定时运动的最大时间
MAX_MOVE_TIME = 3.0

# 停车后的等待时间
STOP_TIME = 0.3

# 传感器检测间隔
CONTROL_INTERVAL = 0.05


# ==========================
# 自主运动开关
# ==========================

AUTO_MOVEMENT = True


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

        # 最近一次运动结果

        self.last_motion_result = None

        self.last_motion_duration = 0.0

        self.last_stop_reason = None

        # 传感器状态

        self.sensors_ready = False

        # 推箱子状态

        self.is_pushing = False

        self.push_completed = False

        self.push_elapsed = 0.0

        # 紧急停止状态

        self.emergency_stopped = False


    # ==========================
    # 初始化传感器
    # ==========================

    async def init_sensors(self):

        await self.stop()

        await self.node.wait_for_variables({
            "prox.horizontal"
        })

        prox = self.get_proximity()

        if len(prox) != 7:

            raise RuntimeError(
                "Sensores de proximidade indisponíveis."
            )

        self.sensors_ready = True

        print("Sensores inicializados.")

        print(f"Valores dos sensores: {prox}")


    # ==========================
    # 电机控制
    # ==========================

    async def move(self, left, right):

        left = int(left)
        right = int(right)

        # 限制电机指令范围

        left = max(-500, min(500, left))

        right = max(-500, min(500, right))

        # 禁止紧急停止状态下继续运动

        if (
            self.emergency_stopped
            or not AUTO_MOVEMENT
        ):

            await self.stop()

            return False

        command = (left, right)

        # 避免重复发送相同电机指令

        if command != self.last_command:

            await self.node.set_variables({
                "motor.left.target": [left],
                "motor.right.target": [right]
            })

            self.last_command = command

        return True


    # ==========================
    # 停止电机
    # ==========================

    async def stop(self):

        await self.node.set_variables({
            "motor.left.target": [0],
            "motor.right.target": [0]
        })

        self.last_command = (0, 0)


    # ==========================
    # 停车并等待机器人稳定
    # ==========================

    async def stop_and_wait(self, client):

        await self.stop()

        await client.sleep(STOP_TIME)


    # ==========================
    # 基础前进
    # ==========================

    async def forward(self, speed=SPEED):

        return await self.move(speed, speed)


    # ==========================
    # 慢速前进
    # ==========================

    async def slow_forward(self):

        return await self.forward(SLOW_SPEED)


    # ==========================
    # 基础后退
    # ==========================

    async def backward(self, speed=SLOW_SPEED):

        return await self.move(-speed, -speed)


    # ==========================
    # 基础左转
    # ==========================

    async def turn_left(self, speed=TURN_SPEED):

        return await self.move(-speed, speed)


    # ==========================
    # 基础右转
    # ==========================

    async def turn_right(self, speed=TURN_SPEED):

        return await self.move(speed, -speed)


    # ==========================
    # 获取红外传感器数据
    # ==========================

    def get_proximity(self):

        try:

            prox = list(
                self.node.v.prox.horizontal
            )

            if len(prox) != 7:

                return []

            values = [int(value) for value in prox]

            if any(value < 0 for value in values):

                return []

            return values

        except Exception:

            return []


    # ==========================
    # 判断传感器数据是否有效
    # ==========================

    def sensors_available(self):

        return len(self.get_proximity()) == 7


    # ==========================
    # 获取前方全部传感器
    # ==========================

    def get_front_proximity(self):

        prox = self.get_proximity()

        if len(prox) != 7:

            return []

        return prox[:5]


    # ==========================
    # 获取正前方传感器
    # ==========================

    def get_center_proximity(self):

        prox = self.get_proximity()

        if len(prox) != 7:

            return []

        return prox[1:4]


    # ==========================
    # 获取前方外围传感器
    # 注意：不是独立侧面传感器
    # ==========================

    def get_outer_proximity(self):

        prox = self.get_proximity()

        if len(prox) != 7:

            return []

        return [
            prox[0],
            prox[4]
        ]


    # ==========================
    # 获取后方传感器
    # ==========================

    def get_rear_proximity(self):

        prox = self.get_proximity()

        if len(prox) != 7:

            return []

        return prox[5:7]


    # ==========================
    # 判断前方是否存在障碍物
    # ==========================

    def has_obstacle(self):

        prox = self.get_front_proximity()

        if not prox:

            return True

        return max(prox) >= OBSTACLE_THRESHOLD


    # ==========================
    # 判断是否已经接近正前方墙壁
    # ==========================

    def is_close_to_wall(self):

        prox = self.get_center_proximity()

        if not prox:

            return False

        return max(prox) >= OBSTACLE_THRESHOLD


    # ==========================
    # 判断是否需要减速
    # ==========================

    def should_slow_down(self):

        prox = self.get_front_proximity()

        if not prox:

            return True

        return max(prox) >= SLOW_THRESHOLD


    # ==========================
    # 判断后方是否存在障碍物
    # ==========================

    def has_rear_obstacle(self):

        prox = self.get_rear_proximity()

        if not prox:

            return True

        return max(prox) >= REAR_THRESHOLD


    # ==========================
    # 判断旋转方向是否存在明显障碍物
    # ==========================

    def has_rotation_obstacle(
        self,
        direction=None
    ):

        prox = self.get_proximity()

        if len(prox) != 7:

            return True

        # 后方障碍物始终需要检测

        if max(prox[5:7]) >= REAR_THRESHOLD:

            return True

        # 正前方墙壁不直接禁止旋转
        # 检查旋转方向对应的外围传感器

        if direction == "LEFT":

            return prox[0] >= ROTATE_THRESHOLD

        if direction == "RIGHT":

            return prox[4] >= ROTATE_THRESHOLD

        return max(
            prox[0],
            prox[4]
        ) >= ROTATE_THRESHOLD


    # ==========================
    # 判断推箱子时是否存在额外障碍物
    # ==========================

    def has_push_obstacle(self):

        prox = self.get_proximity()

        if len(prox) != 7:

            return True

        # 推箱子时允许正前方接触箱子
        # 不使用中间三个传感器阻止推动

        return max(
            prox[0],
            prox[4],
            prox[5],
            prox[6]
        ) >= PUSH_OBSTACLE_THRESHOLD


    # ==========================
    # 判断箱子是否仍然位于前方
    # ==========================

    def has_box_contact(self):

        prox = self.get_center_proximity()

        if not prox:

            return False

        return max(prox) >= SLOW_THRESHOLD


    # ==========================
    # 获取传感器状态
    # ==========================

    def get_sensor_status(self):

        prox = self.get_proximity()

        if len(prox) != 7:

            return {
                "available": False,
                "values": []
            }

        return {
            "available": True,

            "values": prox,

            "front": max(prox[:5]),

            "center": max(prox[1:4]),

            "outer_left": prox[0],

            "outer_right": prox[4],

            "rear": max(prox[5:7]),

            "front_obstacle": (
                max(prox[:5])
                >= OBSTACLE_THRESHOLD
            ),

            "rear_obstacle": (
                max(prox[5:7])
                >= REAR_THRESHOLD
            ),

            "close_to_wall": (
                max(prox[1:4])
                >= OBSTACLE_THRESHOLD
            )
        }


    # ==========================
    # 保存运动结果
    # ==========================

    def set_motion_result(
        self,
        result,
        start=None
    ):

        self.last_motion_result = result

        self.last_stop_reason = result

        if start is not None:

            self.last_motion_duration = (
                monotonic() - start
            )


    # ==========================
    # 获取最近一次运动结果
    # ==========================

    def get_motion_result(self):

        return self.last_motion_result


    # ==========================
    # 判断运动是否被取消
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

        await self.stop()

        print("Paragem de emergência ativada.")


    # ==========================
    # 解除紧急停止状态
    # ==========================

    def reset_emergency_stop(self):

        self.emergency_stopped = False

        print("Paragem de emergência desativada.")


    # ==========================
    # 定时运动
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
        mechanism_check=None
    ):

        start = monotonic()

        self.last_motion_result = None

        self.last_motion_duration = 0.0

        try:

            if not AUTO_MOVEMENT:

                self.set_motion_result(
                    DISABLED,
                    start
                )

                print(
                    "Movimento autónomo desativado."
                )

                return False

            if mode not in (
                "FRONT",
                "REAR",
                "ROTATE",
                "PUSH"
            ):

                raise ValueError("Modo inválido.")

            # 推箱子允许持续40秒
            # 其他运动保持原来的时间限制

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

                # 更新界面事件
                # 此回调必须快速且不能阻塞

                if on_update is not None:

                    on_update()

                # 检查取消和紧急停止

                if self.is_cancelled(cancelled):

                    self.set_motion_result(
                        CANCELLED,
                        start
                    )

                    print("Movimento cancelado.")

                    return False

                # 检查传感器状态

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

                # ==========================
                # 普通前进
                # ==========================

                if mode == "FRONT":

                    if self.has_obstacle():

                        self.set_motion_result(
                            OBSTACLE,
                            start
                        )

                        print("Obstáculo frontal.")

                        return False

                # ==========================
                # 后退
                # ==========================

                elif mode == "REAR":

                    if self.has_rear_obstacle():

                        self.set_motion_result(
                            OBSTACLE,
                            start
                        )

                        print("Obstáculo traseiro.")

                        return False

                # ==========================
                # 原地旋转
                # ==========================

                elif mode == "ROTATE":

                    if self.has_rotation_obstacle(
                        direction
                    ):

                        self.set_motion_result(
                            BLOCKED,
                            start
                        )

                        print("Rotação bloqueada.")

                        return False

                # ==========================
                # 推动箱子
                # ==========================

                elif mode == "PUSH":

                    self.push_elapsed = (
                        monotonic() - start
                    )

                    # 如果后续增加实体机关检测
                    # 可以提前结束推动任务

                    if mechanism_check is not None:

                        if mechanism_check():

                            self.set_motion_result(
                                MECHANISM_ACTIVATED,
                                start
                            )

                            print(
                                "Mecanismo detetado."
                            )

                            return True

                    # 检查外围障碍物

                    if self.has_push_obstacle():

                        self.set_motion_result(
                            BLOCKED,
                            start
                        )

                        print(
                            "Obstáculo durante "
                            "o movimento da caixa."
                        )

                        return False

                    # 如果失去箱子的接近信号
                    # 停止继续盲目前进

                    if not self.has_box_contact():

                        self.set_motion_result(
                            BLOCKED,
                            start
                        )

                        print(
                            "Contacto com a caixa "
                            "perdido."
                        )

                        return False

                # ==========================
                # 执行运动
                # ==========================

                if not await self.move(left, right):

                    self.set_motion_result(
                        CANCELLED,
                        start
                    )

                    return False

                await client.sleep(
                    CONTROL_INTERVAL
                )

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

            await self.stop_and_wait(client)


    # ==========================
    # 前进一个地图单位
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
    # 后退一个地图单位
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
    # 持续前进直到接近墙壁
    # ==========================

    async def move_until_obstacle(
        self,
        client,
        max_duration=MAX_FORWARD_TIME,
        cancelled=None,
        on_update=None,
        adaptive_speed=True
    ):

        start = monotonic()

        self.last_motion_result = None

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
                "A avançar até encontrar "
                "um obstáculo."
            )

            while monotonic() - start < max_duration:

                if on_update is not None:

                    on_update()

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

                # 接近正前方墙壁或箱子

                if self.is_close_to_wall():

                    self.set_motion_result(
                        OBSTACLE,
                        start
                    )

                    print(
                        "Parede ou objeto próximo."
                    )

                    return OBSTACLE

                # 外围传感器检测到障碍物
                # 不视为正前方二维码停车点

                if self.has_obstacle():

                    self.set_motion_result(
                        BLOCKED,
                        start
                    )

                    print(
                        "Passagem bloqueada."
                    )

                    return BLOCKED

                # 接近障碍物时降低速度

                if (
                    adaptive_speed
                    and self.should_slow_down()
                ):

                    speed = SLOW_SPEED

                else:

                    speed = SPEED

                if not await self.forward(speed):

                    self.set_motion_result(
                        CANCELLED,
                        start
                    )

                    return CANCELLED

                await client.sleep(
                    CONTROL_INTERVAL
                )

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

            # 必须完全停车后才能开始二维码识别

            await self.stop_and_wait(client)


    # ==========================
    # 后退脱离障碍物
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
    # 原地旋转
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

        # 保留旧参数以兼容其他模块
        # 不再要求预先登记旋转坐标

        if direction not in (
            "LEFT",
            "RIGHT"
        ):

            raise ValueError("Direção inválida.")

        if (
            not isfinite(angle)
            or not 0 < angle <= 90
        ):

            raise ValueError("Ângulo inválido.")

        duration = (
            TURN_90_TIME * angle / 90
        )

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

        return await self.timed_move(
            client,
            left,
            right,
            duration,
            mode="ROTATE",
            direction=direction,
            cancelled=cancelled,
            on_update=on_update
        )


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

        # 分成两次90度旋转
        # 每次旋转结束后重新检测环境

        for _ in range(2):

            success = await self.rotate(
                client,
                direction,
                angle=90,
                cancelled=cancelled,
                on_update=on_update
            )

            if not success:

                return False

        return True


    # ==========================
    # 接近箱子
    # ==========================

    async def approach_box(
        self,
        client,
        duration=0.15,
        cancelled=None,
        on_update=None
    ):

        # 如果已经接近箱子
        # 不需要继续前进

        if self.is_close_to_wall():

            await self.stop_and_wait(client)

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

        # 必须由上层任务确认已经识别
        # BOX_left 并完成视觉对准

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

        # 必须已经接近箱子

        if not self.has_box_contact():

            await self.stop()

            self.set_motion_result(BLOCKED)

            print(
                "A caixa não está suficientemente "
                "próxima."
            )

            return False

        self.is_pushing = True

        start = monotonic()

        print("A empurrar a caixa.")

        print(
            f"Tempo máximo: {PUSH_TIME} segundos."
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

            self.push_elapsed = (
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
                        "Tempo de movimento da caixa "
                        "concluído."
                    )

            else:

                print(
                    "Movimento da caixa interrompido."
                )

            return success

        finally:

            self.is_pushing = False

            if self.push_elapsed == 0:

                self.push_elapsed = (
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
    # 获取机器人运动状态
    # ==========================

    def get_status(self):

        return {
            "motor_command": self.last_command,

            "motion_result": self.last_motion_result,

            "motion_duration": (
                self.last_motion_duration
            ),

            "stop_reason": self.last_stop_reason,

            "emergency_stopped": (
                self.emergency_stopped
            ),

            "sensors": self.get_sensor_status(),

            "push": self.get_push_status()
        }