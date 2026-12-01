from time import monotonic
from math import isfinite


# ==========================
# 运动参数
# ==========================

SPEED = 200
TURN_SPEED = 70
SLOW_SPEED = 50
PUSH_SPEED = 60

# 转向保护专用后退速度
TURN_RETREAT_SPEED = 100

# 转向保护专用后退时间
TURN_RETREAT_TIME = 0.9

# 最大保护后退次数
MAX_TURN_RETREATS = 3


# ==========================
# 传感器配置
# ==========================

FRONT_SENSOR_IDS = (1, 2, 3)
REAR_SENSOR_IDS = (5, 6)

SENSOR_COUNT = 7


# ==========================
# 红外传感器阈值
# ==========================

OBSTACLE_THRESHOLD = 4500
SLOW_THRESHOLD = 3500
REAR_THRESHOLD = 4500

ROTATE_THRESHOLD = 4500
PUSH_OBSTACLE_THRESHOLD = 4500


# ==========================
# 运动时间参数
# ==========================

CELL_MOVE_TIME = 0.5
TURN_90_TIME = 3.1
PUSH_TIME = 40.0
RETREAT_TIME = 0.5

MAX_FORWARD_TIME = 15.0
MAX_MOVE_TIME = 3.5

STOP_TIME = 0.3
CONTROL_INTERVAL = 0.05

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
        self.last_motion_result = None
        self.last_motion_duration = 0.0
        self.last_stop_reason = None

        self.sensors_ready = False

        self.is_pushing = False
        self.push_completed = False
        self.push_elapsed = 0.0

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

            await self.stop()

            return False

        command = (left, right)

        if command != self.last_command:

            await self.node.set_variables({
                "motor.left.target": [left],
                "motor.right.target": [right]
            })

            self.last_command = command

        return True


    # ==========================
    # 停止机器人
    # ==========================

    async def stop(self):

        await self.node.set_variables({
            "motor.left.target": [0],
            "motor.right.target": [0]
        })

        self.last_command = (0, 0)


    async def stop_and_wait(self, client):

        await self.stop()

        await client.sleep(STOP_TIME)


    # ==========================
    # 基础运动
    # ==========================

    async def forward(self, speed=SPEED):

        return await self.move(speed, speed)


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


    # ==========================
    # 保留旧版中心传感器接口
    # ==========================

    def get_center_proximity(self):

        return self.get_front_proximity()


    # ==========================
    # 保留旧版外围传感器接口
    # ==========================

    def get_outer_proximity(self):

        return []


    # ==========================
    # 获取后方两个传感器
    # ==========================

    def get_rear_proximity(self):

        return self.get_sensor_values(
            REAR_SENSOR_IDS
        )


    # ==========================
    # 判断前方障碍物
    # ==========================

    def has_obstacle(self):

        prox = self.get_front_proximity()

        if not prox:

            return True

        return max(prox) >= OBSTACLE_THRESHOLD


    # ==========================
    # 判断是否到达扫码停车位置
    # ==========================

    def is_close_to_wall(self):

        prox = self.get_front_proximity()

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
    # 判断后方障碍物
    # ==========================

    def has_rear_obstacle(self):

        prox = self.get_rear_proximity()

        if not prox:

            return True

        return max(prox) >= REAR_THRESHOLD


    # ==========================
    # 判断旋转时的障碍物
    # 没有侧面传感器
    # ==========================

    def has_rotation_obstacle(
        self,
        direction=None
    ):

        if not self.sensors_available():

            return True

        return self.has_rear_obstacle()


    # ==========================
    # 判断推箱子时的异常情况
    # ==========================

    def has_push_obstacle(self):

        if not self.sensors_available():

            return True

        return self.has_rear_obstacle()


    # ==========================
    # 判断箱子是否仍然位于前方
    # ==========================

    def has_box_contact(self):

        prox = self.get_front_proximity()

        if not prox:

            return False

        return max(prox) >= SLOW_THRESHOLD


    # ==========================
    # 获取传感器状态
    # ==========================

    def get_sensor_status(self):

        prox = self.get_proximity()

        if len(prox) != SENSOR_COUNT:

            return {
                "available": False,
                "values": []
            }

        front = [
            prox[i]
            for i in FRONT_SENSOR_IDS
        ]

        rear = [
            prox[i]
            for i in REAR_SENSOR_IDS
        ]

        return {

            "available": True,

            "values": prox,

            "front_values": front,

            "rear_values": rear,

            "front": max(front),

            "center": max(front),

            "rear": max(rear),

            "outer_left": 0,

            "outer_right": 0,

            "side_sensors_available": False,

            "front_obstacle": (
                max(front) >= OBSTACLE_THRESHOLD
            ),

            "rear_obstacle": (
                max(rear) >= REAR_THRESHOLD
            ),

            "close_to_wall": (
                max(front) >= OBSTACLE_THRESHOLD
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

        await self.stop()

        print("Paragem de emergência ativada.")


    def reset_emergency_stop(self):

        self.emergency_stopped = False

        print(
            "Paragem de emergência desativada."
        )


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

                if self.is_cancelled(cancelled):

                    self.set_motion_result(
                        CANCELLED,
                        start
                    )

                    print("Movimento cancelado.")

                    return False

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

                        await self.stop()

                        self.set_motion_result(
                            OBSTACLE,
                            start
                        )

                        print("Obstáculo frontal.")

                        print(
                            "Sensores frontais:",
                            self.get_front_proximity()
                        )

                        return False

                # ==========================
                # 后退
                # ==========================

                elif mode == "REAR":

                    if self.has_rear_obstacle():

                        await self.stop()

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

                        await self.stop()

                        self.set_motion_result(
                            BLOCKED,
                            start
                        )

                        print(
                            "Rotação bloqueada "
                            "por obstáculo traseiro."
                        )

                        return False

                # ==========================
                # 推动箱子
                # ==========================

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
                            "Movimento da caixa "
                            "bloqueado."
                        )

                        return False

                    if not self.has_box_contact():

                        await self.stop()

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
                # 执行电机指令
                # ==========================

                if not await self.move(left, right):

                    self.set_motion_result(
                        CANCELLED,
                        start
                    )

                    return False

                if on_update is not None:

                    on_update()

                await client.sleep(
                    CONTROL_INTERVAL
                )

            await self.stop()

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
    # 持续前进直到遇到墙壁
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
        self.last_motion_duration = 0.0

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
                "uma parede ou objeto."
            )

            while monotonic() - start < max_duration:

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

                # 达到停车阈值后立即停止

                if self.is_close_to_wall():

                    await self.stop()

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

                # 接近墙壁时减速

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

                if on_update is not None:

                    on_update()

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

            await self.stop_and_wait(client)


    # ==========================
    # 普通后退
    # 保留原来的速度和时间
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
    # 转向专用保护后退
    # 不影响普通后退和推箱子任务
    # ==========================

    async def retreat_for_turn(
        self,
        client,
        cancelled=None,
        on_update=None
    ):

        await self.stop()

        try:

            if self.is_cancelled(cancelled):

                self.set_motion_result(CANCELLED)

                return False

            if not self.sensors_available():

                self.set_motion_result(SENSOR_ERROR)

                return False

            print(
                "Sensores frontais antes de recuar:",
                self.get_front_proximity()
            )

            print(
                "Sensores traseiros antes de recuar:",
                self.get_rear_proximity()
            )

            # 已经有足够空间时不需要后退

            if not self.should_slow_down():

                return True

            for attempt in range(MAX_TURN_RETREATS):

                # 检查取消操作

                if self.is_cancelled(cancelled):

                    self.set_motion_result(CANCELLED)

                    return False

                # 检查传感器

                if not self.sensors_available():

                    self.set_motion_result(SENSOR_ERROR)

                    return False

                # 前方距离足够时结束后退

                if not self.should_slow_down():

                    print(
                        "Distância frontal suficiente."
                    )

                    return True

                # 后方有障碍物时禁止后退

                if self.has_rear_obstacle():

                    self.set_motion_result(BLOCKED)

                    print(
                        "Não existe espaço para recuar."
                    )

                    return False

                print(
                    f"A recuar para rodar: "
                    f"{attempt + 1}/{MAX_TURN_RETREATS}"
                )

                print(
                    f"Velocidade: "
                    f"{TURN_RETREAT_SPEED}"
                )

                print(
                    f"Duração máxima: "
                    f"{TURN_RETREAT_TIME:.2f} segundos."
                )

                # 执行独立的保护后退
                # 后退期间持续检测后方障碍物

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

                    print(
                        "Movimento de recuo interrompido."
                    )

                    return False

                # 后退完成后等待传感器更新

                await self.stop_and_wait(client)

                if not self.sensors_available():

                    self.set_motion_result(SENSOR_ERROR)

                    return False

                front = self.get_front_proximity()

                rear = self.get_rear_proximity()

                print(
                    "Sensores frontais após recuar:",
                    front
                )

                print(
                    "Sensores traseiros após recuar:",
                    rear
                )

                print(
                    f"Valor frontal máximo: "
                    f"{max(front)}"
                )

                # 达到安全距离后不再继续后退

                if not self.should_slow_down():

                    print(
                        "Espaço suficiente para rodar."
                    )

                    return True

            # 达到最大后退次数后再次检查

            if not self.sensors_available():

                self.set_motion_result(SENSOR_ERROR)

                return False

            if self.should_slow_down():

                self.set_motion_result(BLOCKED)

                print(
                    "Espaço insuficiente para rodar."
                )

                print(
                    "Sensores frontais:",
                    self.get_front_proximity()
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

        if direction not in ("LEFT", "RIGHT"):

            raise ValueError("Direção inválida.")

        if (
            not isfinite(angle)
            or not 0 < angle <= 90
        ):

            raise ValueError("Ângulo inválido.")

        try:

            # 旋转前完全停止

            await self.stop_and_wait(client)

            if self.is_cancelled(cancelled):

                self.set_motion_result(CANCELLED)

                return False

            if not self.sensors_available():

                self.set_motion_result(SENSOR_ERROR)

                print("Sensores indisponíveis.")

                return False

            # ==========================
            # 大角度旋转前进行保护后退
            # 小角度箱子对准不执行后退
            # ==========================

            if angle >= 45:

                if self.should_slow_down():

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

            # ==========================
            # 转向前最终安全检查
            # ==========================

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

            if angle >= 45 and self.should_slow_down():

                self.set_motion_result(BLOCKED)

                print(
                    "Distância frontal insuficiente."
                )

                return False

            # 使用原来的转向时间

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

            # ==========================
            # 执行旋转
            # ==========================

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

            await self.stop_and_wait(client)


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
    # 获取机器人完整状态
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