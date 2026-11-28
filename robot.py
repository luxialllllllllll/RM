from time import monotonic

# ==========================
# 运动参数
# ==========================

SPEED = 100
TURN_SPEED = 70
SLOW_SPEED = 50
PUSH_SPEED = 60

OBSTACLE_THRESHOLD = 3000

# 以下参数需要实体校准
CELL_MOVE_TIME = 0.5
TURN_90_TIME = 0.8
PUSH_TIME = 0.8

STOP_TIME = 0.3
CONTROL_INTERVAL = 0.05

from physical_config import CALIBRATED, CELL_MOVE_TIME, TURN_90_TIME, PUSH_TIME


class Robot:

    def __init__(self, node):

        self.node = node
        self.last_command = None

    # 初始化传感器
    async def init_sensors(self):

        await self.node.wait_for_variables({
            "prox.horizontal"
        })

        print("Sensores inicializados.")

    # 控制左右电机
    async def move(self, left, right):

        command = (left, right)

        if command != self.last_command:

            await self.node.set_variables({
                "motor.left.target": [left],
                "motor.right.target": [right]
            })

            self.last_command = command

    async def stop(self):

        await self.node.set_variables({
            "motor.left.target": [0],
            "motor.right.target": [0]
        })

        self.last_command = (0, 0)

    async def forward(self, speed=SPEED):

        await self.move(speed, speed)

    async def backward(self, speed=SLOW_SPEED):

        await self.move(-speed, -speed)

    async def turn_left(self, speed=TURN_SPEED):

        await self.move(-speed, speed)

    async def turn_right(self, speed=TURN_SPEED):

        await self.move(speed, -speed)

    # ==========================
    # 红外传感器
    # ==========================

    def get_proximity(self):

        return list(self.node.v.prox.horizontal)

    def has_obstacle(self):

        prox = self.get_proximity()

        if len(prox) < 7:
            return True

        return max(prox[:5]) >= OBSTACLE_THRESHOLD

    def has_rear_obstacle(self):

        prox = self.get_proximity()

        if len(prox) < 7:
            return True

        return max(prox[5:7]) >= OBSTACLE_THRESHOLD

    # ==========================
    # 定时移动
    # ==========================

    async def timed_move(
        self,
        client,
        left,
        right,
        duration,
        mode="FRONT",
        cancelled=None
    ):

        try:

            if not CALIBRATED:

                raise RuntimeError(
                    "Calibração necessária."
                )

            if not 0 < duration <= 3:

                raise ValueError(
                    "Duração inválida."
                )

            start = monotonic()

            while monotonic() - start < duration:

                if cancelled and cancelled():
                    return False

                if mode == "FRONT":

                    if self.has_obstacle():

                        print("Obstáculo frontal.")
                        return False

                elif mode == "REAR":

                    if self.has_rear_obstacle():

                        print("Obstáculo traseiro.")
                        return False

                elif mode == "ROTATE":

                    if (
                        self.has_obstacle()
                        or self.has_rear_obstacle()
                    ):

                        print("Rotação bloqueada.")
                        return False

                elif mode == "PUSH":
                    prox = self.get_proximity()
                    if len(prox) < 7 or max(prox[0], prox[4], prox[5], prox[6]) >= OBSTACLE_THRESHOLD:
                        return False
                else:
                    raise ValueError("Modo inválido.")

                await self.move(left, right)

                await client.sleep(CONTROL_INTERVAL)

            return True

        finally:

            await self.stop()

            await client.sleep(STOP_TIME)

    # 前进一个地图单位
    async def move_cell(self, client, cancelled=None):

        return await self.timed_move(
            client,
            SPEED,
            SPEED,
            CELL_MOVE_TIME,
            mode="FRONT",
            cancelled=cancelled
        )

    async def move_cell_backward(self, client, cancelled=None):
        return await self.timed_move(client, -SPEED, -SPEED, CELL_MOVE_TIME,
                                     mode="REAR", cancelled=cancelled)

    # 后退
    async def retreat(
        self,
        client,
        duration=0.2,
        cancelled=None
    ):

        return await self.timed_move(
            client,
            -SLOW_SPEED,
            -SLOW_SPEED,
            duration,
            mode="REAR",
            cancelled=cancelled
        )

    # ==========================
    # 旋转
    # ==========================

    async def rotate(
        self,
        client,
        direction,
        angle=90,
        cancelled=None,
        clearance_confirmed=False
    ):

        if not clearance_confirmed:

            await self.stop()

            print("Espaço de rotação não confirmado.")

            return False

        if direction not in ("LEFT", "RIGHT"):

            raise ValueError("Direção inválida.")

        if not 0 < angle <= 90:

            raise ValueError("Ângulo inválido.")

        duration = TURN_90_TIME * angle / 90

        if direction == "LEFT":

            left = -TURN_SPEED
            right = TURN_SPEED

        else:

            left = TURN_SPEED
            right = -TURN_SPEED

        return await self.timed_move(
            client,
            left,
            right,
            duration,
            mode="ROTATE",
            cancelled=cancelled
        )

    # ==========================
    # 低速接近箱子
    # ==========================

    async def approach_box(
        self,
        client,
        duration=0.15,
        cancelled=None
    ):

        return await self.timed_move(
            client,
            SLOW_SPEED,
            SLOW_SPEED,
            duration,
            mode="FRONT",
            cancelled=cancelled
        )

    # ==========================
    # 推动箱子
    # ==========================

    async def push_box(
        self,
        client,
        aligned=False,
        clearance_confirmed=False,
        cancelled=None
    ):

        if not aligned or not clearance_confirmed:

            await self.stop()

            print("Movimento da caixa não autorizado.")

            return False

        print("A empurrar a caixa.")

        # 仅在箱子已经确认且推动空间足够时
        # 才允许短时间接触目标物体

        return await self.timed_move(
            client,
            PUSH_SPEED,
            PUSH_SPEED,
            min(PUSH_TIME, 1.0),
            mode="PUSH",
            cancelled=cancelled
        )