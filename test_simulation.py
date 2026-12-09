import asyncio
import math
import time

from types import SimpleNamespace

import cv2
import numpy as np

import robot
import thymio_game

from maze import (
    MAZE,
    START,
    EXIT,
    BOX,
    BOX_FINAL,
    ROBOT_AFTER_PUSH,
    QR_STOP_POSITIONS,
    QR_HEADINGS,
    INITIAL_HEADING
)


# ==========================
# 模拟参数
# ==========================

SIMULATION_SPEED = 5.0

CELL_MOVE_TIME = robot.CELL_MOVE_TIME
TURN_TIME = robot.TURN_90_TIME

MOTOR_SPEED = robot.SPEED
TURN_SPEED = robot.TURN_SPEED

WALL_THRESHOLD = robot.OBSTACLE_THRESHOLD

ROWS = len(MAZE)
COLS = len(MAZE[0])

DIRECTIONS = (
    (0, -1),
    (1, 0),
    (0, 1),
    (-1, 0)
)

# 模拟位置与地图估算位置允许存在误差

MOVEMENT_FACTOR = 1.0
ROTATION_FACTOR = 1.0

QR_POSITION_TOLERANCE = 0.65
QR_ANGLE_TOLERANCE = 20

CAMERA_WIDTH = 780
CAMERA_HEIGHT = 580


# ==========================
# 模拟物理环境
# ==========================

class VirtualWorld:

    def __init__(self):

        self.x = float(START[0])
        self.y = float(START[1])

        self.angle = INITIAL_HEADING * 90.0

        self.left_motor = 0
        self.right_motor = 0

        self.box_position = tuple(BOX)
        self.box_moved = False

        self.game = None

        self.last_time = time.monotonic()

        self.history = [
            tuple(START)
        ]

    # ==========================
    # 获取物理坐标
    # ==========================

    @property
    def position(self):

        return (
            round(self.x),
            round(self.y)
        )

    @property
    def heading(self):

        return round(
            self.angle / 90
        ) % 4

    @property
    def stopped(self):

        return (
            self.left_motor == 0
            and self.right_motor == 0
        )

    # ==========================
    # 判断物理地图是否可通行
    # ==========================

    def walkable(self, x, y):

        x = round(x)
        y = round(y)

        if not (
            0 <= x < COLS
            and 0 <= y < ROWS
        ):
            return False

        if int(MAZE[y][x]) != 1:
            return False

        return True

    # ==========================
    # 获取方向向量
    # ==========================

    def direction_vector(self):

        angle = math.radians(
            self.angle
        )

        return (
            math.sin(angle),
            -math.cos(angle)
        )

    # ==========================
    # 获取前方坐标
    # ==========================

    def front_position(self):

        dx, dy = DIRECTIONS[
            self.heading
        ]

        x, y = self.position

        return (
            x + dx,
            y + dy
        )

    # ==========================
    # 获取后方坐标
    # ==========================

    def rear_position(self):

        dx, dy = DIRECTIONS[
            self.heading
        ]

        x, y = self.position

        return (
            x - dx,
            y - dy
        )

    # ==========================
    # 判断当前是否面对二维码
    # ==========================

    def visible_qr(self):

        for qr_id, position in (
            QR_STOP_POSITIONS.items()
        ):

            expected_heading = (
                QR_HEADINGS.get(qr_id)
            )

            if expected_heading is None:
                continue

            distance = math.hypot(
                self.x - position[0],
                self.y - position[1]
            )

            if distance > QR_POSITION_TOLERANCE:
                continue

            target_angle = (
                expected_heading * 90
            )

            angle_error = abs(
                (
                    self.angle
                    - target_angle
                    + 180
                ) % 360 - 180
            )

            if angle_error > QR_ANGLE_TOLERANCE:
                continue

            return qr_id

        # 模拟箱子两侧的二维码

        if not self.box_moved:

            bx, by = self.box_position

            if (
                self.position == (bx + 1, by)
                and self.heading == 3
            ):
                return "BOX_right"

            if (
                self.position == (bx - 1, by)
                and self.heading == 1
            ):
                return "BOX_left"

        return None

    # ==========================
    # 判断是否正在推箱子
    # ==========================

    def pushing(self):

        if self.game is None:
            return False

        return (
            self.game.state == "PUSHING"
        )

    # ==========================
    # 更新箱子状态
    # ==========================

    def sync_box(self):

        if self.game is None:
            return

        if (
            self.game.fog_map.box_moved
            and not self.box_moved
        ):

            self.box_moved = True

            self.box_position = tuple(
                BOX_FINAL
            )

            self.x = float(
                ROBOT_AFTER_PUSH[0]
            )

            self.y = float(
                ROBOT_AFTER_PUSH[1]
            )

            print(
                "[SIM] Caixa deslocada:",
                self.box_position
            )

    # ==========================
    # 模拟电机运动
    # ==========================

    def advance(self, dt):

        self.sync_box()

        if self.stopped:
            return

        if self.pushing():
            return

        left = self.left_motor
        right = self.right_motor

        # 根据两个电机速度计算旋转角度

        angular_speed = (
            (left - right)
            / (2 * TURN_SPEED)
            * (90 / TURN_TIME)
        )

        self.angle = (
            self.angle
            + angular_speed
            * dt
            * ROTATION_FACTOR
        ) % 360

        # 根据电机速度计算移动距离

        linear_speed = (
            (left + right)
            / (2 * MOTOR_SPEED)
            / CELL_MOVE_TIME
        )

        if abs(linear_speed) < 0.0001:
            return

        dx, dy = self.direction_vector()

        movement = (
            linear_speed
            * dt
            * MOVEMENT_FACTOR
        )

        new_x = self.x + dx * movement
        new_y = self.y + dy * movement

        # 防止机器人穿墙

        if not self.walkable(
            new_x,
            new_y
        ):
            return

        # 防止直接穿过箱子

        if (
            round(new_x),
            round(new_y)
        ) == self.box_position:

            return

        # 到达二维码停车区域后停止前进

        if linear_speed > 0:

            qr_id = self.visible_qr()

            if qr_id is not None:

                if qr_id in QR_STOP_POSITIONS:

                    target = (
                        QR_STOP_POSITIONS[qr_id]
                    )

                    distance = math.hypot(
                        self.x - target[0],
                        self.y - target[1]
                    )

                    if distance <= 0.05:
                        return

        self.x = new_x
        self.y = new_y

        position = self.position

        if position != self.history[-1]:

            self.history.append(
                position
            )

            print(
                "[SIM] Posição física:",
                position
            )

    # ==========================
    # 模拟红外传感器
    # ==========================

    def proximity(self):

        self.sync_box()

        values = [0] * 7

        front = self.front_position()
        rear = self.rear_position()

        # 推箱子期间保持箱子接触信号

        if self.pushing():

            values[2] = (
                robot.BOX_CONTACT_THRESHOLD
                + 100
            )

            return values

        # 检测前方墙壁

        if not self.walkable(*front):

            values[2] = WALL_THRESHOLD + 100

        # 检测前方箱子

        if front == self.box_position:

            values[2] = (
                robot.BOX_CONTACT_THRESHOLD
                + 100
            )

        # 二维码对应的停车位置

        qr_id = self.visible_qr()

        if qr_id is not None:

            if qr_id.startswith("BOX"):

                values[2] = (
                    robot.BOX_CONTACT_THRESHOLD
                    + 100
                )

            else:

                values[2] = max(
                    values[2],
                    WALL_THRESHOLD + 100
                )

        # 后方碰撞保护

        if not self.walkable(*rear):

            if (
                self.left_motor < 0
                and self.right_motor < 0
            ):

                values[5] = (
                    robot.REAR_THRESHOLD + 100
                )

                values[6] = (
                    robot.REAR_THRESHOLD + 100
                )

        return values


# ==========================
# 虚拟传感器接口
# ==========================

class VirtualProximity:

    def __init__(self, world):

        self.world = world

    @property
    def horizontal(self):

        return self.world.proximity()


# ==========================
# 虚拟 Thymio 节点
# ==========================

class VirtualNode:

    def __init__(self, world):

        self.world = world
        self.listeners = set()
        world.telemetry_node = self

        self.v = SimpleNamespace(
            prox=VirtualProximity(world)
        )

    async def wait_for_variables(
        self,
        variables
    ):

        self.publish_variables()

    def add_variables_changed_listener(self, listener):
        self.listeners.add(listener)

    def remove_variables_changed_listener(self, listener):
        self.listeners.discard(listener)

    def publish_variables(self):
        # Ideal wheel response in this simulator; not physical measurements.
        values = {'prox.horizontal': list(self.v.prox.horizontal),
                  'motor.left.speed': [self.world.left_motor],
                  'motor.right.speed': [self.world.right_motor]}
        for listener in tuple(self.listeners):
            listener(self, values)

    async def set_variables(
        self,
        variables
    ):

        if "motor.left.target" in variables:

            self.world.left_motor = int(
                variables["motor.left.target"][0]
            )

        if "motor.right.target" in variables:

            self.world.right_motor = int(
                variables["motor.right.target"][0]
            )

    async def lock(self):

        return True

    async def unlock(self):

        return True


# ==========================
# 模拟时间和客户端
# ==========================

class VirtualClient:

    def __init__(self, world):

        self.world = world

        self.virtual_time = (
            time.monotonic()
        )

    def monotonic(self):

        return self.virtual_time

    async def sleep(self, duration, wake=None):

        duration = max(
            0.0,
            float(duration)
        )

        remaining = duration

        # 小时间步模拟连续运动

        while remaining > 0.000001:

            dt = min(
                remaining,
                0.02
            )

            self.world.advance(dt)

            self.virtual_time += dt

            if hasattr(self.world, 'telemetry_node'):
                self.world.telemetry_node.publish_variables()
            if wake is not None and wake():
                break

            remaining -= dt

        await asyncio.sleep(
            duration / SIMULATION_SPEED
        )


# ==========================
# 虚拟摄像头
# ==========================

class VirtualCamera:

    def __init__(self, world):

        self.world = world

        self.frame_id = 0

        self.last_qr = None
        self.last_frame_id = None

        self.confirmation_count = 0

        self.last_detection = None

    # ==========================
    # 绘制模拟摄像头画面
    # ==========================

    def read(self):

        self.frame_id += 1

        frame = np.zeros(
            (
                CAMERA_HEIGHT,
                CAMERA_WIDTH,
                3
            ),
            dtype=np.uint8
        )

        frame[:] = (28, 23, 18)

        cv2.putText(
            frame,
            "CAMARA VIRTUAL",
            (25, 45),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.0,
            (255, 255, 255),
            2
        )

        cv2.putText(
            frame,
            (
                f"Posicao fisica: "
                f"({self.world.x:.2f}, "
                f"{self.world.y:.2f})"
            ),
            (25, 95),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (100, 220, 255),
            2
        )

        cv2.putText(
            frame,
            (
                f"Orientacao: "
                f"{self.world.angle:.1f} graus"
            ),
            (25, 135),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (100, 220, 255),
            2
        )

        cv2.putText(
            frame,
            (
                f"Motores: "
                f"{self.world.left_motor} / "
                f"{self.world.right_motor}"
            ),
            (25, 175),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (100, 220, 255),
            2
        )

        qr_id = self.world.visible_qr()

        if (
            qr_id is not None
            and self.world.stopped
        ):

            cv2.rectangle(
                frame,
                (290, 210),
                (490, 410),
                (230, 230, 230),
                -1
            )

            cv2.putText(
                frame,
                qr_id,
                (305, 320),
                cv2.FONT_HERSHEY_SIMPLEX,
                1.0,
                (0, 0, 0),
                2
            )

        else:

            cv2.putText(
                frame,
                "Sem codigo QR visivel",
                (180, 310),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (180, 180, 180),
                2
            )

        return frame

    def read_with_id(self):

        frame = self.read()

        return frame, self.frame_id

    def get_frame_id(self):

        return self.frame_id

    def get_frame_age(self):

        return 0.0

    def is_available(self):

        return True

    # ==========================
    # 模拟二维码识别
    # ==========================

    def detect_qr(
        self,
        frame,
        expected=None,
        min_area_ratio=0.0,
        **kwargs
    ):

        if not self.world.stopped:
            return None

        qr_id = self.world.visible_qr()

        if qr_id is None:
            return None

        if (
            expected is not None
            and qr_id != expected
        ):

            return None

        detection = {

            "id": qr_id,

            "raw": qr_id,
            "payload": qr_id,

            "method": "Simulacao",

            "center_x": CAMERA_WIDTH / 2,
            "center_y": CAMERA_HEIGHT / 2,

            "frame_width": CAMERA_WIDTH,
            "frame_height": CAMERA_HEIGHT,

            "error_x": 0.0,
            "error_y": 0.0,

            "centered": True,

            "area": 40000,
            "area_ratio": 0.15,

            "qr_width": 200,
            "qr_height": 200,

            "horizontal_skew": 0.0,
            "vertical_skew": 0.0,

            "is_box": qr_id.startswith(
                "BOX"
            ),

            "corners": np.array(
                [
                    [290, 210],
                    [490, 210],
                    [490, 410],
                    [290, 410]
                ],
                dtype=np.float32
            )
        }

        self.last_detection = detection

        return detection

    def detect_all_qrs(
        self,
        frame,
        **kwargs
    ):

        detection = self.detect_qr(
            frame,
            **kwargs
        )

        if detection is None:
            return []

        return [detection]

    # ==========================
    # 二维码连续确认
    # ==========================

    def reset_confirmation(self):

        self.last_qr = None

        self.last_frame_id = None

        self.confirmation_count = 0

    def confirm_detection(
        self,
        detection,
        frame_id=None,
        required=2
    ):

        if detection is None:

            self.reset_confirmation()

            return None

        if (
            frame_id is not None
            and frame_id == self.last_frame_id
        ):

            return None

        self.last_frame_id = frame_id

        qr_id = detection["id"]

        if qr_id == self.last_qr:

            self.confirmation_count += 1

        else:

            self.last_qr = qr_id

            self.confirmation_count = 1

        if (
            self.confirmation_count
            >= required
        ):

            return detection

        return None

    def get_confirmation_count(self):

        return self.confirmation_count

    def get_last_detection(self):

        return self.last_detection

    def get_sharpness(self, frame):

        return 100.0

    def get_qr_area(self, detection):

        if detection is None:
            return 0.0

        return detection.get(
            "area_ratio",
            0.0
        )

    def is_centered(
        self,
        detection,
        *args,
        **kwargs
    ):

        return detection is not None

    def get_alignment_direction(
        self,
        detection,
        *args,
        **kwargs
    ):

        return None

    def is_box_left(self, detection):

        return (
            detection is not None
            and detection["id"] == "BOX_left"
        )

    def is_box_right(self, detection):

        return (
            detection is not None
            and detection["id"] == "BOX_right"
        )

    # ==========================
    # 绘制识别框
    # ==========================

    def draw_detection(
        self,
        frame,
        detection=None,
        *args,
        **kwargs
    ):

        if frame is None:
            return None

        result = frame.copy()

        if detection is not None:

            cv2.rectangle(
                result,
                (290, 210),
                (490, 410),
                (0, 255, 100),
                3
            )

        return result

    def draw_alignment(
        self,
        frame,
        *args,
        **kwargs
    ):

        return frame

    def close(self):

        print(
            "[SIM] Câmara virtual encerrada."
        )


# ==========================
# 启动原项目
# ==========================

async def main():

    print("============================")

    print("MODO DE SIMULAÇÃO")

    print("Sem ligação ao Thymio.")

    print("Sem câmara física.")

    print("============================")

    world = VirtualWorld()

    client = VirtualClient(world)

    node = VirtualNode(world)
    node.thymio = client

    # 保存原有接口

    original_camera = (
        thymio_game.Camera
    )

    original_robot_clock = (
        robot.monotonic
    )

    original_game_clock = (
        thymio_game.monotonic
    )

    # 只在本次模拟进程中替换硬件接口

    thymio_game.Camera = (
        lambda: VirtualCamera(world)
    )

    robot.monotonic = client.monotonic

    thymio_game.monotonic = (
        client.monotonic
    )

    game = None

    try:

        # 直接创建原有游戏控制器

        game = thymio_game.ThymioGame(
            client,
            node
        )

        world.game = game

        # 执行原项目完整自主任务

        await game.run()

    finally:

        try:

            if game is not None:

                await game.close()

        finally:

            # 恢复原有接口

            thymio_game.Camera = (
                original_camera
            )

            robot.monotonic = (
                original_robot_clock
            )

            thymio_game.monotonic = (
                original_game_clock
            )

            print("============================")

            print(
                "Simulação terminada."
            )

            print(
                "Posição física final:",
                world.position
            )

            print(
                "Percurso físico:",
                world.history
            )

            print("============================")


# ==========================
# 程序入口
# ==========================

if __name__ == "__main__":

    try:

        asyncio.run(main())

    except KeyboardInterrupt:

        print(
            "Simulação interrompida."
        )
