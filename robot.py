from time import monotonic
from math import isfinite
from pathlib import Path


# ==========================
# 运动参数
# ==========================

SPEED = 220
TURN_SPEED = 70
SLOW_SPEED = 50
PUSH_SPEED = 60
BOX_APPROACH_STEP_TIME = 0.50

TURN_RETREAT_SPEED = 100
TURN_RETREAT_TIME = 0.4
QR13_TURN_RETREAT_TIME = 0.1
QR5_TURN_RETREAT_TIME = 0.3
QR5_TURN_RETREAT_EXTRA_STEP = 0.1
# 0.3 秒初始短退 + 最多 6 次 0.1 秒补退，总上限 0.9 秒。
QR5_TURN_RETREAT_EXTRA_ATTEMPTS = 6
QR5_PRETURN_SIDE_THRESHOLD = 3800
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
OBSTACLE_THRESHOLD = 3200
QR5_STOP_THRESHOLD = 3400
QR7_STOP_THRESHOLD = 3400

# 正常前进减速阈值
SLOW_THRESHOLD = 1200

# 独立的转向保护阈值
TURN_CLEARANCE_THRESHOLD = 3500

# 独立的箱子接触阈值
BOX_CONTACT_THRESHOLD = 3500

REAR_THRESHOLD = 4500
ROTATE_THRESHOLD = 4500
QR5_ROTATE_HARD_THRESHOLD = 4700
QR5_LEFT_FRONT_SWEEP_THRESHOLD = 5000  # QR5 right turn only; sensor 1 sweeps past the wall.
QR5_ROTATE_CONFIRM_TIME = 0.10
QR17_BOX_CONTACT_THRESHOLD = 5000  # Limited frontal-contact allowance, not a force measurement.
QR17_TURN_CONTACT_THRESHOLD = 5200  # Only the initial QR17 right turn, not visual corrections.
QR17_TURN_HARD_THRESHOLD = 5500
QR17_TURN_CONFIRM_TIME = 0.15
BOX_ALIGN_CONTACT_THRESHOLD = 5200  # Immediate limit for confirmed BOX_left micro-turns.
PUSH_OBSTACLE_THRESHOLD = 4500


# ==========================
# 运动时间参数
# ==========================

CELL_MOVE_TIME = 1.5

TURN_90_TIME = 3.0
BOX_RIGHT_TURN_90_TIME = 3.1 # Correct under-turn from BOX_right toward QR16 (west -> south).
QR4_TURN_90_TIME = 3.0 # Correct under-turn on the north-to-east turn toward QR5.
QR5_TURN_90_TIME = 3.2 # Reduce overshoot on the east-to-south turn toward QR7.
QR7_TURN_90_TIME = 3.0 # Small correction for the south-to-east left turn toward QR8.
QR8_TURN_90_TIME = 2.8
QR16_TURN_90_TIME = 3.1 # QR16: south-to-west right turn toward QR14.

# Desired physical displacement; timing must be calibrated with the loaded box.
PUSH_TARGET_DISTANCE_CM = 15.0 
PUSH_TIME = 11.0  # Increased by 3 s after physical trials; actual distance needs measurement.
RETREAT_TIME = 0.9

MAX_FORWARD_TIME = 15.0
MAX_MOVE_TIME = 3.5

STOP_TIME = 0.3
CONTROL_INTERVAL = 0.05

AUTO_MOVEMENT = True

# ==========================
# 键盘辅助转向
# ==========================

# 自动前进时按住 ← / → 微调方向：一侧轮子加速、另一侧减速。
# 只作用于普通前进，不影响旋转、后退、靠近箱子和推箱子；
# 所有障碍物保护照常生效。
STEER_ASSIST = True
# 每侧轮子的速度变化量（SPEED=220 时约 12 度/秒）
STEER_WHEEL_DELTA = 25


# ==========================
# 平滑运动参数
# ==========================

# 每次加速的最大速度变化
ACCELERATION_STEP = 40

# 每次减速的最大速度变化
DECELERATION_STEP = 60

# 减少传感器波动引起的速度变化
SPEED_CHANGE_THRESHOLD = 10
FORWARD_RECOVERY_DELAY = 0.20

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

        print(f"Robot source: {Path(__file__).resolve()} | QR5 clearance v2")
        print("QR5/QR7: rotação no local, sem recuo automático.")
        self.node = node
        self.forward_stop_threshold = OBSTACLE_THRESHOLD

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
        self.forward_recovery_until = 0.0

        self.last_update_time = 0.0

        # 记录旋转时是否发生保护后退
        self.rotation_retreated = False
        self.rotation_started = False

        # 连续路径运动记录
        self.segment_cells = 0
        self.segment_completed = False

        # 前方停车后锁定扫码资格，实际再次移动时自动清除
        self.wall_stop_latched = False

        # 键盘辅助转向：返回 -1（左）/ 0 / 1（右）的函数，由界面提供
        self.steer_input = None
        self.last_steer = 0


    # ==========================
    # 键盘辅助转向
    # ==========================

    def apply_steer(self, left, right):
        """普通前进时按键盘输入给左右轮加上小的速度差。"""
        steer = 0
        if STEER_ASSIST and self.steer_input is not None and left == right > 0:
            try:
                steer = int(self.steer_input())
            except Exception:
                steer = 0
            steer = max(-1, min(1, steer))

        if steer != self.last_steer:
            print({-1: "Correção manual: esquerda.",
                   0: "Correção manual: terminada.",
                   1: "Correção manual: direita."}[steer])
            self.last_steer = steer

        if steer == 0:
            return left, right

        # 向右：左轮加速、右轮减速；不允许任何一侧变成后退
        delta = STEER_WHEEL_DELTA * steer
        return max(0, left + delta), max(0, right - delta)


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
        self.forward_recovery_until = 0.0


    async def stop_and_wait(self, client):

        await self.stop()

        await client.sleep(STOP_TIME)


    # ==========================
    # 基础运动
    # ==========================

    async def forward(self, speed=SPEED):

        success = await self.move(*self.apply_steer(speed, speed))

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
        return (max(values[i] for i in FRONT_SENSOR_IDS) >= self.forward_stop_threshold
                or max(values[i] for i in SIDE_SENSOR_IDS) >= SIDE_OBSTACLE_THRESHOLD)


    # ==========================
    # 判断是否到达扫码停车位置
    # ==========================

    def is_close_to_wall(self):

        # 斜着接近二维码墙面时，前侧传感器可能比中央更早靠墙。
        values = self.get_front_proximity()

        if len(values) != len(FRONT_SENSOR_IDS):

            return False

        return max(values) >= self.forward_stop_threshold

    def configure_forward_stop(self, approaching_qr5=False, approaching_qr7=False):
        self.forward_stop_threshold = (
            QR5_STOP_THRESHOLD if approaching_qr5
            else QR7_STOP_THRESHOLD if approaching_qr7 else OBSTACLE_THRESHOLD)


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

    def has_rotation_obstacle(self, direction=None, allow_box_contact=False, box_visual_correction=False):
        # 旋转过程中所有传感器均参与紧急碰撞保护
        values = self.get_proximity()
        if len(values) != SENSOR_COUNT:
            return True
        if allow_box_contact and direction in ("LEFT", "RIGHT"):
            threshold = BOX_ALIGN_CONTACT_THRESHOLD if box_visual_correction else QR17_BOX_CONTACT_THRESHOLD
            return (max(values[i] for i in (0, 4, 5, 6)) >= ROTATE_THRESHOLD
                    or max(values[i] for i in FRONT_SENSOR_IDS) >= threshold)
        return max(values) >= ROTATE_THRESHOLD


    # ==========================
    # 判断推箱子时的异常情况
    # ==========================

    def has_push_obstacle(self):
        values = self.get_proximity()
        return (len(values) != SENSOR_COUNT
                or max(values[i] for i in (0, 4, 5, 6)) >= PUSH_OBSTACLE_THRESHOLD)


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
        front = max(values[i] for i in FRONT_SENSOR_IDS)
        side = max(values[i] for i in SIDE_SENSOR_IDS)
        if front >= self.forward_stop_threshold or side >= SIDE_OBSTACLE_THRESHOLD:
            return 0
        if front <= SLOW_THRESHOLD:
            speed = SPEED
        else:
            ratio = (OBSTACLE_THRESHOLD - front) / (OBSTACLE_THRESHOLD - SLOW_THRESHOLD)
            speed = SLOW_SPEED + (SPEED - SLOW_SPEED) * max(0.0, min(1.0, ratio))
        if side >= SIDE_SLOW_THRESHOLD or front >= OBSTACLE_THRESHOLD:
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

    def select_forward_speed(self, target_speed):
        """Use the same acceleration ramp for both forward navigation paths."""
        target_speed = max(0, int(target_speed))
        now = monotonic()
        if target_speed <= self.current_speed:
            self.forward_recovery_until = now + FORWARD_RECOVERY_DELAY
            return target_speed
        if target_speed <= SLOW_SPEED:
            self.forward_recovery_until = now + FORWARD_RECOVERY_DELAY
            return min(target_speed, self.calculate_smooth_speed(target_speed))
        if self.current_speed > 0 and now < self.forward_recovery_until:
            return self.current_speed
        return min(target_speed, self.calculate_smooth_speed(target_speed))

    async def smooth_forward(self, target_speed=None):

        if target_speed is None:

            target_speed = self.calculate_forward_speed()

        if target_speed <= 0:

            await self.stop()

            return False

        # 加速平滑处理，减速立即服从传感器给出的速度上限。
        speed = self.select_forward_speed(target_speed)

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
        on_progress=None,
        allow_box_contact=False,
        qr5_rotation_filter=False,
        qr17_turn_contact=False,
        box_visual_correction=False
    ):

        start = monotonic()

        self.last_motion_result = None
        self.last_motion_duration = 0.0

        # 只从电机指令成功发出后计时，停车等待不计入路线。
        motion_started = None
        adaptive_front = mode == "FRONT" and left == right and left > 0
        progress_clock = None
        progress_speed = 0.0
        equivalent_time = 0.0
        rotation_over_limit_since = None
        if qr17_turn_contact and not (mode == "ROTATE" and direction == "RIGHT" and allow_box_contact):
            raise ValueError("Contacto QR17 permitido apenas na rotação direita para a caixa.")
        if box_visual_correction and not (mode == "ROTATE" and allow_box_contact
                and direction in ("LEFT", "RIGHT") and not qr17_turn_contact):
            raise ValueError("Correção visual requer rotação limitada junto da caixa.")
        front_start_values = None

        def account_motion():
            nonlocal progress_clock, equivalent_time
            now = monotonic()
            if progress_clock is not None:
                equivalent_time += max(0.0, now - progress_clock) * progress_speed / SPEED
            progress_clock = now

        def report_progress(completed=False):
            if on_progress is None or motion_started is None:
                return True
            if adaptive_front:
                return on_progress(min(duration, equivalent_time) / CELL_MOVE_TIME) is not False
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
                "BOX_APPROACH",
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

            # 前进按速度累计路程；独立超时避免减速后无限行驶。
            deadline_duration = MAX_FORWARD_TIME if adaptive_front else duration
            while True:
                if adaptive_front:
                    account_motion()
                if (adaptive_front and equivalent_time >= duration - 1e-9) or (
                    not adaptive_front and monotonic() - start >= duration
                ):
                    break
                if adaptive_front and monotonic() - start >= deadline_duration:
                    await self.stop()
                    report_progress()
                    self.set_motion_result(TIMEOUT, start)
                    return False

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
                    front_values = self.get_proximity()
                    if front_start_values is None:
                        front_start_values = front_values
                        print("Início do avanço: sensores [0..6]:", front_start_values,
                              "limite frontal:", self.forward_stop_threshold)

                    if self.is_close_to_wall():
                        # Capture the triggering sample before stopping changes the pose/readings.
                        trigger_values = self.get_proximity()
                        trigger_command = self.last_command
                        elapsed = max(0.0, monotonic() - motion_started) if motion_started is not None else 0.0

                        await self.stop()
                        self.latch_wall_stop()

                        self.set_motion_result(
                            OBSTACLE,
                            start
                        )

                        print("Obstáculo frontal.", "Sensores [0..6]:", self.get_proximity(),
                              "Limite frontal:", self.forward_stop_threshold)
                        if len(trigger_values) == SENSOR_COUNT:
                            triggered = [i for i in FRONT_SENSOR_IDS
                                         if trigger_values[i] >= self.forward_stop_threshold]
                            print("Diagnóstico da paragem: sensores ativos [0..6]=", trigger_values,
                                  "índices acima do limite=", triggered,
                                  "central[2]=", trigger_values[2],
                                  "motores antes de parar=", trigger_command,
                                  f"tempo em movimento={elapsed:.2f} s.")
                            if triggered and CENTER_SENSOR_ID not in triggered:
                                print("Limiar atingido apenas na frente oblíqua [1/3]; "
                                      "parede lateral ou aproximação oblíqua possível, não confirmada.")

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
                    rotation_block_reason = None
                    blocked = self.has_rotation_obstacle(
                        direction, allow_box_contact=allow_box_contact,
                        box_visual_correction=box_visual_correction
                    )
                    if qr17_turn_contact:
                        values = self.get_proximity()
                        if (len(values) != SENSOR_COUNT
                                or max(values[i] for i in (0, 4, 5, 6)) >= ROTATE_THRESHOLD
                                or max(values[i] for i in FRONT_SENSOR_IDS) >= QR17_TURN_HARD_THRESHOLD):
                            blocked = True
                            rotation_block_reason = "QR17: limite imediato frontal 5500 ou exterior/traseiro 4500."
                        elif max(values[i] for i in FRONT_SENSOR_IDS) >= QR17_TURN_CONTACT_THRESHOLD:
                            now = monotonic()
                            if rotation_over_limit_since is None:
                                rotation_over_limit_since = now
                            blocked = now - rotation_over_limit_since >= QR17_TURN_CONFIRM_TIME - 1e-9
                            rotation_block_reason = "QR17: contacto frontal >= 5200 persistente durante 0.15 s."
                        else:
                            rotation_over_limit_since = None
                            blocked = False
                    elif qr5_rotation_filter and not allow_box_contact:
                        values = self.get_proximity()
                        # Outer and rear sensors retain immediate protection.
                        hard_block = (len(values) != SENSOR_COUNT
                            or max(values[i] for i in (0, 4, 5, 6)) >= ROTATE_THRESHOLD
                            or values[1] >= QR5_LEFT_FRONT_SWEEP_THRESHOLD
                            or max(values[i] for i in (2, 3)) >= QR5_ROTATE_HARD_THRESHOLD)
                        if hard_block:
                            blocked = True
                            if len(values) != SENSOR_COUNT:
                                rotation_block_reason = "QR5: dados dos sensores incompletos."
                            elif max(values[i] for i in (0, 4, 5, 6)) >= ROTATE_THRESHOLD:
                                rotation_block_reason = (
                                    f"QR5: proteção exterior/traseira imediata, limite={ROTATE_THRESHOLD}."
                                )
                            elif values[1] >= QR5_LEFT_FRONT_SWEEP_THRESHOLD:
                                rotation_block_reason = (
                                    f"QR5: proteção esquerda frontal, sensor[1]={values[1]}, "
                                    f"limite={QR5_LEFT_FRONT_SWEEP_THRESHOLD}."
                                )
                            else:
                                sensor_id = max((2, 3), key=lambda i: values[i])
                                rotation_block_reason = (
                                    f"QR5: proteção frontal imediata, sensor[{sensor_id}]={values[sensor_id]}, "
                                    f"limite={QR5_ROTATE_HARD_THRESHOLD}."
                                )
                        elif max(values[i] for i in (2, 3)) >= ROTATE_THRESHOLD:
                            now = monotonic()
                            if rotation_over_limit_since is None:
                                rotation_over_limit_since = now
                                print("QR5: excesso frontal ligeiro; a confirmar durante 0.10 s.")
                            blocked = now - rotation_over_limit_since >= QR5_ROTATE_CONFIRM_TIME - 1e-9
                            if blocked:
                                rotation_block_reason = (
                                    f"QR5: excesso frontal persistente, limite={ROTATE_THRESHOLD}, "
                                    f"duração mínima={QR5_ROTATE_CONFIRM_TIME:.2f} s."
                                )
                        else:
                            rotation_over_limit_since = None
                            blocked = False

                    if blocked:

                        await self.stop()

                        self.set_motion_result(
                            BLOCKED,
                            start
                        )

                        if rotation_block_reason:
                            print(rotation_block_reason)
                        print("Rotação bloqueada durante o movimento.",
                              "Sensores [0..6]:", self.get_proximity(),
                              "Limite base:", ROTATE_THRESHOLD)

                        return False

                elif mode == "BOX_APPROACH":
                    if self.has_push_obstacle():
                        self.set_motion_result(BLOCKED, start)
                        return False
                    if self.has_box_contact():
                        self.set_motion_result(COMPLETED, start)
                        return True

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

                command_left, command_right = left, right
                if adaptive_front:
                    target_speed = min(left, self.calculate_forward_speed())
                    if target_speed <= 0:
                        await self.stop()
                        result = OBSTACLE if self.is_close_to_wall() else BLOCKED
                        if result == OBSTACLE:
                            self.latch_wall_stop()
                        self.set_motion_result(result, start)
                        return False
                    command_left = command_right = self.select_forward_speed(target_speed)
                # 转向、后退、推箱子保持原来的定时速度；普通前进可用键盘微调方向。
                if mode == "FRONT":
                    success = await self.move(
                        *self.apply_steer(command_left, command_right)
                    )
                else:
                    success = await self.move(
                        command_left,
                        command_right
                    )

                if not success:

                    self.set_motion_result(
                        CANCELLED,
                        start
                    )

                    return False

                if mode == "ROTATE":
                    self.rotation_started = True

                if adaptive_front:
                    self.current_speed = command_left

                if motion_started is None:
                    motion_started = monotonic()
                    # 短退/转向也必须从指令发送完成后计时，不能扣掉通信耗时。
                    start = motion_started

                if adaptive_front:
                    account_motion()
                    progress_speed = command_left

                self.notify_update(on_update)

                remaining = deadline_duration - (monotonic() - start)
                if adaptive_front:
                    remaining = min(remaining, max(0.0, duration - equivalent_time)
                                    * SPEED / progress_speed)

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
        on_update=None,
        duration=TURN_RETREAT_TIME,
        max_attempts=MAX_TURN_RETREATS
    ):

        try:

            for attempt in range(
                max_attempts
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
                    f"{max_attempts}"
                )

                # 保守记录位置可能发生变化
                self.rotation_retreated = True

                success = await self.timed_move(
                    client,
                    -TURN_RETREAT_SPEED,
                    -TURN_RETREAT_SPEED,
                    duration,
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
        on_update=None,
        retreat_duration=TURN_RETREAT_TIME,
        pre_turn_retreat=0.0,
        retreat_attempts=MAX_TURN_RETREATS,
        turn_90_time=None,
        short_pre_turn_retreat=0.0,
        allow_box_contact=False,
        qr5_rotation_filter=False
    ):

        self.rotation_retreated = False
        self.rotation_started = False

        if qr5_rotation_filter and (direction != "RIGHT" or angle != 90 or allow_box_contact):
            raise ValueError("Filtro QR5 permitido apenas na rotação de 90 graus à direita.")

        if allow_box_contact and (
                not ((direction == "RIGHT" and angle == 90)
                     or (direction in ("LEFT", "RIGHT") and 0 < angle <= 5))
                or pre_turn_retreat > 0 or short_pre_turn_retreat > 0):
            raise ValueError("Contacto da caixa: apenas QR17 ou correção visual até 5 graus.")

        calibrated_turn_time = TURN_90_TIME if turn_90_time is None else turn_90_time
        if not isfinite(short_pre_turn_retreat) or not 0 <= short_pre_turn_retreat <= MAX_MOVE_TIME:
            raise ValueError("Tempo de recuo inválido.")
        if not isfinite(calibrated_turn_time) or not 0 < calibrated_turn_time <= MAX_MOVE_TIME:
            raise ValueError("Tempo de rotação inválido.")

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

            # QR17: one bounded preparation pulse; do not inherit QR5 retries.
            if short_pre_turn_retreat > 0:
                print(f"Recuo único antes de rodar: {short_pre_turn_retreat:.2f} segundos.")
                self.rotation_retreated = True
                success = await self.timed_move(
                    client, -TURN_RETREAT_SPEED, -TURN_RETREAT_SPEED,
                    short_pre_turn_retreat, mode="REAR", cancelled=cancelled,
                    on_update=on_update
                )
                if not success:
                    return False
                print("Sensores após recuo único [0..6]:", self.get_proximity())

            # 指定位置先短退，再按传感器做有上限的补退。
            elif pre_turn_retreat > 0:
                print(f"Recuo curto antes de rodar: {pre_turn_retreat:.2f} segundos.")
                self.rotation_retreated = True
                success = await self.timed_move(
                    client, -TURN_RETREAT_SPEED, -TURN_RETREAT_SPEED,
                    pre_turn_retreat, mode="REAR", cancelled=cancelled,
                    on_update=on_update
                )
                if not success:
                    return False

                print("Sensores após recuo curto [0..6]:", self.get_proximity())
                # 短退后只做有限的小幅补退，避免一次退得过远。
                for attempt in range(QR5_TURN_RETREAT_EXTRA_ATTEMPTS):
                    if not self.sensors_available():
                        self.set_motion_result(SENSOR_ERROR)
                        return False
                    # 中央距离够用时，前方斜向传感器仍可能阻止转向。
                    # 后方障碍由 REAR 运动保护处理，不以继续后退解除。
                    proximity = self.get_proximity()
                    needs_extra = (
                        self.needs_turn_retreat()
                        or max(proximity[:5]) >= ROTATE_THRESHOLD
                        or max(proximity[1], proximity[3]) >= QR5_PRETURN_SIDE_THRESHOLD
                    )
                    print(f"QR5 clearance check {attempt + 1}: "
                          f"needs_extra={needs_extra}, sensors={self.get_proximity()}, "
                          f"side_limit={QR5_PRETURN_SIDE_THRESHOLD}")
                    if not needs_extra:
                        break
                    print(
                        f"Ajuste curto de recuo: {attempt + 1}/"
                        f"{QR5_TURN_RETREAT_EXTRA_ATTEMPTS}, "
                        f"{QR5_TURN_RETREAT_EXTRA_STEP:.2f} segundos."
                    )
                    success = await self.timed_move(
                        client, -TURN_RETREAT_SPEED, -TURN_RETREAT_SPEED,
                        QR5_TURN_RETREAT_EXTRA_STEP, mode="REAR",
                        cancelled=cancelled, on_update=on_update
                    )
                    if not success:
                        return False
                    print("Sensores após ajuste [0..6]:", self.get_proximity())

            # 大角度旋转前检查保护距离
            elif angle >= 45 and retreat_attempts > 0 and not allow_box_contact:

                if self.needs_turn_retreat():

                    print(
                        "Obstáculo próximo. "
                        "A preparar a rotação."
                    )

                    success = await self.retreat_for_turn(
                        client,
                        cancelled=cancelled,
                        on_update=on_update,
                        duration=retreat_duration,
                        max_attempts=retreat_attempts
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

            if pre_turn_retreat > 0:
                proximity = self.get_proximity()
                if max(proximity[1], proximity[3]) >= QR5_PRETURN_SIDE_THRESHOLD:
                    self.set_motion_result(BLOCKED)
                    print("QR5: margem lateral insuficiente após recuo limitado.",
                          "Sensores [0..6]:", proximity,
                          "Limite lateral:", QR5_PRETURN_SIDE_THRESHOLD)
                    return False

            box_visual_correction = allow_box_contact and 0 < angle <= 5
            if self.has_rotation_obstacle(direction, allow_box_contact=allow_box_contact,
                                          box_visual_correction=box_visual_correction):

                self.set_motion_result(BLOCKED)

                print("Rotação bloqueada antes do movimento.",
                      "Sensores [0..6]:", self.get_proximity(),
                      "Limite:", ROTATE_THRESHOLD)

                return False

            if (
                angle >= 45
                and retreat_attempts > 0
                and not allow_box_contact
                and self.needs_turn_retreat()
            ):

                self.set_motion_result(BLOCKED)

                print(
                    "Distância frontal insuficiente.",
                    "Sensores [0..6]:", self.get_proximity(),
                    "Limite:", TURN_CLEARANCE_THRESHOLD
                )

                return False

            # 保留实际测试的旋转时间
            duration = calibrated_turn_time * angle / 90
            if allow_box_contact:
                contact_limit = BOX_ALIGN_CONTACT_THRESHOLD if box_visual_correction else QR17_BOX_CONTACT_THRESHOLD
                print("QR17/BOX_left: contacto frontal limitado com a caixa permitido; "
                      f"limite frontal inicial={contact_limit}, "
                      f"laterais/traseiros={ROTATE_THRESHOLD}. Confirmar BOX_left após rodar.")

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
                qr5_rotation_filter=qr5_rotation_filter,
                qr17_turn_contact=(allow_box_contact and direction == "RIGHT" and angle == 90),
                box_visual_correction=box_visual_correction,
                allow_box_contact=allow_box_contact,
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
            print("Sensores completos após rotação [0..6]:", self.get_proximity())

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
        duration=BOX_APPROACH_STEP_TIME,
        cancelled=None,
        on_update=None
    ):

        # Called only after visual confirmation. A fixed short pulse bridges
        # the ordinary wall-stop threshold and the box-contact threshold.
        if not isfinite(duration) or not 0 < duration <= BOX_APPROACH_STEP_TIME:
            raise ValueError(f"Aproximação da caixa limitada a {BOX_APPROACH_STEP_TIME:.2f} segundos.")
        return await self.timed_move(
            client,
            SLOW_SPEED,
            SLOW_SPEED,
            duration,
            mode="BOX_APPROACH",
            cancelled=cancelled,
            on_update=on_update
        )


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
