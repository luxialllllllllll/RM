from time import monotonic
import traceback

from tdmclient import ClientAsync

from maze import (
    START,
    EXIT,
    BOX,
    BOX_FINAL,
    ROBOT_AFTER_PUSH,
    QR_STOP_POSITIONS,
    NORMAL_QRS,
    INITIAL_HEADING
)

from robot import (
    Robot,
    OBSTACLE,
    COMPLETED,
    CANCELLED,
    BLOCKED,
    TIMEOUT,
    PUSH_TIME
)

from camara import Camera
from fog_map import FogMap
from exploration import Exploration
from navigation import Navigation
from path_planner import PathPlanner
from puzzle import Puzzle
from ui import GameUI

from clues import (
    get_clue,
    get_direction,
    get_turn_instruction
)


# ==========================
# 系统配置
# ==========================

LOOP_INTERVAL = 0.05

STOP_TIME = 0.3

# 二维码扫描参数

SCAN_TIMEOUT = 8.0
SCAN_INTERVAL = 0.2
QR_CONFIRMATIONS = 2

# 停车后等待摄像头对焦

QR_FOCUS_WAIT = 1.0

# 不额外限制二维码面积
# 通过红外传感器判断扫描距离

QR_SCAN_AREA_RATIO = 0.0

MAX_FORWARD_TIME = 15.0
MAX_FORWARD_ATTEMPTS = 3

MAX_TURN_ATTEMPTS = 4
MAX_QR_VISITS = 4
MAX_EXPLORATION_STEPS = 150

MAX_PUZZLE_ATTEMPTS = 2

BOX_ALIGNMENT_ERROR = 0.08

AFTER_PUSH_RETREAT_TIME = 0.5

EXIT_FORWARD_TIME = 2.0

# 使用计时方式模拟机关触发

SIMULATE_MECHANISM = True

# 使用计时方式模拟驶出出口

SIMULATE_EXIT = True


# ==========================
# 机关二维码顺序
# ==========================

PUZZLE_SEQUENCE = (
    "QR13",
    "BOX_right",
    "QR16",
    "QR14",
    "QR17",
    "BOX_left"
)


# ==========================
# 机关任务转向
# ==========================

PUZZLE_TURNS = {
    "QR13": "LEFT",
    "BOX_right": "LEFT",
    "QR16": "RIGHT",
    "QR14": "RIGHT",
    "QR17": "RIGHT"
}


# ==========================
# 机关任务状态
# ==========================

PUZZLE_STATES = {
    "BOX_right": "FIND_BOX",
    "QR16": "BYPASS_QR16",
    "QR14": "BYPASS_QR14",
    "QR17": "BYPASS_QR17",
    "BOX_left": "SEEK_LEFT"
}


# ==========================
# 游戏控制器
# ==========================

class ThymioGame:

    def __init__(self, client, node):

        self.client = client
        self.robot = Robot(node)

        self.camera = None
        self.ui = None

        # 初始化地图

        self.fog_map = FogMap()

        # 初始化自主探索

        self.exploration = Exploration(
            self.fog_map
        )

        # 初始化导航

        self.navigation = Navigation(
            heading=INITIAL_HEADING
        )

        # 初始化路径规划

        self.path_planner = PathPlanner(
            self.fog_map
        )

        # 初始化机关任务

        self.puzzle = Puzzle()

        # 游戏状态

        self.state = "INITIALIZING"

        self.running = True
        self.finished = False
        self.error = False
        self.error_message = None

        # 摄像头状态

        self.frame = None
        self.detection = None

        # 二维码记录

        self.last_detection_id = None
        self.qr_visits = {}
        self.expected_qr = None

        # 路径记录

        self.planned_path = []
        self.stop_reason = None

        # 探索状态

        self.exploration_steps = 0
        self.no_qr_attempts = 0
        self.first_qr_found = False

        # 初始直线通道状态

        self.initial_straight = True

        # 重新定位状态

        self.relocalizing = False

        # 机关任务状态

        self.puzzle_index = 0
        self.puzzle_active = False
        self.puzzle_attempts = 0

        self.push_started = False
        self.push_finished = False

        # 出口任务状态

        self.exit_search_started = False
        self.exit_attempts = 0
        self.exit_simulated = False


    # ==========================
    # 初始化系统
    # ==========================

    async def initialize(self):

        print("A inicializar sistema...")

        await self.robot.stop()
        await self.robot.init_sensors()

        if not self.robot.sensors_available():

            raise RuntimeError(
                "Sensores de proximidade indisponíveis."
            )

        self.camera = Camera()
        self.ui = GameUI()

        # 使用实体机器人模式
        # 不进行自动校准

        self.fog_map.enable_physical_mode()

        self.update_camera()

        if self.frame is None:

            raise RuntimeError(
                "Não foi possível obter imagem da câmara."
            )

        self.state = "EXPLORING"

        print("Sistema inicializado.")
        print("Modo autónomo ativado.")
        print("Mapa lógico inicializado.")
        print("A iniciar exploração.")

        self.render()


    # ==========================
    # 检查窗口事件
    # ==========================

    def handle_events(self):

        if not self.running:
            return False

        if self.ui is None:
            return True

        if not self.ui.handle_events():

            self.running = False

            return False

        return True


    # ==========================
    # 检查运动是否取消
    # ==========================

    def cancelled(self):

        if not self.handle_events():
            return True

        if self.error:
            return True

        if self.ui is not None:

            if self.ui.is_paused():
                return True

        return False


    # ==========================
    # 更新摄像头
    # ==========================

    def update_camera(self):

        if self.camera is None:
            return None

        self.frame = self.camera.read()

        return self.frame


    # ==========================
    # 获取二维码面积
    # ==========================

    def get_qr_area(self, detection):

        if detection is None:
            return 0.0

        return float(
            detection.get("area_ratio", 0.0)
        )


    # ==========================
    # 检查二维码是否合法
    # ==========================

    def is_valid_qr(self, qr_id):

        return (
            qr_id in QR_STOP_POSITIONS
            or qr_id in (
                "BOX_left",
                "BOX_right"
            )
        )


    # ==========================
    # 更新目标二维码
    # ==========================

    def set_expected_qr(self, qr_id):

        self.expected_qr = qr_id

        if self.ui is not None:

            self.ui.set_expected_qr(qr_id)


    # ==========================
    # 更新游戏界面
    # ==========================

    def render(self):

        if self.ui is None:
            return

        frame = self.frame

        # 只显示停车时识别到的二维码

        if (
            frame is not None
            and self.detection is not None
        ):

            frame = self.camera.draw_detection(
                frame.copy(),
                self.detection
            )

        push_elapsed = None

        if self.push_started:

            push_elapsed = self.robot.push_elapsed

        self.ui.render(
            frame=frame,
            fog_map=self.fog_map,
            state=self.state,
            has_key=self.fog_map.has_key,
            exploration=self.exploration,
            puzzle=self.puzzle,
            heading=self.navigation.get_heading(),
            push_elapsed=push_elapsed,
            expected_qr=self.expected_qr
        )


    # ==========================
    # 运动过程中的界面更新
    # ==========================
    def motion_update(self, *args, **kwargs):

        # 移动期间不识别二维码

        self.detection = None

        now = monotonic()

        # 限制界面刷新频率
        # 不影响底层传感器检测

        last_update = getattr(
            self,
            "_last_motion_render",
            0.0
        )

        if now - last_update >= 0.15:

            self._last_motion_render = now

            self.render()


    # ==========================
    # 显示游戏事件
    # ==========================

    def show_event(self, event):

        if self.ui is not None:

            self.ui.show_event(event)

        self.render()


    # ==========================
    # 清除旧的规划路径
    # ==========================

    def clear_path(self):

        self.planned_path = []

        self.fog_map.clear_planned_path()


    # ==========================
    # 停止并报告错误
    # ==========================

    async def fail(self, message):

        await self.robot.stop()

        self.state = "ERROR"
        self.error = True
        self.error_message = str(message)

        print(f"Erro: {message}")

        if self.ui is not None:

            self.ui.set_message(message)

            self.ui.show_popup(
                "Erro",
                message,
                duration=10.0,
                color=(255, 85, 100)
            )

        self.render()


    # ==========================
    # 停止并报告路径阻塞
    # ==========================

    async def block(self, message):

        await self.robot.stop()

        self.clear_path()

        self.state = "BLOCKED"
        self.error = True
        self.error_message = str(message)

        print(message)

        if self.ui is not None:

            self.ui.set_message(message)
            self.ui.show_event("BLOCKED")

        self.render()


    # ==========================
    # 处理运动失败
    # ==========================

    async def motion_failed(self, message):

        await self.robot.stop()

        self.clear_path()

        if not self.running:
            return False

        if self.ui is not None and self.ui.is_paused():

            self.navigation.invalidate_position(
                self.fog_map,
                source="INTERRUPTED"
            )

            await self.fail(
                "Movimento interrompido. "
                "É necessário reiniciar a missão."
            )

            return False

        await self.block(message)

        return False


    # ==========================
    # 更新路径规划
    # ==========================

    def update_path(self):

        if not self.navigation.can_navigate():

            self.clear_path()

            return []

        path = self.exploration.plan_next_action()

        self.planned_path = (
            list(path) if path else []
        )

        self.fog_map.set_planned_path(
            self.planned_path
        )

        if self.planned_path:

            print(
                f"Caminho planeado: "
                f"{self.planned_path}"
            )

            print(
                f"Passos: "
                f"{len(self.planned_path) - 1}"
            )

        else:

            print("Sem caminho conhecido.")

        self.render()

        return self.planned_path


    # ==========================
    # 获取路径的下一步方向
    # ==========================

    def get_path_direction(self, path):

        if not path or len(path) < 2:
            return None

        current = self.fog_map.robot_position

        if path[0] != current:
            return None

        target = path[1]

        return self.navigation.get_desired_heading(
            current,
            target
        )


    # ==========================
    # 等待摄像头稳定及对焦
    # ==========================

    async def wait_camera_focus(self):

        print(
            "A aguardar estabilização "
            "e focagem da imagem..."
        )

        start = monotonic()

        while monotonic() - start < QR_FOCUS_WAIT:

            if self.cancelled():
                return False

            if not self.robot.sensors_available():
                return False

            await self.robot.stop()

            self.update_camera()
            self.render()

            await self.client.sleep(
                LOOP_INTERVAL
            )

        return True


    # ==========================
    # 停车后扫描二维码
    # ==========================

    async def scan_near_qr(
        self,
        timeout=SCAN_TIMEOUT,
        expected=None
    ):

        await self.robot.stop()

        # 检查扫码参数

        if timeout <= 0:

            raise ValueError(
                "Tempo de leitura inválido."
            )

        if expected is not None:

            if not self.is_valid_qr(expected):

                raise ValueError(
                    f"Código desconhecido: {expected}"
                )

        # 检查传感器

        if not self.robot.sensors_available():

            print(
                "Sensores indisponíveis "
                "durante a leitura."
            )

            return None

        # 保留近距离扫码限制

        if not self.robot.is_close_to_wall():

            print(
                "Distância insuficiente "
                "para leitura do código QR."
            )

            return None

        self.state = "SCANNING"
        self.detection = None

        # 清除上一次扫码确认记录

        self.camera.reset_confirmation()

        print("Robô parado.")

        if expected is not None:

            print(
                f"Código esperado: {expected}"
            )

        # 等待摄像头稳定

        try:

            success = await self.wait_camera_focus()

            if not success:
                return None

            # 记录等待对焦结束时的画面编号
            # 只识别之后接收到的新画面

            initial_frame_id = (
                self.camera.get_frame_id()
            )

            last_processed_frame_id = (
                initial_frame_id
            )

            start = monotonic()

            processed_frames = 0
            detected_frames = 0

            print("A procurar código QR...")

            print(
                f"Tempo de leitura: "
                f"{timeout:.1f} segundos."
            )

            while monotonic() - start < timeout:

                # 检查退出和暂停操作

                if self.cancelled():
                    return None

                # 扫描过程中始终保持停车

                await self.robot.stop()

                if not self.robot.sensors_available():

                    print(
                        "Sensores indisponíveis."
                    )

                    return None

                # 防止机器人离开有效扫码区域

                if not self.robot.is_close_to_wall():

                    print(
                        "Condição de proximidade perdida."
                    )

                    return None

                # 获取最新画面和画面编号

                frame, frame_id = (
                    self.camera.read_with_id()
                )

                if frame is None or frame_id is None:

                    self.detection = None

                    self.render()

                    await self.client.sleep(
                        SCAN_INTERVAL
                    )

                    continue

                self.frame = frame

                # 不重复识别同一张画面

                if frame_id <= last_processed_frame_id:

                    self.render()

                    await self.client.sleep(
                        SCAN_INTERVAL
                    )

                    continue

                last_processed_frame_id = frame_id

                processed_frames += 1

                # 调用新版摄像头增强识别
                # 机关阶段直接过滤指定二维码

                detection = self.camera.detect_qr(
                    frame,
                    expected=expected,
                    min_area_ratio=QR_SCAN_AREA_RATIO
                )

                # 图像处理完成后再次检查取消操作

                if self.cancelled():
                    return None

                if (
                    not self.robot.sensors_available()
                    or not self.robot.is_close_to_wall()
                ):

                    return None

                # 检查识别结果

                if detection is not None:

                    qr_id = detection.get("id")

                    valid = self.is_valid_qr(qr_id)

                    if expected is not None:

                        valid = (
                            valid
                            and qr_id == expected
                        )

                    if not valid:

                        detection = None

                self.detection = detection

                # 实时更新界面

                self.render()

                if detection is not None:

                    detected_frames += 1

                # 使用摄像头模块确认不同画面
                # 避免同一帧被重复计算

                confirmed = (
                    self.camera.confirm_detection(
                        detection,
                        frame_id=frame_id,
                        required=QR_CONFIRMATIONS
                    )
                )

                if detection is not None:

                    print(
                        f"QR detetado: "
                        f"{detection['id']}"
                    )

                    print(
                        f"Confirmações: "
                        f"{self.camera.get_confirmation_count()}"
                        f"/{QR_CONFIRMATIONS}"
                    )

                if confirmed is not None:

                    self.detection = confirmed

                    print("============================")

                    print(
                        f"Código QR confirmado: "
                        f"{confirmed['id']}"
                    )

                    print(
                        f"Método de leitura: "
                        f"{confirmed.get('method', '-')}"
                    )

                    print(
                        f"Área relativa: "
                        f"{self.get_qr_area(confirmed):.1%}"
                    )

                    print(
                        f"Nitidez: "
                        f"{self.camera.get_sharpness(frame):.1f}"
                    )

                    print(
                        f"Imagens processadas: "
                        f"{processed_frames}"
                    )

                    print("============================")

                    self.render()

                    return confirmed

                await self.client.sleep(
                    SCAN_INTERVAL
                )

            # 扫描超时诊断信息

            print("============================")
            print("Nenhum código QR confirmado.")

            print(
                f"Imagens processadas: "
                f"{processed_frames}"
            )

            print(
                f"Imagens com QR válido: "
                f"{detected_frames}"
            )

            frame = self.camera.read()

            if frame is not None:

                sharpness = (
                    self.camera.get_sharpness(frame)
                )

                print(
                    f"Índice de nitidez: "
                    f"{sharpness:.1f}"
                )

            else:

                print(
                    "Imagem da câmara indisponível."
                )

            print("============================")

            self.detection = None

            self.render()

            return None

        finally:

            # 无论识别成功、失败还是取消
            # 都保证机器人保持停车

            await self.robot.stop()


    # ==========================
    # 登记二维码访问次数
    # ==========================

    def register_qr_visit(self, qr_id):

        self.qr_visits[qr_id] = (
            self.qr_visits.get(qr_id, 0) + 1
        )

        return self.qr_visits[qr_id]


    # ==========================
    # 更新二维码定位
    # ==========================

    async def localize_from_qr(self, qr_id):

        await self.robot.stop()

        if (
            self.fog_map.box_moved
            and qr_id in ("BOX_left", "BOX_right")
        ):

            return False

        initial_corridor = (
            not self.first_qr_found
            and self.initial_straight
            and qr_id == "QR4"
        )

        success = self.fog_map.process_qr(
            qr_id
        )

        if not success:

            print(
                f"Não foi possível processar {qr_id}."
            )

            return False

        success = self.navigation.sync_from_qr(
            self.fog_map,
            qr_id
        )

        if not success:

            print(
                f"Localização não confirmada: {qr_id}"
            )

            return False

        # 首次直行到达QR4后补全入口通道

        if initial_corridor:

            reveal_corridor = getattr(
                self.fog_map,
                "reveal_start_corridor",
                None
            )

            if callable(reveal_corridor):

                reveal_corridor()

        self.last_detection_id = qr_id

        self.first_qr_found = True
        self.initial_straight = False
        self.relocalizing = False
        self.no_qr_attempts = 0

        self.clear_path()

        print(
            f"Posição lógica confirmada: "
            f"{self.fog_map.robot_position}"
        )

        print(
            f"Direção: "
            f"{self.navigation.get_heading()}"
        )

        self.render()

        return True


    # ==========================
    # 同步转向后的定位状态
    # ==========================

    def update_after_turn(self):

        if not self.navigation.can_navigate():

            self.relocalizing = True

            self.clear_path()

            print(
                "Posição não confirmada. "
                "A procurar nova referência."
            )


    # ==========================
    # 执行90度转向
    # ==========================

    async def turn(self, direction):

        await self.robot.stop()

        self.initial_straight = False

        self.state = "TURNING"
        self.detection = None

        print(f"Rotação: {direction}")

        success = await self.navigation.execute_turn(
            self.client,
            self.robot,
            self.fog_map,
            direction,
            cancelled=self.cancelled,
            on_update=self.motion_update
        )

        if not success:

            return await self.motion_failed(
                "Não foi possível concluir a rotação."
            )

        self.update_after_turn()
        self.update_camera()
        self.render()

        return True


    # ==========================
    # 执行180度转向
    # ==========================

    async def turn_around(self):

        await self.robot.stop()

        self.initial_straight = False

        self.state = "TURNING"
        self.detection = None

        success = await self.navigation.execute_uturn(
            self.client,
            self.robot,
            self.fog_map,
            cancelled=self.cancelled,
            on_update=self.motion_update
        )

        if not success:

            return await self.motion_failed(
                "Não foi possível inverter a direção."
            )

        self.update_after_turn()
        self.update_camera()
        self.render()

        return True


    # ==========================
    # 转向指定绝对方向
    # ==========================

    async def face_direction(self, direction):

        await self.robot.stop()

        self.initial_straight = False

        self.state = "TURNING"
        self.detection = None

        success = await self.navigation.face_direction(
            self.client,
            self.robot,
            self.fog_map,
            direction,
            cancelled=self.cancelled,
            on_update=self.motion_update
        )

        if not success:

            return await self.motion_failed(
                "Não foi possível orientar o robô."
            )

        self.update_after_turn()
        self.update_camera()
        self.render()

        return True


    # ==========================
    # 持续前进直到接近墙面
    # ==========================

    async def advance_to_obstacle(self):

        self.state = "MOVING"

        self.detection = None
        self.stop_reason = None

        if not self.navigation.heading_valid:

            await self.robot.stop()

            return BLOCKED

        for attempt in range(
            MAX_FORWARD_ATTEMPTS
        ):

            if self.cancelled():

                await self.robot.stop()

                return CANCELLED

            if not self.robot.sensors_available():

                await self.robot.stop()

                return BLOCKED

            if self.robot.is_close_to_wall():

                await self.robot.stop()

                self.stop_reason = OBSTACLE

                return OBSTACLE

            print(
                f"A avançar: tentativa {attempt + 1}"
            )

            result = (
                await self.navigation.advance_until_obstacle(
                    self.client,
                    self.robot,
                    self.fog_map,
                    cancelled=self.cancelled,
                    on_update=self.motion_update,
                    max_duration=MAX_FORWARD_TIME
                )
            )

            self.stop_reason = result

            await self.robot.stop()

            self.update_camera()
            self.render()

            if result == OBSTACLE:

                print(
                    "Obstáculo frontal detetado."
                )

                return OBSTACLE

            if result == CANCELLED:

                return CANCELLED

            if result == TIMEOUT:

                print(
                    "Limite de movimento atingido."
                )

                continue

            if result == BLOCKED:

                print("Movimento bloqueado.")

                return BLOCKED

            return result

        return TIMEOUT


    # ==========================
    # 寻找可通行方向
    # ==========================

    async def find_free_direction(
        self,
        preferred=None
    ):

        await self.robot.stop()

        self.state = "TURNING"

        if not self.robot.sensors_available():
            return False

        if not self.navigation.heading_valid:

            await self.block(
                "Orientação desconhecida."
            )

            return False

        print(
            "A procurar passagem livre..."
        )

        # 优先使用规划方向或二维码线索

        if preferred is not None:

            success = await self.face_direction(
                preferred
            )

            if not success:
                return False

            if (
                self.robot.sensors_available()
                and not self.robot.has_obstacle()
            ):

                return True

        # 执行有限次数的局部探索

        for attempt in range(
            MAX_TURN_ATTEMPTS
        ):

            if self.cancelled():
                return False

            if not self.robot.sensors_available():
                return False

            print(
                f"Tentativa de rotação: "
                f"{attempt + 1}"
            )

            success = await self.turn(
                "RIGHT"
            )

            if not success:
                return False

            if (
                self.robot.sensors_available()
                and not self.robot.has_obstacle()
            ):

                print(
                    "Passagem livre encontrada."
                )

                return True

        await self.block(
            "Não foi encontrada uma passagem livre."
        )

        return False


    # ==========================
    # 根据A*执行已知路径
    # ==========================

    async def execute_planned_path(self, path):

        if not path or len(path) < 2:
            return False

        if not self.navigation.can_navigate():

            self.clear_path()

            self.relocalizing = True

            self.state = "RELOCALIZING"

            return False

        current = tuple(
            self.fog_map.robot_position
        )

        path = [
            tuple(position)
            for position in path
        ]

        if current not in path:

            self.clear_path()

            return False

        index = path.index(current)

        remaining = list(path[index:])

        if len(remaining) < 2:

            return False

        # 获取连续同方向的路径

        segment = self.navigation.get_straight_segment(
            self.fog_map,
            remaining
        )

        if len(segment) < 2:

            self.clear_path()

            self.state = "REPLANNING"

            return False

        # 检查连续路径是否可通行

        for target in segment[1:]:

            if not self.path_planner.is_walkable(target):

                self.clear_path()

                self.state = "REPLANNING"

                return False

        self.planned_path = remaining.copy()

        self.fog_map.set_planned_path(
            remaining
        )

        self.state = "MOVING"

        self.render()

        print(
            f"Segmento contínuo: {segment}"
        )

        print(
            f"Número de células: {len(segment) - 1}"
        )

        # 连续执行多个格子
        # 不在每个格子之间停车

        success = await self.navigation.execute_segment(
            self.client,
            self.robot,
            self.fog_map,
            segment,
            cancelled=self.cancelled,
            on_update=self.motion_update
        )

        if success:

            moved = (
                self.navigation.get_last_segment_steps()
            )

            position = tuple(
                self.fog_map.robot_position
            )

            if (
                moved <= 0
                or moved >= len(remaining)
                or position != remaining[moved]
            ):

                self.navigation.invalidate_position(
                    self.fog_map,
                    source="SEGMENT_POSITION_MISMATCH"
                )

                self.clear_path()

                self.relocalizing = True

                self.state = "RELOCALIZING"

                return False

            # 更新剩余路径

            self.planned_path = remaining[moved:]

            self.fog_map.set_planned_path(
                self.planned_path
            )

            print(
                f"Células percorridas: {moved}"
            )

            print(
                f"Posição estimada: {position}"
            )

            print(
                f"Caminho restante: {self.planned_path}"
            )

            # 达到估计定位上限后重新定位

            if self.navigation.needs_relocalization():

                self.clear_path()

                self.relocalizing = True

                self.state = "RELOCALIZING"

                print(
                    "Limite de navegação estimada atingido."
                )

        else:

            self.clear_path()

            self.stop_reason = (
                self.navigation.get_last_result()
            )

            # 连续移动中途遇到障碍物

            if self.stop_reason == OBSTACLE:

                self.relocalizing = True

                self.state = "RELOCALIZING"

                print(
                    "Obstáculo encontrado durante o percurso."
                )

            elif self.navigation.needs_relocalization():

                self.relocalizing = True

                self.state = "RELOCALIZING"

            else:

                self.state = "REPLANNING"

            print(
                "Caminho interrompido. "
                "A preparar nova navegação."
            )

        self.update_camera()

        self.render()

        return success

    # ==========================
    # 沿当前方向寻找二维码
    # ==========================

    async def recover_navigation(self):

        await self.robot.stop()

        self.clear_path()

        if self.cancelled():
            return False

        if not self.robot.sensors_available():

            await self.block(
                "Sensores indisponíveis."
            )

            return False

        if not self.navigation.heading_valid:

            await self.block(
                "Orientação desconhecida."
            )

            return False

        self.relocalizing = True
        self.state = "RELOCALIZING"

        print(
            "A procurar um código QR "
            "para recuperar a localização."
        )

        result = await self.advance_to_obstacle()

        if result == OBSTACLE:

            await self.robot.stop_and_wait(
                self.client
            )

            print(
                "A aguardar leitura do código QR."
            )

            return True

        if result == CANCELLED:
            return False

        if result in (BLOCKED, TIMEOUT):

            self.no_qr_attempts += 1

            if self.no_qr_attempts >= MAX_TURN_ATTEMPTS:

                await self.block(
                    "Não foi possível recuperar "
                    "a localização."
                )

                return False

            return await self.find_free_direction()

        return False


    # ==========================
    # 处理普通探索二维码
    # ==========================

    async def process_normal_qr(self, qr_id):

        await self.robot.stop()

        already_scanned = (
            self.fog_map.is_qr_scanned(qr_id)
        )

        previous_regions = set(
            self.fog_map.unlocked_regions
        )

        success = await self.localize_from_qr(
            qr_id
        )

        if not success:
            return False

        visits = self.register_qr_visit(
            qr_id
        )

        if visits > MAX_QR_VISITS:

            await self.block(
                f"Limite de visitas: {qr_id}"
            )

            return False

        new_regions = (
            self.fog_map.unlocked_regions
            - previous_regions
        )

        print("============================")

        print(f"QR identificado: {qr_id}")

        print(
            f"Posição confirmada: "
            f"{self.fog_map.robot_position}"
        )

        if already_scanned:

            print("QR anteriormente visitado.")

        elif new_regions:

            print(
                f"Novas regiões: "
                f"{sorted(new_regions)}"
            )

        print(
            f"Regiões conhecidas: "
            f"{sorted(self.fog_map.unlocked_regions)}"
        )

        print("============================")

        self.exploration.current_frontier = None

        self.no_qr_attempts = 0
        self.state = "EXPLORING"

        self.ui.show_clue(qr_id)

        self.render()

        # 重新计算已知地图中的路径

        path = self.update_path()

        if path and len(path) > 1:

            print("Novo caminho calculado.")

            preferred = self.get_path_direction(
                path
            )

            if preferred is not None:

                success = await self.face_direction(
                    preferred
                )

                if not success:
                    return False

                if self.robot.has_obstacle():

                    self.clear_path()

                    print(
                        "Direção planeada bloqueada. "
                        "A procurar alternativa."
                    )

                    success = (
                        await self.find_free_direction()
                    )

                    if not success:
                        return False

                if not self.navigation.can_navigate():

                    self.clear_path()

                    self.relocalizing = True
                    self.state = "RELOCALIZING"

                    self.detection = None

                    self.render()

                    return True

            self.detection = None
            self.state = "EXPLORING"

            self.render()

            return True

        # 没有已知路径时使用方向线索

        preferred = get_direction(qr_id)

        if visits >= 3:

            preferred = None

        success = await self.find_free_direction(
            preferred=preferred
        )

        if not success:
            return False

        self.state = (
            "RELOCALIZING"
            if self.relocalizing
            else "EXPLORING"
        )

        self.detection = None

        self.render()

        return True


    # ==========================
    # QR13启动机关任务
    # ==========================

    async def start_mechanism(self):

        await self.robot.stop()

        if self.fog_map.has_key:
            return True

        success = await self.localize_from_qr(
            "QR13"
        )

        if not success:

            return await self.motion_failed(
                "Não foi possível iniciar o mecanismo."
            )

        self.puzzle_active = True
        self.puzzle_index = 1
        self.puzzle_attempts = 0

        self.puzzle.scan("QR13")

        self.exploration.begin_puzzle()

        self.state = "MECHANISM"

        self.set_expected_qr(
            "BOX_right"
        )

        self.clear_path()

        self.ui.show_clue("QR13")

        self.render()

        print("Mecanismo encontrado.")

        print(
            "É necessário encontrar a caixa."
        )

        print(
            "A caixa encontra-se à esquerda."
        )

        # QR13朝北
        # 左转后朝西寻找箱子右侧

        success = await self.puzzle.execute_pending_turn(
            self.client,
            self.robot,
            self.navigation,
            self.fog_map,
            cancelled=self.cancelled,
            on_update=self.motion_update
        )

        if not success:

            return await self.motion_failed(
                "Rotação do mecanismo interrompida."
            )

        self.update_after_turn()

        self.state = "FIND_BOX"

        return True


    # ==========================
    # 处理机关二维码
    # ==========================

    async def process_puzzle_qr(
        self,
        detection
    ):

        await self.robot.stop()

        qr_id = detection.get("id")

        if not self.puzzle_active:
            return False

        if qr_id != self.expected_qr:

            print(
                f"Código inesperado: {qr_id}"
            )

            print(
                f"Código esperado: "
                f"{self.expected_qr}"
            )

            return False

        # 按照固定顺序执行机关任务

        if self.puzzle_index >= len(
            PUZZLE_SEQUENCE
        ):

            return False

        if qr_id != PUZZLE_SEQUENCE[
            self.puzzle_index
        ]:

            return False

        success = await self.localize_from_qr(
            qr_id
        )

        if not success:
            return False

        self.puzzle.scan(qr_id)

        if self.puzzle.last_qr != qr_id:

            return await self.motion_failed(
                "Sequência do mecanismo inválida."
            )

        self.puzzle_index += 1
        self.puzzle_attempts = 0

        self.ui.show_clue(qr_id)

        self.render()

        print(
            f"Pista do mecanismo: {qr_id}"
        )

        # 找到箱子左侧后进入推动阶段

        if qr_id == "BOX_left":

            self.set_expected_qr(None)

            self.state = "ALIGN"

            return await self.align_and_push(
                detection
            )

        # 设置下一个目标二维码

        if self.puzzle_index < len(
            PUZZLE_SEQUENCE
        ):

            next_qr = PUZZLE_SEQUENCE[
                self.puzzle_index
            ]

            self.set_expected_qr(
                next_qr
            )

        else:

            next_qr = None

        direction = PUZZLE_TURNS.get(
            qr_id
        )

        if direction is not None:

            success = (
                await self.puzzle.execute_pending_turn(
                    self.client,
                    self.robot,
                    self.navigation,
                    self.fog_map,
                    cancelled=self.cancelled,
                    on_update=self.motion_update
                )
            )

            if not success:

                return await self.motion_failed(
                    "Rotação do mecanismo interrompida."
                )

            self.update_after_turn()

        self.state = PUZZLE_STATES.get(
            next_qr,
            "MECHANISM"
        )

        if next_qr in QR_STOP_POSITIONS:

            self.fog_map.set_priority_target(
                QR_STOP_POSITIONS[next_qr]
            )

        self.render()

        return True


    # ==========================
    # 执行机关任务
    # ==========================

    async def puzzle_step(self):

        if not self.puzzle_active:
            return

        if self.expected_qr is None:
            return

        self.state = PUZZLE_STATES.get(
            self.expected_qr,
            "MECHANISM"
        )

        print(
            f"A procurar: {self.expected_qr}"
        )

        result = await self.advance_to_obstacle()

        if result == CANCELLED:

            await self.motion_failed(
                "Movimento do mecanismo interrompido."
            )

            return

        if result != OBSTACLE:

            await self.block(
                f"Não foi possível alcançar "
                f"{self.expected_qr}."
            )

            return

        detection = await self.scan_near_qr(
            expected=self.expected_qr
        )

        if self.cancelled():

            await self.motion_failed(
                "Leitura do mecanismo interrompida."
            )

            return

        if detection is None:

            self.puzzle_attempts += 1

            if self.puzzle_attempts >= MAX_PUZZLE_ATTEMPTS:

                await self.block(
                    f"Código esperado não encontrado: "
                    f"{self.expected_qr}."
                )

            return

        success = await self.process_puzzle_qr(
            detection
        )

        if not success and not self.error:

            await self.block(
                "Não foi possível processar "
                "a pista do mecanismo."
            )


    # ==========================
    # 检查箱子对准状态
    # ==========================

    def is_box_aligned(self, detection):

        if detection is None:
            return False

        if detection.get("id") != "BOX_left":
            return False

        error_x = abs(
            float(
                detection.get("error_x", 1.0)
            )
        )

        return error_x <= BOX_ALIGNMENT_ERROR


    # ==========================
    # 对准箱子并开始推动
    # ==========================

    async def align_and_push(self, detection):

        await self.robot.stop()

        self.state = "ALIGN"

        self.show_event("ALIGNING_BOX")

        success = await self.puzzle.align_box(
            self.client,
            self.robot,
            self.camera,
            cancelled=self.cancelled
        )

        if not success:

            return await self.motion_failed(
                "Alinhamento da caixa interrompido."
            )

        if (
            not self.robot.sensors_available()
            or not self.robot.has_box_contact()
            or self.robot.has_push_obstacle()
        ):

            return await self.motion_failed(
                "Condições de movimento não confirmadas."
            )

        if not self.puzzle.aligned(
            confirmed=True
        ):

            return await self.motion_failed(
                "Alinhamento não confirmado."
            )

        return await self.push_box()


    # ==========================
    # 推箱子进度更新
    # ==========================

    def push_update(self, *args, **kwargs):

        if self.ui is not None:

            self.ui.update_push_timer(
                self.robot.push_elapsed
            )

        self.motion_update()


    # ==========================
    # 执行推动任务
    # ==========================

    async def push_box(self):

        await self.robot.stop()

        if self.push_started:
            return False

        if self.fog_map.has_key:
            return False

        self.state = "PUSHING"

        self.push_started = True
        self.push_finished = False

        self.detection = None

        self.ui.start_push_timer(
            PUSH_TIME
        )

        print(
            f"A empurrar a caixa durante "
            f"até {PUSH_TIME:.0f} segundos."
        )

        success = False

        try:

            success = await self.puzzle.push(
                self.client,
                self.robot,
                clearance_confirmed=True,
                cancelled=self.cancelled,
                on_update=self.push_update
            )

        finally:

            await self.robot.stop()

            self.push_finished = True

            self.ui.update_push_timer(
                self.robot.push_elapsed
            )

            self.ui.stop_push_timer(
                success
            )

        if not success:

            self.navigation.invalidate_position(
                self.fog_map,
                source="PUSH_FAILED"
            )

            await self.fail(
                "O movimento da caixa foi interrompido."
            )

            return False

        self.state = "VERIFY"

        print(
            "Movimento da caixa concluído."
        )

        if not SIMULATE_MECHANISM:

            await self.block(
                "A ativação física do mecanismo "
                "não foi confirmada."
            )

            return False

        return await self.complete_mechanism()


    # ==========================
    # 完成机关并获取虚拟钥匙
    # ==========================

    async def complete_mechanism(self):

        await self.robot.stop()

        success = self.fog_map.complete_push(
            success=True,
            box_position=BOX_FINAL,
            robot_position=ROBOT_AFTER_PUSH,
            simulated=True
        )

        if not success:

            await self.fail(
                "Não foi possível atualizar "
                "o estado do mecanismo."
            )

            return False

        if not self.fog_map.has_key:

            await self.fail(
                "Não foi possível obter a chave virtual."
            )

            return False

        # 推箱子后的坐标只能作为估计值

        if not self.puzzle.verify(
            True,
            mechanism_confirmed=False
        ):

            return await self.motion_failed(
                "Estado do mecanismo inválido."
            )

        self.navigation.sync_after_push(
            self.fog_map
        )

        self.exploration.on_box_moved()

        self.puzzle.begin_retreat()

        self.puzzle_active = False
        self.relocalizing = True

        self.clear_path()

        self.state = "KEY_OBTAINED"

        self.set_expected_qr(
            "QR15"
        )

        print(
            "Mecanismo ativado em modo simulado."
        )

        print(
            "Chave virtual obtida!"
        )

        print(
            f"Posição estimada da caixa: "
            f"{self.fog_map.get_box_position()}"
        )

        self.show_event(
            "KEY_OBTAINED"
        )

        await self.client.sleep(
            STOP_TIME
        )

        return await self.begin_exit_search()


    # ==========================
    # 推箱子后后退并绕行
    # ==========================

    async def begin_exit_search(self):

        await self.robot.stop()

        if not self.fog_map.has_key:
            return False

        self.state = "RETREAT"

        self.detection = None

        print(
            "A recuar para contornar a caixa."
        )

        success = (
            await self.navigation.retreat_after_push(
                self.client,
                self.robot,
                self.fog_map,
                duration=AFTER_PUSH_RETREAT_TIME,
                cancelled=self.cancelled,
                on_update=self.motion_update
            )
        )

        if not success:

            return await self.motion_failed(
                "Não foi possível recuar da caixa."
            )

        # 推箱子时朝东
        # 后退后右转朝南

        success = await self.turn(
            "RIGHT"
        )

        if not success:
            return False

        self.state = "REPLANNING"

        self.set_expected_qr(
            "QR16"
        )

        self.show_event(
            "REPLANNING"
        )

        # 重新寻找QR16恢复定位

        result = await self.advance_to_obstacle()

        if result != OBSTACLE:

            return await self.motion_failed(
                "Não foi possível contornar a caixa."
            )

        detection = await self.scan_near_qr(
            expected="QR16"
        )

        if detection is None:

            await self.block(
                "QR16 não encontrado após "
                "o movimento da caixa."
            )

            return False

        success = await self.localize_from_qr(
            "QR16"
        )

        if not success:

            await self.fail(
                "Não foi possível recuperar "
                "a localização."
            )

            return False

        # QR16在出口阶段只用于定位

        self.puzzle.state = "RELOCALIZING"

        self.puzzle.confirm_relocalization(
            self.fog_map.robot_position
        )

        self.exploration.on_relocalized()

        self.exit_search_started = True

        self.state = "FIND_EXIT"

        self.set_expected_qr(
            "QR15"
        )

        self.fog_map.set_priority_target(
            QR_STOP_POSITIONS["QR15"],
            allow_unknown=True
        )

        print("Localização recuperada.")

        print(
            "A procurar o caminho até à saída."
        )

        self.show_event(
            "FINDING_EXIT"
        )

        path = self.plan_exit_path()

        preferred = self.get_path_direction(
            path
        )

        if preferred is None:

            preferred = "EAST"

        success = await self.find_free_direction(
            preferred=preferred
        )

        if not success:
            return False

        self.detection = None

        self.state = "FIND_EXIT"

        self.render()

        return True


    # ==========================
    # 获取出口规划路线
    # ==========================

    def plan_exit_path(self):

        if not self.navigation.can_navigate():

            self.clear_path()

            return []

        start = self.fog_map.robot_position

        target = QR_STOP_POSITIONS[
            "QR15"
        ]

        heading = (
            self.navigation.get_heading_value()
        )

        path = self.path_planner.find_path(
            start,
            target,
            heading=heading
        )

        if path and len(path) > 1:

            self.fog_map.set_planned_path(
                path
            )

            self.planned_path = list(path)

            print(
                f"Caminho A* até QR15: {path}"
            )

            return path

        print(
            "Caminho incompleto. "
            "A utilizar Frontier."
        )

        return self.update_path()


    # ==========================
    # 处理出口提示二维码
    # ==========================

    async def process_exit_hint(self):

        success = await self.localize_from_qr(
            "QR18"
        )

        if not success:
            return False

        self.ui.show_clue("QR18")

        self.set_expected_qr(
            "QR15"
        )

        path = self.plan_exit_path()

        preferred = self.get_path_direction(
            path
        )

        if preferred is None:

            preferred = get_direction(
                "QR18"
            )

        return await self.find_free_direction(
            preferred=preferred
        )


    # ==========================
    # 寻找出口
    # ==========================

    async def exit_search_step(self):

        if not self.fog_map.has_key:

            await self.fail(
                "Chave virtual em falta."
            )

            return

        self.state = "FIND_EXIT"

        self.exit_attempts += 1

        if self.exit_attempts > MAX_EXPLORATION_STEPS:

            await self.block(
                "Limite de procura da saída atingido."
            )

            return

        if self.cancelled():
            return

        if (
            not self.robot.is_close_to_wall()
            and self.navigation.can_navigate()
        ):

            path = self.plan_exit_path()

            if path and len(path) > 1:

                success = (
                    await self.execute_planned_path(
                        path
                    )
                )

                if success:
                    return

                if self.cancelled():

                    await self.motion_failed(
                        "Navegação interrompida."
                    )

                    return

                self.clear_path()

        result = await self.advance_to_obstacle()

        if result == CANCELLED:

            await self.motion_failed(
                "Procura da saída interrompida."
            )

            return

        if result != OBSTACLE:

            if result in (BLOCKED, TIMEOUT):

                self.no_qr_attempts += 1

                if self.no_qr_attempts >= MAX_TURN_ATTEMPTS:

                    await self.block(
                        "Não foi possível encontrar "
                        "uma referência para a saída."
                    )

                    return

                await self.find_free_direction()

                return

            await self.block(
                f"Movimento interrompido: {result}"
            )

            return

        # 出口阶段允许读取其他定位二维码

        detection = await self.scan_near_qr()

        if self.cancelled():

            await self.motion_failed(
                "Leitura da saída interrompida."
            )

            return

        if detection is None:

            self.no_qr_attempts += 1

            if self.no_qr_attempts >= MAX_TURN_ATTEMPTS:

                await self.block(
                    "Não foi possível localizar "
                    "o caminho da saída."
                )

                return

            await self.find_free_direction()

            return

        qr_id = detection.get("id")

        visits = self.register_qr_visit(
            qr_id
        )

        if visits > MAX_QR_VISITS:

            await self.block(
                "Ciclo de navegação detetado."
            )

            return

        if qr_id == "QR15":

            await self.process_exit()

            return

        if qr_id == "QR18":

            await self.process_exit_hint()

            return

        # 箱子移动后不能使用箱子二维码定位

        if qr_id in (
            "BOX_left",
            "BOX_right"
        ):

            await self.find_free_direction()

            return

        success = await self.localize_from_qr(
            qr_id
        )

        if not success:

            await self.block(
                "Falha na localização durante "
                "a procura da saída."
            )

            return

        self.fog_map.set_priority_target(
            QR_STOP_POSITIONS["QR15"],
            allow_unknown=True
        )

        path = self.plan_exit_path()

        preferred = self.get_path_direction(
            path
        )

        if preferred is None:

            if qr_id == "QR16":

                preferred = "EAST"

            elif qr_id == "QR18":

                preferred = "NORTH"

            elif qr_id in NORMAL_QRS:

                preferred = get_direction(qr_id)

        if visits >= 3:

            preferred = None

        await self.find_free_direction(
            preferred=preferred
        )


    # ==========================
    # QR15验证虚拟钥匙
    # ==========================

    async def process_exit(self):

        await self.robot.stop()

        self.state = "VALIDATE_KEY"

        print(
            "A validar a chave virtual..."
        )

        if not self.fog_map.has_key:

            self.show_event(
                "EXIT_LOCKED"
            )

            print(
                "Saída bloqueada. Chave em falta."
            )

            return False

        success = await self.localize_from_qr(
            "QR15"
        )

        if not success:

            await self.fail(
                "Não foi possível validar QR15."
            )

            return False

        if not self.fog_map.is_exit_authorized():

            await self.fail(
                "A saída não foi autorizada."
            )

            return False

        self.state = "EXIT_AUTHORIZED"

        self.set_expected_qr(None)

        print("Chave validada.")
        print("Saída desbloqueada!")

        self.show_event(
            "EXIT_UNLOCKED"
        )

        # QR15朝东
        # 左转后朝北驶向出口

        success = await self.turn(
            "LEFT"
        )

        if not success:
            return False

        return await self.leave_maze()


    # ==========================
    # 驶向出口
    # ==========================

    async def leave_maze(self):

        await self.robot.stop()

        if not self.fog_map.has_key:
            return False

        if not self.fog_map.is_exit_authorized():
            return False

        if not self.navigation.heading_valid:

            await self.block(
                "Orientação de saída desconhecida."
            )

            return False

        if not self.robot.sensors_available():

            await self.block(
                "Sensores indisponíveis."
            )

            return False

        self.state = "EXITING"

        self.detection = None

        print(
            "A sair do labirinto..."
        )

        if self.robot.has_obstacle():

            await self.block(
                "A passagem de saída está bloqueada."
            )

            return False

        success = await self.robot.timed_move(
            self.client,
            100,
            100,
            EXIT_FORWARD_TIME,
            mode="FRONT",
            cancelled=self.cancelled,
            on_update=self.motion_update
        )

        await self.robot.stop()

        if not success:

            await self.motion_failed(
                "Não foi possível concluir "
                "o movimento de saída."
            )

            return False

        if not SIMULATE_EXIT:

            await self.block(
                "A passagem física pela saída "
                "não foi confirmada."
            )

            return False

        self.exit_simulated = True

        self.navigation.invalidate_position(
            self.fog_map,
            source="EXIT_ESTIMATED"
        )

        self.fog_map.update_estimated_position(
            EXIT,
            heading=0,
            source="EXIT_ESTIMATED"
        )

        return await self.finish_game()


    # ==========================
    # 完成游戏
    # ==========================

    async def finish_game(self):

        await self.robot.stop()

        if not self.fog_map.has_key:
            return False

        if not self.fog_map.is_exit_authorized():
            return False

        if self.exit_simulated:

            self.finished = True
            self.state = "FINISHED"

            self.clear_path()

            self.fog_map.clear_priority_target()

            print(
                "Missão lógica concluída."
            )

            print(
                "Saída física não confirmada."
            )

            self.ui.set_message(
                "Missão lógica concluída. "
                "Saída física não confirmada."
            )

            self.ui.show_popup(
                "Missão lógica concluída",
                "Chave validada e movimento de saída "
                "terminado em modo simulado.",
                duration=10.0,
                color=(65, 220, 130)
            )

        else:

            success = self.fog_map.reach_exit(
                confirmed=True
            )

            if not success:
                return False

            self.finished = True
            self.state = "FINISHED"

            self.show_event(
                "FINISHED"
            )

        self.render()

        return True


    # ==========================
    # 处理探索阶段二维码
    # ==========================

    async def process_exploration_qr(
        self,
        detection
    ):

        qr_id = detection.get("id")

        # QR13是机关起点

        if qr_id == "QR13":

            return await self.start_mechanism()

        # 普通二维码随机解锁地图

        if qr_id in NORMAL_QRS:

            return await self.process_normal_qr(
                qr_id
            )

        # 提前找到出口时不能通过

        if qr_id == "QR15":

            success = await self.localize_from_qr(
                qr_id
            )

            if not success:
                return False

            self.show_event(
                "EXIT_LOCKED"
            )

            return await self.turn_around()

        # 未启动机关时不执行箱子任务

        if qr_id in (
            "BOX_left",
            "BOX_right"
        ):

            print(
                "O mecanismo ainda não foi iniciado."
            )

            return await self.find_free_direction()

        # 其他固定二维码可以用于定位

        success = await self.localize_from_qr(
            qr_id
        )

        if not success:
            return False

        path = self.update_path()

        preferred = self.get_path_direction(
            path
        )

        return await self.find_free_direction(
            preferred=preferred
        )


    # ==========================
    # 处理没有二维码的墙面
    # ==========================

    async def handle_wall_without_qr(self):

        await self.robot.stop()

        self.no_qr_attempts += 1

        self.clear_path()

        if self.no_qr_attempts >= MAX_TURN_ATTEMPTS:

            await self.block(
                "Limite de tentativas sem QR."
            )

            return False

        print(
            "Nenhum QR encontrado. "
            "A procurar outra passagem."
        )

        return await self.find_free_direction()


    # ==========================
    # 停车并处理探索二维码
    # ==========================

    async def scan_exploration_wall(self):

        await self.robot.stop()

        detection = await self.scan_near_qr()

        if self.cancelled():
            return False

        if detection is None:

            return await self.handle_wall_without_qr()

        success = await self.process_exploration_qr(
            detection
        )

        if not success and not self.error:

            return await self.handle_wall_without_qr()

        self.render()

        return success


    # ==========================
    # 自主探索
    # ==========================

    async def exploration_step(self):

        self.exploration_steps += 1

        if self.exploration_steps > MAX_EXPLORATION_STEPS:

            await self.block(
                "Limite de exploração atingido."
            )

            return

        if self.cancelled():

            await self.robot.stop()

            return

        self.state = "EXPLORING"

        # 检查传感器和朝向

        if not self.robot.sensors_available():

            await self.block(
                "Sensores indisponíveis."
            )

            return

        if not self.navigation.heading_valid:

            await self.block(
                "Orientação desconhecida."
            )

            return

        # 优先处理近距离墙面

        if self.robot.is_close_to_wall():

            await self.scan_exploration_wall()

            return

        # 处理转向后的定位失效

        if (
            self.first_qr_found
            and self.relocalizing
            and not self.navigation.can_navigate()
        ):

            success = await self.recover_navigation()

            if not success:

                if not self.error and not self.cancelled():

                    await self.block(
                        "Não foi possível recuperar "
                        "a navegação."
                    )

                return

            if self.robot.is_close_to_wall():

                await self.scan_exploration_wall()

            return

        # 已知地图路径规划

        if (
            self.first_qr_found
            and self.navigation.can_navigate()
        ):

            path = self.update_path()

            if path and len(path) > 1:

                success = (
                    await self.execute_planned_path(
                        path
                    )
                )

                if success:
                    return

                if self.cancelled():

                    await self.motion_failed(
                        "Exploração interrompida."
                    )

                    return

                await self.robot.stop()

                self.clear_path()

                if not self.navigation.heading_valid:

                    await self.block(
                        "Orientação desconhecida."
                    )

                    return

                if self.robot.is_close_to_wall():

                    await self.scan_exploration_wall()

                    return

                if not self.navigation.can_navigate():

                    self.relocalizing = True

                    return

        # Frontier边界探索

        if (
            self.first_qr_found
            and self.exploration.mode == "OBSERVE"
            and not self.relocalizing
        ):

            print(
                "A explorar uma nova passagem."
            )

            success = await self.find_free_direction()

            if not success:
                return

        # 沿当前方向持续前进

        result = await self.advance_to_obstacle()

        if result == CANCELLED:

            await self.motion_failed(
                "Exploração interrompida."
            )

            return

        if result == OBSTACLE:

            await self.scan_exploration_wall()

            return

        if result in (BLOCKED, TIMEOUT):

            self.no_qr_attempts += 1

            if self.no_qr_attempts >= MAX_TURN_ATTEMPTS:

                await self.block(
                    "Não foi encontrada passagem."
                )

                return

            await self.find_free_direction()

            return

        await self.robot.stop()

        await self.block(
            f"Movimento interrompido: {result}"
        )


    # ==========================
    # 游戏自主运行状态机
    # ==========================

    async def autonomous_step(self):

        if self.finished or self.error:

            await self.robot.stop()

            return

        if self.cancelled():

            await self.robot.stop()

            return

        # 机关任务

        if self.puzzle_active:

            await self.puzzle_step()

            return

        # 获取钥匙后寻找出口

        if self.fog_map.has_key:

            if not self.exit_search_started:

                await self.begin_exit_search()

            else:

                await self.exit_search_step()

            return

        # 普通自主探索

        await self.exploration_step()


    # ==========================
    # 游戏主循环
    # ==========================

    async def run(self):

        try:

            await self.initialize()

            while self.handle_events():

                self.update_camera()

                # 暂停状态必须停车

                if self.ui.is_paused():

                    await self.robot.stop()

                    self.render()

                    await self.client.sleep(
                        LOOP_INTERVAL
                    )

                    continue

                # 游戏完成或发生错误

                if self.finished or self.error:

                    await self.robot.stop()

                    self.render()

                    await self.client.sleep(
                        LOOP_INTERVAL
                    )

                    continue

                # 摄像头异常保护

                if self.frame is None:

                    await self.robot.stop()

                    await self.fail(
                        "Câmara indisponível."
                    )

                    continue

                # 传感器异常保护

                if not self.robot.sensors_available():

                    await self.robot.stop()

                    await self.fail(
                        "Sensores indisponíveis."
                    )

                    continue

                # 执行自主任务
                # 保留任务结束后的停车保护

                try:

                    await self.autonomous_step()

                finally:

                    await self.robot.stop()

                self.render()

                await self.client.sleep(
                    LOOP_INTERVAL
                )

        finally:

            # 无论如何退出都必须停车

            await self.robot.stop()

    # ==========================
    # 释放系统资源
    # ==========================

    async def close(self):

        self.running = False

        try:

            await self.robot.stop()

        finally:

            try:

                if self.camera is not None:

                    self.camera.close()

            finally:

                if self.ui is not None:

                    self.ui.close()

        print("Sistema encerrado.")


# ==========================
# 连接Thymio
# ==========================

async def main():

    with ClientAsync() as client:

        print("A procurar Thymio...")

        node = await client.wait_for_node()

        start = monotonic()

        # 等待机器人可用

        while (
            node.status
            != client.NODE_STATUS_AVAILABLE
        ):

            if monotonic() - start > 10:

                raise RuntimeError(
                    "Thymio indisponível."
                )

            await client.sleep(0.1)

        await node.lock()

        print("Thymio conectado!")

        game = None

        try:

            game = ThymioGame(
                client,
                node
            )

            await game.run()

        except KeyboardInterrupt:

            print(
                "Programa interrompido."
            )

        except Exception as error:

            print(
                f"Erro: {error}"
            )

            traceback.print_exc()

        finally:

            try:

                if game is not None:

                    await game.close()

                else:

                    await node.set_variables({
                        "motor.left.target": [0],
                        "motor.right.target": [0]
                    })

            finally:

                await node.unlock()

                print(
                    "Thymio desconectado."
                )


# ==========================
# 程序入口
# ==========================

if __name__ == "__main__":

    ClientAsync().run_async_program(main)