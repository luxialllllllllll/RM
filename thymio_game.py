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

SCAN_TIMEOUT = 3.0

SCAN_INTERVAL = 0.2

QR_CONFIRMATIONS = 2

# 二维码面积只用于停车后的识别过滤
# 不再用于移动过程中的停车判断

QR_SCAN_AREA_RATIO = 0.01

# 单次连续前进的最长时间

MAX_FORWARD_TIME = 15.0

# 最大连续前进次数

MAX_FORWARD_ATTEMPTS = 3

# 最大无二维码转向次数

MAX_TURN_ATTEMPTS = 4

# 同一个二维码最大重复访问次数

MAX_QR_VISITS = 4

# 最大自主探索次数

MAX_EXPLORATION_STEPS = 150

# 机关任务最大重试次数

MAX_PUZZLE_ATTEMPTS = 2

# 箱子对准误差

BOX_ALIGNMENT_ERROR = 0.08

# 推箱子后的后退时间

AFTER_PUSH_RETREAT_TIME = 0.5

# 出口前进时间
# 暂时使用估计值

EXIT_FORWARD_TIME = 2.0

# 使用计时方式模拟机关触发
# 后续可以替换成真实机关检测

SIMULATE_MECHANISM = True

# 使用计时方式模拟驶出出口
# 不代表已经检测到真实出口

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

        # 移动期间不进行二维码识别
        # 不在运动回调中阻塞读取摄像头

        self.detection = None

        self.render()


    # ==========================
    # 显示游戏事件
    # ==========================

    def show_event(self, event):

        if self.ui is not None:

            self.ui.show_event(event)

        self.render()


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

        if not self.running:

            return False

        # 暂停导致运动中断后
        # 无法确认机器人真实位置和角度
        # 因此不直接恢复之前的运动

        if self.ui.is_paused():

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

        self.state = "PLANNING"

        path = self.exploration.plan_next_action()

        self.planned_path = path or []

        self.fog_map.set_planned_path(
            self.planned_path
        )

        if self.planned_path:

            print(
                f"Trajetória planeada: "
                f"{self.planned_path}"
            )

        else:

            print(
                "Nenhuma trajetória disponível."
            )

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
    # 停车后扫描二维码
    # ==========================

    async def scan_near_qr(
        self,
        timeout=SCAN_TIMEOUT,
        expected=None
    ):

        await self.robot.stop()

        # 必须由近距离传感器确认
        # 前方存在墙面或者箱子

        if not self.robot.is_close_to_wall():

            print(
                "Distância insuficiente "
                "para leitura do código QR."
            )

            return None

        self.state = "SCANNING"

        self.detection = None

        print("Robô parado.")

        print("A procurar código QR...")

        await self.client.sleep(STOP_TIME)

        start = monotonic()

        previous_id = None

        confirmations = 0

        while monotonic() - start < timeout:

            if self.cancelled():

                return None

            # 扫描过程中始终保持停车

            await self.robot.stop()

            self.update_camera()

            if self.frame is None:

                previous_id = None

                confirmations = 0

                await self.client.sleep(
                    SCAN_INTERVAL
                )

                continue

            detection = self.camera.detect_qr(
                self.frame
            )

            self.detection = detection

            self.render()

            if detection is None:

                previous_id = None

                confirmations = 0

                await self.client.sleep(
                    SCAN_INTERVAL
                )

                continue

            qr_id = detection.get("id")

            area = self.get_qr_area(
                detection
            )

            valid = (

                self.is_valid_qr(qr_id)

                and area >= QR_SCAN_AREA_RATIO
            )

            # 机关任务只接受当前目标二维码

            if expected is not None:

                valid = (

                    valid

                    and qr_id == expected
                )

            if not valid:

                previous_id = None

                confirmations = 0

                await self.client.sleep(
                    SCAN_INTERVAL
                )

                continue

            # 连续两次识别同一个二维码

            if qr_id == previous_id:

                confirmations += 1

            else:

                previous_id = qr_id

                confirmations = 1

            if confirmations >= QR_CONFIRMATIONS:

                print(
                    f"Código QR confirmado: {qr_id}"
                )

                print(
                    f"Área relativa: {area:.1%}"
                )

                return detection

            await self.client.sleep(
                SCAN_INTERVAL
            )

        print("Nenhum código QR encontrado.")

        return None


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

        self.last_detection_id = qr_id

        self.no_qr_attempts = 0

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
    # 执行90度转向
    # ==========================

    async def turn(self, direction):

        await self.robot.stop()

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

        self.update_camera()

        self.render()

        return True


    # ==========================
    # 执行180度转向
    # ==========================

    async def turn_around(self):

        await self.robot.stop()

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

        self.update_camera()

        self.render()

        return True


    # ==========================
    # 转向指定绝对方向
    # ==========================

    async def face_direction(self, direction):

        await self.robot.stop()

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

        for attempt in range(
            MAX_FORWARD_ATTEMPTS
        ):

            if self.cancelled():

                await self.robot.stop()

                return CANCELLED

            # 已经接近墙面时不再前进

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

            # 停车后再更新摄像头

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

                print(
                    "Movimento bloqueado."
                )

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

        print(
            "A procurar passagem livre..."
        )

        # 优先使用路径规划或者二维码线索

        if preferred is not None:

            success = await self.face_direction(
                preferred
            )

            if not success:

                return False

            if not self.robot.has_obstacle():

                return True

        # 如果规划方向无法通行
        # 才进行有限次数的局部探索

        for attempt in range(
            MAX_TURN_ATTEMPTS
        ):

            if self.cancelled():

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

            if not self.robot.has_obstacle():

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

            print(
                "É necessária uma nova localização."
            )

            return False

        self.state = "MOVING"

        self.detection = None

        self.fog_map.set_planned_path(path)

        # 只执行一个网格步长
        # 然后重新检查路径及传感器

        success = await self.navigation.execute_step(

            self.client,

            self.robot,

            self.fog_map,

            path[1],

            cancelled=self.cancelled,

            on_update=self.motion_update
        )

        await self.robot.stop()

        self.update_camera()

        self.render()

        return success


    # ==========================
    # 处理普通探索二维码
    # ==========================

    async def process_normal_qr(self, qr_id):

        already_scanned = (
            self.fog_map.is_qr_scanned(qr_id)
        )

        previous_regions = len(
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
                f"Limite de visitas atingido: {qr_id}."
            )

            return False

        if already_scanned:

            print(
                f"Código já visitado: {qr_id}"
            )

        elif len(
            self.fog_map.unlocked_regions
        ) > previous_regions:

            print(
                "Nova região desbloqueada!"
            )

        self.ui.show_clue(qr_id)

        # 重新计算最优路径

        path = self.update_path()

        preferred = self.get_path_direction(
            path
        )

        # 如果没有可达的规划路线
        # 使用二维码提供的方向线索

        if preferred is None:

            preferred = get_direction(qr_id)

        # 重复访问时避免持续选择同一个方向

        if visits >= 3:

            preferred = None

        success = await self.find_free_direction(
            preferred=preferred
        )

        if not success:

            return False

        self.state = "EXPLORING"

        self.detection = None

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

        self.state = "MECHANISM"

        self.set_expected_qr(
            "BOX_right"
        )

        self.fog_map.clear_planned_path()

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

        success = await self.turn(
            "LEFT"
        )

        if not success:

            return False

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

        # 按二维码指定方向转向

        direction = PUZZLE_TURNS.get(
            qr_id
        )

        if direction is not None:

            success = await self.turn(
                direction
            )

            if not success:

                return False

        # 更新下一个机关状态

        self.state = PUZZLE_STATES.get(

            next_qr,

            "MECHANISM"
        )

        # 更新地图上的目标位置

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

    async def align_and_push(
        self,
        detection
    ):

        await self.robot.stop()

        self.state = "ALIGN"

        self.show_event(
            "ALIGNING_BOX"
        )

        print(
            "A verificar alinhamento da caixa."
        )

        if not self.is_box_aligned(
            detection
        ):

            # 机器人已经非常靠近箱子
            # 不进行未经验证的大角度旋转

            await self.block(
                "A caixa não está alinhada "
                "com o robô."
            )

            return False

        if not self.robot.has_box_contact():

            await self.block(
                "Contacto com a caixa não confirmado."
            )

            return False

        if self.robot.has_push_obstacle():

            await self.block(
                "Obstáculo na zona de empurrar."
            )

            return False

        print(
            "Caixa alinhada."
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

            success = await self.robot.push_box(

                self.client,

                aligned=True,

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

        # 目前没有真实机关触发传感器
        # 使用计时完成作为游戏模拟条件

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

        self.navigation.sync_after_push(
            self.fog_map
        )

        self.puzzle_active = False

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

        # 后退时检查后方传感器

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

        # 先重新找到QR16
        # 使用二维码恢复可靠的位置参考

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
        # 不再执行原来的机关右转指令

        self.exit_search_started = True

        self.state = "FIND_EXIT"

        self.set_expected_qr(
            "QR15"
        )

        self.fog_map.set_priority_target(

            QR_STOP_POSITIONS["QR15"],

            allow_unknown=True
        )

        print(
            "Localização recuperada."
        )

        print(
            "A procurar o caminho até à saída."
        )

        self.show_event(
            "FINDING_EXIT"
        )

        self.update_path()

        return True


    # ==========================
    # 获取出口规划路线
    # ==========================

    def plan_exit_path(self):

        start = self.fog_map.robot_position

        target = QR_STOP_POSITIONS[
            "QR15"
        ]

        heading = (
            self.navigation.get_heading_value()
        )

        # 优先计算已知地图中的最短路径

        path = self.path_planner.find_path(

            start,

            target,

            heading=heading
        )

        if path and len(path) > 1:

            self.fog_map.set_planned_path(
                path
            )

            self.planned_path = path

            print(
                f"Caminho A* até QR15: {path}"
            )

            return path

        # 如果出口路径尚未完全解锁
        # 使用Frontier探索已知区域边界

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

        # 只有位置参考可用时
        # 才执行网格路径规划

        if self.navigation.can_navigate():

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

        # 网格导航失败或定位不可靠时
        # 重新寻找实体墙面和二维码

        result = await self.advance_to_obstacle()

        if result == CANCELLED:

            await self.motion_failed(
                "Procura da saída interrompida."
            )

            return

        if result != OBSTACLE:

            await self.block(
                "Não foi possível encontrar "
                "uma referência para a saída."
            )

            return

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

        # QR15负责验证钥匙

        if qr_id == "QR15":

            await self.process_exit()

            return

        # QR18提供出口方向提示

        if qr_id == "QR18":

            await self.process_exit_hint()

            return

        # 箱子已经移动
        # 箱子二维码不能再作为固定坐标

        if qr_id in (

            "BOX_left",

            "BOX_right"
        ):

            await self.find_free_direction()

            return

        # 其他二维码只用于重新定位
        # 不重新启动机关任务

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

            # QR16重新定位后朝南
            # 左转对应东方出口区域

            if qr_id == "QR16":

                preferred = "EAST"

            elif qr_id == "QR18":

                preferred = "NORTH"

            elif qr_id in NORMAL_QRS:

                preferred = get_direction(qr_id)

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

        print(
            "Chave validada."
        )

        print(
            "Saída desbloqueada!"
        )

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

        # 出口没有墙面作为停止条件
        # 暂时使用有限时间前进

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

        # 实体出口尚未配置检测传感器
        # 因此这里只能记录模拟完成状态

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

        # 这里是游戏层面的模拟完成
        # 不伪造实体出口确认结果

        if self.exit_simulated:

            self.finished = True

            self.state = "FINISHED"

            self.fog_map.clear_planned_path()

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
    # 自主探索
    # ==========================

    async def exploration_step(self):

        self.exploration_steps += 1

        if self.exploration_steps > MAX_EXPLORATION_STEPS:

            await self.block(
                "Limite de exploração atingido."
            )

            return

        self.state = "EXPLORING"

        # 如果当前位置可用于规划
        # 优先尝试执行A*路径

        if self.navigation.can_navigate():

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

        # 无法继续网格导航时
        # 使用传感器寻找下一处定位点

        result = await self.advance_to_obstacle()

        if result == CANCELLED:

            await self.motion_failed(
                "Exploração interrompida."
            )

            return

        if result == BLOCKED:

            self.no_qr_attempts += 1

            if self.no_qr_attempts >= MAX_TURN_ATTEMPTS:

                await self.block(
                    "Não foi encontrada passagem livre."
                )

                return

            await self.find_free_direction()

            return

        if result != OBSTACLE:

            await self.block(
                "Não foi possível encontrar "
                "uma referência de navegação."
            )

            return

        # 机器人已经停车
        # 现在才开始识别二维码

        detection = await self.scan_near_qr()

        if self.cancelled():

            await self.motion_failed(
                "Leitura interrompida."
            )

            return

        if detection is not None:

            success = (
                await self.process_exploration_qr(
                    detection
                )
            )

            if not success and not self.error:

                await self.block(
                    "Não foi possível processar "
                    "o código QR."
                )

            return

        # 墙面没有二维码时
        # 进行有限次数的局部探索

        self.no_qr_attempts += 1

        print(
            "Obstáculo sem código QR."
        )

        if self.no_qr_attempts >= MAX_TURN_ATTEMPTS:

            await self.block(
                "Limite de exploração local atingido."
            )

            return

        await self.find_free_direction()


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

        # 第一阶段：机关任务

        if self.puzzle_active:

            await self.puzzle_step()

            return

        # 第二阶段：获取钥匙后寻找出口

        if self.fog_map.has_key:

            if not self.exit_search_started:

                await self.begin_exit_search()

            else:

                await self.exit_search_step()

            return

        # 第三阶段：普通自主探索

        await self.exploration_step()


    # ==========================
    # 游戏主循环
    # ==========================

    async def run(self):

        try:

            await self.initialize()

            while self.handle_events():

                # 主循环读取摄像头时
                # 保证机器人处于停车状态

                await self.robot.stop()

                self.update_camera()

                # 暂停状态

                if self.ui.is_paused():

                    self.render()

                    await self.client.sleep(
                        LOOP_INTERVAL
                    )

                    continue

                # 游戏完成或发生错误

                if self.finished or self.error:

                    self.render()

                    await self.client.sleep(
                        LOOP_INTERVAL
                    )

                    continue

                # 摄像头异常时停止游戏

                if self.frame is None:

                    await self.fail(
                        "Câmara indisponível."
                    )

                    continue

                # 传感器异常时停止游戏

                if not self.robot.sensors_available():

                    await self.fail(
                        "Sensores indisponíveis."
                    )

                    continue

                # 执行自主任务

                await self.autonomous_step()

                await self.robot.stop()

                self.render()

                await self.client.sleep(
                    LOOP_INTERVAL
                )

        finally:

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