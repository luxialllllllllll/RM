from time import monotonic

from maze import (
    BOX,
    BOX_left,
    BOX_right,
    BOX_FINAL,
    ROBOT_AFTER_PUSH
)

from clues import get_clue


# ==========================
# 谜题参数
# ==========================

MAX_SEARCH_ATTEMPTS = 6
MAX_ALIGN_ATTEMPTS = 20

SEARCH_ANGLE = 15
ALIGN_ANGLE = 5

ALIGN_TOLERANCE = 0.08

ALIGN_CONFIRMATIONS = 2

SCAN_INTERVAL = 0.2
SCAN_TIMEOUT = 3.0

PUSH_DURATION = 40.0

RETREAT_DURATION = 0.5

MAX_RETREAT_ATTEMPTS = 3

MAX_QR_FAILURES = 3


# ==========================
# 机关状态
# ==========================

IDLE = "IDLE"

FIND_BOX = "FIND_BOX"

BYPASS_QR16 = "BYPASS_QR16"
BYPASS_QR14 = "BYPASS_QR14"
BYPASS_QR17 = "BYPASS_QR17"

SEEK_LEFT = "SEEK_LEFT"

ALIGN = "ALIGN"
CHECK_PUSH = "CHECK_PUSH"

PUSH = "PUSH"
VERIFY = "VERIFY"

KEY_OBTAINED = "KEY_OBTAINED"

RETREAT = "RETREAT"

RELOCALIZING = "RELOCALIZING"

FIND_EXIT = "FIND_EXIT"

DONE = "DONE"

ERROR = "ERROR"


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
# 二维码对应状态
# ==========================

QR_TRANSITIONS = {

    IDLE: {
        "qr": "QR13",
        "next_state": FIND_BOX,
        "turn": "LEFT",
        "angle": 90
    },

    FIND_BOX: {
        "qr": "BOX_right",
        "next_state": BYPASS_QR16,
        "turn": "LEFT",
        "angle": 90
    },

    BYPASS_QR16: {
        "qr": "QR16",
        "next_state": BYPASS_QR14,
        "turn": "RIGHT",
        "angle": 90
    },

    BYPASS_QR14: {
        "qr": "QR14",
        "next_state": BYPASS_QR17,
        "turn": "RIGHT",
        "angle": 90
    },

    BYPASS_QR17: {
        "qr": "QR17",
        "next_state": SEEK_LEFT,
        "turn": "RIGHT",
        "angle": 90
    },

    SEEK_LEFT: {
        "qr": "BOX_left",
        "next_state": ALIGN,
        "turn": None,
        "angle": 0
    }
}


class Puzzle:

    def __init__(self):

        self.state = IDLE

        self.has_key = False
        self.box_moved = False

        self.active = False
        self.completed = False

        # 已经识别的机关二维码

        self.scanned_qrs = set()

        self.qr_history = []

        self.last_qr = None

        self.expected_qr = "QR13"

        # 等待执行的运动指令

        self.pending_turn = None

        # 当前机关提示

        self.current_clue = None

        self.message = ""

        self.message_title = ""

        self.message_revision = 0

        # 搜索与对准记录

        self.search_attempts = 0

        self.align_attempts = 0

        self.align_confirmations = 0

        self.qr_failures = 0

        self.retreat_attempts = 0

        # 箱子信息

        self.box_initial_position = BOX

        self.box_position = BOX

        self.box_final_position = BOX_FINAL

        self.robot_after_push = ROBOT_AFTER_PUSH

        # 推箱子记录

        self.push_started_at = None

        self.push_elapsed = 0.0

        self.push_duration = PUSH_DURATION

        self.push_completed = False

        # 是否获得物理机关确认

        self.mechanism_confirmed = False

        # 是否通过游戏规则获得钥匙

        self.simulated_key = False

        # 位置是否需要重新确认

        self.relocalization_required = False

        # 错误记录

        self.error_message = None


    # ==========================
    # 更新机关提示
    # ==========================

    def set_message(self, title, message):

        self.message_title = title

        self.message = message

        self.message_revision += 1

        print(f"{title}: {message}")


    # ==========================
    # 获取当前提示
    # ==========================

    def get_message(self):

        return {
            "title": self.message_title,
            "message": self.message,
            "revision": self.message_revision
        }


    # ==========================
    # 更新二维码提示
    # ==========================

    def update_clue(self, qr_id):

        clue = get_clue(qr_id)

        if clue is None:

            return

        self.current_clue = clue

        self.set_message(
            clue.get("title", "Pista"),
            clue.get("message", "")
        )


    # ==========================
    # 设置错误状态
    # ==========================

    def fail(self, message):

        self.state = ERROR

        self.error_message = message

        self.pending_turn = None

        self.set_message(
            "Erro",
            message
        )

        return False


    # ==========================
    # 获取当前需要寻找的二维码
    # ==========================

    def get_expected_qr(self):

        return self.expected_qr


    # ==========================
    # 判断是否属于机关二维码
    # ==========================

    def is_puzzle_qr(self, qr_id):

        return qr_id in PUZZLE_SEQUENCE


    # ==========================
    # 判断是否为当前目标二维码
    # ==========================

    def is_expected_qr(self, qr_id):

        return qr_id == self.expected_qr


    # ==========================
    # 更新下一张目标二维码
    # ==========================

    def update_expected_qr(self):

        transition = QR_TRANSITIONS.get(
            self.state
        )

        if transition is None:

            self.expected_qr = None

        else:

            self.expected_qr = transition["qr"]


    # ==========================
    # 处理机关二维码
    # ==========================

    def scan(self, qr):

        # 已经完成的机关不重复触发

        if self.completed:

            return self.state

        if self.state == ERROR:

            return self.state

        # 忽略普通二维码

        if not self.is_puzzle_qr(qr):

            return self.state

        # 防止同一二维码重复触发转向

        if qr in self.scanned_qrs:

            return self.state

        # 上一个转向尚未完成时
        # 不接受下一张机关二维码

        if self.pending_turn is not None:

            return self.state

        transition = QR_TRANSITIONS.get(
            self.state
        )

        if transition is None:

            return self.state

        # 必须按照机关顺序识别二维码

        if qr != transition["qr"]:

            print(
                f"Código inesperado: {qr}. "
                f"Esperado: {self.expected_qr}."
            )

            return self.state

        # 首次识别 QR13 时启动机关

        if qr == "QR13":

            self.active = True

            print("Mecanismo encontrado.")

        # 保存机关记录

        self.scanned_qrs.add(qr)

        self.qr_history.append(qr)

        self.last_qr = qr

        self.qr_failures = 0

        # 更新当前机关状态

        self.state = transition["next_state"]

        # 保存等待执行的转向指令

        if transition["turn"] is not None:

            self.pending_turn = {
                "direction": transition["turn"],
                "angle": transition["angle"],
                "source": qr
            }

        else:

            self.pending_turn = None

        # 更新下一张目标二维码

        self.update_expected_qr()

        # 显示二维码线索

        self.update_clue(qr)

        # 更新特殊状态

        if qr == "BOX_right":

            self.box_position = BOX

            print(
                "Lado direito da caixa encontrado."
            )

        elif qr == "QR17":

            self.search_attempts = 0

            print(
                "A procurar o lado esquerdo "
                "da caixa."
            )

        elif qr == "BOX_left":

            self.align_attempts = 0

            self.align_confirmations = 0

            print(
                "Lado esquerdo da caixa encontrado."
            )

        print(f"Estado do mecanismo: {self.state}")

        print(f"Próximo código: {self.expected_qr}")

        return self.state


    # ==========================
    # 获取等待执行的转向
    # ==========================

    def get_pending_turn(self):

        if self.pending_turn is None:

            return None

        return dict(self.pending_turn)


    # ==========================
    # 判断是否存在转向任务
    # ==========================

    def has_pending_turn(self):

        return self.pending_turn is not None


    # ==========================
    # 执行机关转向
    # ==========================

    async def execute_pending_turn(
        self,
        client,
        robot,
        navigation=None,
        fog_map=None,
        cancelled=None,
        clearance_confirmed=False
    ):

        if self.pending_turn is None:

            return True

        if cancelled and cancelled():

            await robot.stop()

            return False

        instruction = self.pending_turn

        direction = instruction["direction"]

        angle = instruction["angle"]

        print(
            f"Rotação: {direction}, "
            f"{angle} graus."
        )

        try:

            success = await robot.rotate(
                client,
                direction,
                angle=angle,
                cancelled=cancelled,
                clearance_confirmed=clearance_confirmed
            )

            if not success:

                if navigation is not None:

                    navigation.invalidate_position()

                return self.fail(
                    "Não foi possível executar "
                    "a rotação do mecanismo."
                )

            # 更新机器人逻辑朝向

            if navigation is not None:

                navigation.confirm_turn(direction)

                if fog_map is not None:

                    fog_map.heading = navigation.heading

            # 转向成功后清除任务
            # 防止重复执行

            self.pending_turn = None

            return True

        finally:

            await robot.stop()


    # ==========================
    # 判断是否需要继续寻找二维码
    # ==========================

    def needs_qr_search(self):

        return (

            self.state in (
                FIND_BOX,
                BYPASS_QR16,
                BYPASS_QR14,
                BYPASS_QR17,
                SEEK_LEFT
            )

            and self.pending_turn is None

            and self.expected_qr is not None
        )


    # ==========================
    # 记录二维码识别失败
    # ==========================

    def register_qr_failure(self):

        self.qr_failures += 1

        print(
            f"Código não encontrado: "
            f"{self.expected_qr}. "
            f"Tentativa {self.qr_failures}/"
            f"{MAX_QR_FAILURES}."
        )

        if self.qr_failures >= MAX_QR_FAILURES:

            return self.fail(
                f"Não foi possível encontrar "
                f"{self.expected_qr}."
            )

        return True


    # ==========================
    # 停车后识别目标二维码
    # ==========================

    async def scan_expected_qr(
        self,
        client,
        robot,
        camera,
        cancelled=None
    ):

        if self.expected_qr is None:

            return None

        if self.pending_turn is not None:

            return None

        await robot.stop()

        # 必须靠近障碍物后才能识别
        # 避免远距离提前读取二维码

        if not robot.has_obstacle():

            return None

        await client.sleep(0.3)

        start = monotonic()

        confirmations = 0

        expected = self.expected_qr

        while monotonic() - start < SCAN_TIMEOUT:

            if cancelled and cancelled():

                return None

            frame = camera.read()

            if frame is None:

                confirmations = 0

                await client.sleep(SCAN_INTERVAL)

                continue

            detection = camera.detect_qr(frame)

            if (
                detection is not None
                and detection.get("id") == expected
            ):

                confirmations += 1

                if confirmations >= ALIGN_CONFIRMATIONS:

                    self.scan(expected)

                    return detection

            else:

                confirmations = 0

            await client.sleep(SCAN_INTERVAL)

        self.register_qr_failure()

        return None


    # ==========================
    # 寻找箱子左侧二维码
    # ==========================

    async def search_left(
        self,
        client,
        robot,
        camera,
        cancelled=None,
        clearance_confirmed=False
    ):

        if self.state != SEEK_LEFT:

            return False

        # QR17 的90度旋转必须先完成

        if self.pending_turn is not None:

            return False

        await robot.stop()

        # 如果箱子还没有到达近距离
        # 交给主程序继续前进

        if not robot.has_obstacle():

            return False

        # 先尝试直接识别
        # 不进行额外的无意义旋转

        detection = await self.scan_expected_qr(
            client,
            robot,
            camera,
            cancelled=cancelled
        )

        if detection is not None:

            return True

        if self.state == ERROR:

            return False

        # 识别失败时进行有限的小角度搜索
        # 不再进行360度无限寻找

        offsets = (
            ("RIGHT", SEARCH_ANGLE),
            ("LEFT", SEARCH_ANGLE),
            ("LEFT", SEARCH_ANGLE),
            ("RIGHT", SEARCH_ANGLE),
            ("RIGHT", SEARCH_ANGLE),
            ("LEFT", SEARCH_ANGLE)
        )

        for direction, angle in offsets:

            if self.search_attempts >= MAX_SEARCH_ATTEMPTS:

                break

            if cancelled and cancelled():

                await robot.stop()

                return False

            success = await robot.rotate(
                client,
                direction,
                angle=angle,
                cancelled=cancelled,
                clearance_confirmed=clearance_confirmed
            )

            if not success:

                return self.fail(
                    "Procura do lado esquerdo "
                    "bloqueada."
                )

            self.search_attempts += 1

            await robot.stop()

            await client.sleep(SCAN_INTERVAL)

            # 旋转后仍需要确认近距离

            if not robot.has_obstacle():

                continue

            frame = camera.read()

            if frame is None:

                continue

            detection = camera.detect_qr(frame)

            if detection is None:

                continue

            if detection.get("id") != "BOX_left":

                continue

            # 再次读取确认二维码

            await client.sleep(SCAN_INTERVAL)

            frame = camera.read()

            if frame is None:

                continue

            confirmation = camera.detect_qr(frame)

            if (
                confirmation is not None
                and confirmation.get("id") == "BOX_left"
            ):

                self.scan("BOX_left")

                return True

        return self.fail(
            "Lado esquerdo da caixa "
            "não encontrado."
        )


    # ==========================
    # 视觉对准箱子
    # ==========================

    async def align_box(
        self,
        client,
        robot,
        camera,
        cancelled=None,
        clearance_confirmed=False
    ):

        if self.state != ALIGN:

            return False

        self.set_message(
            "Alinhamento",
            "A alinhar o robô com a caixa."
        )

        self.align_confirmations = 0

        missing_frames = 0

        try:

            while self.align_attempts < MAX_ALIGN_ATTEMPTS:

                if cancelled and cancelled():

                    return False

                await robot.stop()

                await client.sleep(SCAN_INTERVAL)

                # 对准期间仍然要求靠近箱子

                if not robot.has_obstacle():

                    return self.fail(
                        "A caixa deixou de estar "
                        "na zona de proximidade."
                    )

                frame = camera.read()

                if frame is None:

                    detection = None

                else:

                    detection = camera.detect_qr(frame)

                if (
                    detection is None
                    or detection.get("id") != "BOX_left"
                ):

                    missing_frames += 1

                    self.align_confirmations = 0

                    if missing_frames >= 5:

                        return self.fail(
                            "Código da caixa perdido "
                            "durante o alinhamento."
                        )

                    continue

                missing_frames = 0

                error = float(
                    detection["error_x"]
                )

                # 二维码位于图像中心附近

                if abs(error) <= ALIGN_TOLERANCE:

                    self.align_confirmations += 1

                    if (
                        self.align_confirmations
                        >= ALIGN_CONFIRMATIONS
                    ):

                        self.state = CHECK_PUSH

                        print(
                            "Código QR centrado."
                        )

                        return True

                    continue

                self.align_confirmations = 0

                # 根据二维码偏移方向进行小角度旋转

                direction = (
                    "RIGHT"
                    if error > 0
                    else "LEFT"
                )

                success = await robot.rotate(
                    client,
                    direction,
                    angle=ALIGN_ANGLE,
                    cancelled=cancelled,
                    clearance_confirmed=clearance_confirmed
                )

                self.align_attempts += 1

                if not success:

                    return self.fail(
                        "Falha durante o alinhamento."
                    )

            return self.fail(
                "Limite de alinhamento atingido."
            )

        finally:

            await robot.stop()


    # ==========================
    # 确认推动条件
    # ==========================

    def aligned(self, confirmed=False):

        if self.state != CHECK_PUSH:

            return False

        if not confirmed:

            return False

        if self.align_confirmations < ALIGN_CONFIRMATIONS:

            return False

        self.state = PUSH

        self.set_message(
            "Caixa encontrada",
            "O robô vai empurrar a caixa "
            "para ativar o mecanismo."
        )

        return True


    # ==========================
    # 获取推箱子进度
    # ==========================

    def get_push_elapsed(self):

        if (
            self.state == PUSH
            and self.push_started_at is not None
        ):

            return min(
                self.push_duration,
                monotonic() - self.push_started_at
            )

        return self.push_elapsed


    def get_push_progress(self):

        if self.push_duration <= 0:

            return 0.0

        return min(
            1.0,
            self.get_push_elapsed()
            / self.push_duration
        )


    def get_push_remaining(self):

        return max(
            0.0,
            self.push_duration
            - self.get_push_elapsed()
        )


    # ==========================
    # 执行推箱子任务
    # ==========================

    async def push(
        self,
        client,
        robot,
        cancelled=None,
        clearance_confirmed=False
    ):

        if self.state != PUSH:

            return False

        if self.push_completed:

            return False

        if not clearance_confirmed:

            return self.fail(
                "Condições de movimento "
                "não confirmadas."
            )

        if cancelled and cancelled():

            await robot.stop()

            return False

        self.push_started_at = monotonic()

        self.push_elapsed = 0.0

        self.set_message(
            "A empurrar a caixa",
            f"Tempo máximo: "
            f"{self.push_duration:.0f} segundos."
        )

        try:

            # 实际电机控制交给 robot.py
            # robot.py 必须使用40秒推动参数

            success = await robot.push_box(
                client,
                aligned=True,
                clearance_confirmed=clearance_confirmed,
                cancelled=cancelled
            )

            self.push_elapsed = (
                monotonic() - self.push_started_at
            )

            self.push_started_at = None

            # 推动后实际位置存在误差

            self.relocalization_required = True

            if not success:

                return self.fail(
                    "Movimento da caixa interrompido."
                )

            # 防止旧版 robot.py 只推动0.8秒
            # 却被错误判断为任务完成

            if self.push_elapsed < self.push_duration - 0.5:

                return self.fail(
                    "Tempo de movimento insuficiente."
                )

            self.push_completed = True

            self.state = VERIFY

            print(
                f"Movimento terminado: "
                f"{self.push_elapsed:.1f} segundos."
            )

            return True

        except Exception:

            self.relocalization_required = True

            self.fail(
                "Erro durante o movimento da caixa."
            )

            raise

        finally:

            if self.push_started_at is not None:

                self.push_elapsed = (
                    monotonic()
                    - self.push_started_at
                )

                self.push_started_at = None

            await robot.stop()


    # ==========================
    # 验证推动任务
    # ==========================

    def verify(
        self,
        success,
        mechanism_confirmed=False
    ):

        if self.state != VERIFY:

            return False

        if not success:

            return self.fail(
                "Falha na deslocação da caixa."
            )

        if not self.push_completed:

            return self.fail(
                "Movimento da caixa incompleto."
            )

        # 箱子位置为逻辑估计
        # 不是传感器测量得到的坐标

        self.box_moved = True

        self.box_position = BOX_FINAL

        self.mechanism_confirmed = bool(
            mechanism_confirmed
        )

        # 没有实体机关反馈时
        # 按游戏规则发放虚拟钥匙

        self.simulated_key = (
            not self.mechanism_confirmed
        )

        self.has_key = True

        self.state = KEY_OBTAINED

        self.set_message(
            "Chave obtida!",
            "O mecanismo foi concluído. "
            "Procura agora a saída."
        )

        if self.simulated_key:

            print(
                "Chave virtual atribuída "
                "pela regra temporal do jogo."
            )

        return True


    # ==========================
    # 同步箱子与钥匙状态到地图
    # ==========================

    def sync_map(
        self,
        fog_map,
        navigation=None
    ):

        if not self.box_moved:

            return False

        if not self.has_key:

            return False

        # 先清除旧规划路径

        fog_map.set_planned_path([])

        # 更新箱子的逻辑位置

        if fog_map.get_box_position() != BOX_FINAL:

            success = fog_map.update_box_position(
                BOX_FINAL
            )

            if not success:

                return self.fail(
                    "Não foi possível atualizar "
                    "a posição da caixa."
                )

        # 将钥匙同步到地图系统

        if not fog_map.has_key:

            fog_map.obtain_key()

        if not fog_map.has_key:

            return self.fail(
                "Não foi possível registar "
                "a chave no mapa."
            )

        # 推箱子后不能直接认为机器人
        # 已经准确到达指定坐标

        if navigation is not None:

            navigation.invalidate_position()

        # 如果地图模块提供定位失效接口
        # 同步地图中的定位状态

        invalidate = getattr(
            fog_map,
            "invalidate_position",
            None
        )

        if callable(invalidate):

            invalidate()

        self.relocalization_required = True

        print(
            "Posição estimada da caixa: "
            f"{BOX_FINAL}."
        )

        print(
            "Mapa e chave atualizados."
        )

        return True


    # ==========================
    # 开始后退离开箱子
    # ==========================

    def begin_retreat(self):

        if self.state != KEY_OBTAINED:

            return False

        self.state = RETREAT

        self.retreat_attempts = 0

        self.set_message(
            "Afastamento",
            "A afastar o robô da caixa."
        )

        return True


    # ==========================
    # 后退离开箱子
    # ==========================

    async def retreat_from_box(
        self,
        client,
        robot,
        cancelled=None
    ):

        if self.state != RETREAT:

            return False

        try:

            while self.retreat_attempts < MAX_RETREAT_ATTEMPTS:

                if cancelled and cancelled():

                    return False

                if robot.has_rear_obstacle():

                    return self.fail(
                        "Passagem traseira bloqueada."
                    )

                success = await robot.retreat(
                    client,
                    duration=RETREAT_DURATION,
                    cancelled=cancelled
                )

                self.retreat_attempts += 1

                if not success:

                    return self.fail(
                        "Não foi possível afastar "
                        "o robô da caixa."
                    )

                # 确认前方不再处于近距离阻挡状态

                if not robot.has_obstacle():

                    self.state = RELOCALIZING

                    self.relocalization_required = True

                    print(
                        "Robô afastado da caixa."
                    )

                    return True

            return self.fail(
                "Não foi possível obter "
                "espaço suficiente."
            )

        finally:

            await robot.stop()


    # ==========================
    # 重新定位后的状态更新
    # ==========================

    def confirm_relocalization(
        self,
        position=None
    ):

        if self.state != RELOCALIZING:

            return False

        if position is None:

            return False

        self.relocalization_required = False

        self.state = FIND_EXIT

        self.active = False

        self.set_message(
            "Localização recuperada",
            "A calcular um novo caminho "
            "para a saída."
        )

        print(
            f"Posição recuperada: {position}"
        )

        return True


    # ==========================
    # 判断是否可以开始出口探索
    # ==========================

    def can_search_exit(self):

        return (

            self.has_key

            and self.box_moved

            and not self.relocalization_required

            and self.state in (
                FIND_EXIT,
                DONE
            )
        )


    # ==========================
    # 完成机关任务
    # ==========================

    def finish(self):

        if not self.can_search_exit():

            return False

        self.state = DONE

        self.active = False

        self.completed = True

        self.expected_qr = None

        self.pending_turn = None

        print(
            "Mecanismo concluído."
        )

        return True


    # ==========================
    # 获取当前机关状态
    # ==========================

    def get_state(self):

        return self.state


    # ==========================
    # 判断机关是否正在执行
    # ==========================

    def is_active(self):

        return self.active


    # ==========================
    # 判断机关是否已经完成
    # ==========================

    def is_completed(self):

        return self.completed


    # ==========================
    # 判断是否出现错误
    # ==========================

    def has_error(self):

        return self.state == ERROR


    # ==========================
    # 获取钥匙状态
    # ==========================

    def get_key_status(self):

        return self.has_key


    # ==========================
    # 获取机关二维码完成进度
    # ==========================

    def get_qr_progress(self):

        return (
            len(self.scanned_qrs)
            / len(PUZZLE_SEQUENCE)
        )


    # ==========================
    # 获取机关整体进度
    # ==========================

    def get_progress(self):

        qr_progress = (
            self.get_qr_progress() * 0.6
        )

        push_progress = (
            self.get_push_progress() * 0.3
        )

        key_progress = (
            0.05 if self.has_key else 0.0
        )

        final_progress = (
            0.05 if self.completed else 0.0
        )

        return min(
            1.0,

            qr_progress

            + push_progress

            + key_progress

            + final_progress
        )


    # ==========================
    # 获取机关二维码记录
    # ==========================

    def get_qr_history(self):

        return list(self.qr_history)


    # ==========================
    # 获取完整机关状态
    # 提供给 ui.py
    # ==========================

    def get_status(self):

        return {

            "state": self.state,

            "active": self.active,

            "completed": self.completed,

            "has_key": self.has_key,

            "box_moved": self.box_moved,

            "box_position": self.box_position,

            "box_final_position": self.box_final_position,

            "last_qr": self.last_qr,

            "expected_qr": self.expected_qr,

            "scanned_qrs": list(self.qr_history),

            "pending_turn": self.get_pending_turn(),

            "search_attempts": self.search_attempts,

            "align_attempts": self.align_attempts,

            "qr_failures": self.qr_failures,

            "push_duration": self.push_duration,

            "push_elapsed": self.get_push_elapsed(),

            "push_remaining": self.get_push_remaining(),

            "push_progress": self.get_push_progress(),

            "push_completed": self.push_completed,

            "mechanism_confirmed": self.mechanism_confirmed,

            "simulated_key": self.simulated_key,

            "relocalization_required": (
                self.relocalization_required
            ),

            "progress": self.get_progress(),

            "message": self.message,

            "message_title": self.message_title,

            "message_revision": self.message_revision,

            "error": self.error_message
        }


    # ==========================
    # 重置机关任务
    # ==========================

    def reset(self):

        self.__init__()

        print(
            "Mecanismo reiniciado."
        )