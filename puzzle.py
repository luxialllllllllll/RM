# ==========================
# 谜题参数
# ==========================

MAX_SEARCH_ATTEMPTS = 24
MAX_ALIGN_ATTEMPTS = 20

SEARCH_ANGLE = 15
ALIGN_ANGLE = 5

ALIGN_TOLERANCE = 0.08


class Puzzle:

    def __init__(self):

        self.state = "IDLE"

        self.has_key = False
        self.box_moved = False

        self.search_attempts = 0
        self.align_attempts = 0

    # ==========================
    # 二维码事件
    # ==========================

    def scan(self, qr):

        if qr == "BOX_right":

            if self.state == "IDLE":

                self.state = "BYPASS"

                print("Lado direito da caixa detetado.")

        elif qr == "QR17":

            if self.state == "BYPASS":

                self.state = "SEEK_LEFT"

                print("Zona de procura alcançada.")

        elif qr == "BOX_left":

            if self.state == "SEEK_LEFT":

                self.state = "ALIGN"

                print("Lado esquerdo da caixa detetado.")

        elif qr == "QR13":

            if (
                self.state == "FIND_KEY"
                and self.box_moved
            ):

                self.has_key = True

                self.state = "DONE"

                print("Chave obtida!")

        return self.state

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

        if self.state != "SEEK_LEFT":

            return False

        while self.search_attempts < MAX_SEARCH_ATTEMPTS:

            if cancelled and cancelled():

                await robot.stop()

                return False

            frame = camera.read()

            detection = camera.detect_qr(frame)

            if detection is not None:

                if detection["id"] == "BOX_left":

                    self.scan("BOX_left")

                    return True

            success = await robot.rotate(
                client,
                "RIGHT",
                angle=SEARCH_ANGLE,
                cancelled=cancelled,
                clearance_confirmed=clearance_confirmed
            )

            if not success:

                self.state = "ERROR"

                return False

            self.search_attempts += 1

        self.state = "ERROR"

        print("Lado esquerdo não encontrado.")

        return False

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

        if self.state != "ALIGN":

            return False

        while self.align_attempts < MAX_ALIGN_ATTEMPTS:

            if cancelled and cancelled():

                await robot.stop()

                return False

            frame = camera.read()

            detection = camera.detect_qr(frame)

            if detection is None:

                self.state = "SEEK_LEFT"

                return False

            if detection["id"] != "BOX_left":

                self.state = "SEEK_LEFT"

                return False

            error = detection["error_x"]

            if abs(error) <= ALIGN_TOLERANCE:

                # 居中不代表距离及接触角度已经正确
                self.state = "CHECK_PUSH"

                print("Código QR centrado.")

                return True

            direction = (
                "RIGHT" if error > 0 else "LEFT"
            )

            success = await robot.rotate(
                client,
                direction,
                angle=ALIGN_ANGLE,
                cancelled=cancelled,
                clearance_confirmed=clearance_confirmed
            )

            if not success:

                self.state = "ERROR"

                return False

            self.align_attempts += 1

        self.state = "ERROR"

        return False

    # ==========================
    # 确认推动条件
    # ==========================

    def aligned(self, confirmed=False):

        if self.state != "CHECK_PUSH":

            return False

        if not confirmed:

            return False

        self.state = "PUSH"

        return True

    # ==========================
    # 执行推动
    # ==========================

    async def push(
        self,
        client,
        robot,
        cancelled=None,
        clearance_confirmed=False
    ):

        if self.state != "PUSH":

            return False

        success = await robot.push_box(
            client,
            aligned=True,
            clearance_confirmed=clearance_confirmed,
            cancelled=cancelled
        )

        if success:

            self.state = "VERIFY"

        else:

            self.state = "ERROR"

        return success

    # ==========================
    # 验证箱子是否成功移动
    # ==========================

    def verify(self, success):

        if self.state != "VERIFY":

            return False

        if success:

            self.box_moved = True

            self.state = "FIND_KEY"

            print("Caixa deslocada.")

        else:

            self.state = "ERROR"

            print("Falha na deslocação da caixa.")

        return success

    def get_state(self):

        return self.state

    def reset(self):

        self.__init__()