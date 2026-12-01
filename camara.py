import cv2
import numpy as np

from threading import Thread, Lock, Event
from time import monotonic

from maze import QR_POSITIONS
from clues import decode, get_clue


# ==========================
# 摄像头参数
# ==========================

CAMERA_ID = 0

CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 30

CAMERA_TIMEOUT = 5.0
FRAME_MAX_AGE = 1.0

CAMERA_RETRY_INTERVAL = 0.05

MAX_READ_FAILURES = 30


# ==========================
# 二维码识别参数
# ==========================

QR_CONFIRMATIONS = 2

QR_SCAN_TIMEOUT = 5.0
QR_SCAN_INTERVAL = 0.2

# 最小二维码面积比例
# 只用于过滤过小或不稳定的识别结果
# 不作为机器人停车距离的判断条件

QR_MIN_AREA_RATIO = 0.0

ALIGN_TOLERANCE = 0.08


# ==========================
# 箱子二维码
# ==========================

BOX_CODES = {
    "BOX_left",
    "BOX_right"
}


# ==========================
# 有效二维码
# ==========================

VALID_QRS = (
    set(QR_POSITIONS.keys())
    | BOX_CODES
)


class Camera:

    def __init__(self, camera_id=CAMERA_ID):

        self.camera_id = camera_id

        # 摄像头对象

        self.cap = cv2.VideoCapture(
            camera_id,
            cv2.CAP_DSHOW
        )

        if not self.cap.isOpened():

            self.cap.release()

            raise RuntimeError(
                "Não foi possível abrir a câmara."
            )

        # 设置摄像头参数

        self.cap.set(
            cv2.CAP_PROP_FRAME_WIDTH,
            CAMERA_WIDTH
        )

        self.cap.set(
            cv2.CAP_PROP_FRAME_HEIGHT,
            CAMERA_HEIGHT
        )

        self.cap.set(
            cv2.CAP_PROP_FPS,
            CAMERA_FPS
        )

        self.cap.set(
            cv2.CAP_PROP_BUFFERSIZE,
            1
        )

        # 二维码检测器

        self.detector = cv2.QRCodeDetector()

        # 摄像头线程控制

        self.lock = Lock()

        self.stop_event = Event()

        self.frame_event = Event()

        self.running = True

        self.closed = False

        # 最新画面

        self.latest_frame = None

        self.latest_frame_time = None

        self.frame_id = 0

        # 摄像头状态

        self.read_failures = 0

        self.total_frames = 0

        self.error_message = None

        # 二维码识别状态

        self.last_detection = None

        self.last_qr_id = None

        self.confirmed_qr = None

        self.confirmation_count = 0

        self.last_confirmation_frame_id = None

        self.scan_started_at = None

        self.scan_count = 0

        self.successful_scans = 0

        # 启动摄像头读取线程

        self.thread = Thread(
            target=self.capture_loop,
            daemon=True
        )

        self.thread.start()

        # 等待第一帧画面

        if not self.frame_event.wait(
            timeout=CAMERA_TIMEOUT
        ):

            self.close()

            raise RuntimeError(
                "A câmara não está a enviar imagens."
            )

        if not self.is_available():

            self.close()

            raise RuntimeError(
                "Não foi possível receber "
                "imagens da câmara."
            )

        print("Câmara inicializada.")

        print(
            f"Dispositivo da câmara: "
            f"{self.camera_id}"
        )


    # ==========================
    # 摄像头后台读取线程
    # ==========================

    def capture_loop(self):

        try:

            while not self.stop_event.is_set():

                try:

                    success, frame = self.cap.read()

                except cv2.error:

                    success = False

                    frame = None

                if (
                    not success
                    or frame is None
                    or frame.size == 0
                ):

                    with self.lock:

                        self.read_failures += 1

                        failures = self.read_failures

                    if failures >= MAX_READ_FAILURES:

                        with self.lock:

                            self.error_message = (
                                "Ligação à câmara perdida."
                            )

                    self.stop_event.wait(
                        CAMERA_RETRY_INTERVAL
                    )

                    continue

                # 保存最新画面
                # 不在后台线程中识别二维码

                with self.lock:

                    self.latest_frame = frame

                    self.latest_frame_time = monotonic()

                    self.frame_id += 1

                    self.total_frames += 1

                    self.read_failures = 0

                    self.error_message = None

                self.frame_event.set()

        except Exception as error:

            with self.lock:

                self.error_message = str(error)

            print(
                f"Erro da câmara: {error}"
            )

        finally:

            self.cap.release()

            self.running = False

            self.frame_event.set()


    # ==========================
    # 判断摄像头是否正常
    # ==========================

    def is_available(self):

        if self.closed:

            return False

        if not self.running:

            return False

        with self.lock:

            if self.latest_frame is None:

                return False

            if self.latest_frame_time is None:

                return False

            if self.read_failures >= MAX_READ_FAILURES:

                return False

            age = (
                monotonic()
                - self.latest_frame_time
            )

        return age <= FRAME_MAX_AGE


    # ==========================
    # 获取最新画面及编号
    # ==========================

    def read_with_id(self):

        if self.closed or not self.running:

            return None, None

        with self.lock:

            if self.latest_frame is None:

                return None, None

            if self.latest_frame_time is None:

                return None, None

            if self.read_failures >= MAX_READ_FAILURES:

                return None, None

            age = (
                monotonic()
                - self.latest_frame_time
            )

            # 禁止使用过期画面

            if age > FRAME_MAX_AGE:

                return None, None

            return (
                self.latest_frame.copy(),
                self.frame_id
            )


    # ==========================
    # 获取摄像头画面
    # 保留原来的接口
    # ==========================

    def read(self):

        frame, _ = self.read_with_id()

        return frame


    # ==========================
    # 获取最新画面编号
    # ==========================

    def get_frame_id(self):

        with self.lock:

            return self.frame_id


    # ==========================
    # 获取画面延迟
    # ==========================

    def get_frame_age(self):

        with self.lock:

            if self.latest_frame_time is None:

                return float("inf")

            return (
                monotonic()
                - self.latest_frame_time
            )


    # ==========================
    # 解析二维码内容
    # ==========================

    def parse_qr(self, raw):

        if not isinstance(raw, str):

            return None

        raw = raw.strip()

        if not raw:

            return None

        # 使用 clues.py 中统一的解析接口
        # 支持普通字符串及 JSON 格式

        qr_id = decode(raw)

        if qr_id is None:

            return None

        if qr_id not in VALID_QRS:

            return None

        # 使用本地定义的二维码信息
        # 不直接信任二维码中的任意运动指令

        clue = get_clue(qr_id)

        if clue is None:

            return {
                "id": qr_id
            }

        return {
            **clue,
            "id": qr_id
        }


    # ==========================
    # 检查图像是否有效
    # ==========================

    def is_valid_frame(self, frame):

        if frame is None:

            return False

        if not isinstance(frame, np.ndarray):

            return False

        if frame.size == 0:

            return False

        if frame.ndim not in (2, 3):

            return False

        height, width = frame.shape[:2]

        return height > 0 and width > 0


    # ==========================
    # 计算二维码几何信息
    # ==========================

    def build_detection(
        self,
        frame,
        raw,
        points
    ):

        payload = self.parse_qr(raw)

        if payload is None:

            return None

        if points is None:

            return None

        try:

            corners = np.asarray(
                points,
                dtype=np.float32
            ).reshape(-1, 2)

        except (ValueError, TypeError):

            return None

        if len(corners) != 4:

            return None

        if not np.all(np.isfinite(corners)):

            return None

        height, width = frame.shape[:2]

        # 二维码中心坐标

        center_x = float(
            corners[:, 0].mean()
        )

        center_y = float(
            corners[:, 1].mean()
        )

        # 二维码在画面中的面积

        area = abs(
            cv2.contourArea(corners)
        )

        if area <= 0:

            return None

        area_ratio = area / (width * height)

        # 计算水平和垂直偏移

        error_x = (
            center_x - width / 2
        ) / (width / 2)

        error_y = (
            center_y - height / 2
        ) / (height / 2)

        # 二维码四条边的长度

        top_width = float(
            np.linalg.norm(
                corners[1] - corners[0]
            )
        )

        bottom_width = float(
            np.linalg.norm(
                corners[2] - corners[3]
            )
        )

        left_height = float(
            np.linalg.norm(
                corners[3] - corners[0]
            )
        )

        right_height = float(
            np.linalg.norm(
                corners[2] - corners[1]
            )
        )

        qr_width = (
            top_width + bottom_width
        ) / 2

        qr_height = (
            left_height + right_height
        ) / 2

        # 二维码外观形变
        # 仅作为辅助视觉信息

        horizontal_skew = (
            abs(left_height - right_height)
            / max(
                left_height,
                right_height,
                1.0
            )
        )

        vertical_skew = (
            abs(top_width - bottom_width)
            / max(
                top_width,
                bottom_width,
                1.0
            )
        )

        return {

            "id": payload["id"],

            "payload": payload,

            "raw": raw,

            "center_x": center_x,

            "center_y": center_y,

            "frame_width": width,

            "frame_height": height,

            "error_x": float(error_x),

            "error_y": float(error_y),

            "area": float(area),

            "area_ratio": float(area_ratio),

            "qr_width": qr_width,

            "qr_height": qr_height,

            "horizontal_skew": horizontal_skew,

            "vertical_skew": vertical_skew,

            "corners": corners,

            "timestamp": monotonic(),

            "centered": (
                abs(error_x) <= ALIGN_TOLERANCE
            ),

            "is_box": (
                payload["id"] in BOX_CODES
            )
        }


    # ==========================
    # 识别画面中的二维码
    # 支持同时识别多个二维码
    # ==========================

    def detect_all_qrs(self, frame):

        if not self.is_valid_frame(frame):

            return []

        detections = []

        # 优先尝试多二维码识别

        try:

            if hasattr(
                self.detector,
                "detectAndDecodeMulti"
            ):

                success, decoded, points, _ = (
                    self.detector.detectAndDecodeMulti(
                        frame
                    )
                )

                if success and points is not None:

                    for raw, corners in zip(
                        decoded,
                        points
                    ):

                        if not raw:

                            continue

                        detection = (
                            self.build_detection(
                                frame,
                                raw,
                                corners
                            )
                        )

                        if detection is not None:

                            detections.append(
                                detection
                            )

        except (cv2.error, ValueError):

            pass

        # 多二维码识别失败时
        # 使用普通二维码识别

        if not detections:

            try:

                raw, points, _ = (
                    self.detector.detectAndDecode(
                        frame
                    )
                )

                if raw and points is not None:

                    detection = (
                        self.build_detection(
                            frame,
                            raw,
                            points
                        )
                    )

                    if detection is not None:

                        detections.append(
                            detection
                        )

            except (cv2.error, ValueError):

                return []

        # 面积较大的二维码优先

        detections.sort(
            key=lambda item: item["area_ratio"],
            reverse=True
        )

        return detections


    # ==========================
    # 获取二维码详细信息
    # 保留原来的接口
    # ==========================

    def detect_qr(
        self,
        frame,
        expected=None,
        min_area_ratio=QR_MIN_AREA_RATIO
    ):

        detections = self.detect_all_qrs(
            frame
        )

        for detection in detections:

            # 如果指定目标二维码
            # 忽略其他二维码

            if expected is not None:

                if detection["id"] != expected:

                    continue

            # 过滤面积过小的二维码

            if (
                detection["area_ratio"]
                < min_area_ratio
            ):

                continue

            self.last_detection = detection

            return detection

        self.last_detection = None

        return None


    # ==========================
    # 重置连续识别状态
    # ==========================

    def reset_confirmation(self):

        self.last_qr_id = None

        self.confirmed_qr = None

        self.confirmation_count = 0

        self.last_confirmation_frame_id = None

        self.last_detection = None


    # ==========================
    # 连续识别确认
    # ==========================

    def confirm_detection(
        self,
        detection,
        frame_id=None,
        required=QR_CONFIRMATIONS
    ):

        if required < 1:

            raise ValueError(
                "Número de confirmações inválido."
            )

        # 同一帧画面不能重复计算

        if frame_id is not None:

            if (
                frame_id
                == self.last_confirmation_frame_id
            ):

                return None

            self.last_confirmation_frame_id = (
                frame_id
            )

        if detection is None:

            self.last_qr_id = None

            self.confirmation_count = 0

            self.confirmed_qr = None

            return None

        qr_id = detection.get("id")

        if qr_id not in VALID_QRS:

            self.last_qr_id = None

            self.confirmation_count = 0

            self.confirmed_qr = None

            return None

        # 连续识别相同二维码

        if qr_id == self.last_qr_id:

            self.confirmation_count += 1

        else:

            self.last_qr_id = qr_id

            self.confirmation_count = 1

            self.confirmed_qr = None

        if self.confirmation_count >= required:

            self.confirmed_qr = qr_id

            return detection

        return None


    # ==========================
    # 停车后识别二维码
    # ==========================

    async def scan_near_qr(
        self,
        client,
        robot,
        expected=None,
        timeout=QR_SCAN_TIMEOUT,
        interval=QR_SCAN_INTERVAL,
        confirmations=QR_CONFIRMATIONS,
        cancelled=None,
        min_area_ratio=QR_MIN_AREA_RATIO
    ):

        # 首先停止机器人

        await robot.stop()

        self.reset_confirmation()

        if timeout <= 0 or interval <= 0:

            raise ValueError(
                "Parâmetros de leitura inválidos."
            )

        if expected is not None:

            if expected not in VALID_QRS:

                raise ValueError(
                    "Código QR desconhecido."
                )

        # 只有接近障碍物才允许识别

        if not robot.is_close_to_wall():

            print(
                "Código QR fora da zona "
                "de proximidade."
            )

            return None

        if cancelled and cancelled():

            return None

        # 停车后等待画面稳定

        await client.sleep(0.3)

        # 等待停车后产生的新画面

        initial_frame_id = self.get_frame_id()

        self.scan_started_at = monotonic()

        self.scan_count += 1

        print(
            "A procurar um código QR..."
        )

        if expected is not None:

            print(
                f"Código esperado: {expected}"
            )

        try:

            while (
                monotonic() - self.scan_started_at
                < timeout
            ):

                if cancelled and cancelled():

                    return None

                if not self.is_available():

                    print(
                        "Imagem da câmara indisponível."
                    )

                    return None

                # 扫描过程中保持停车
                # 并继续检查近距离条件

                if not robot.is_close_to_wall():

                    print(
                        "Condição de proximidade perdida."
                    )

                    return None

                frame, frame_id = (
                    self.read_with_id()
                )

                if frame is None:

                    await client.sleep(interval)

                    continue

                # 忽略停车之前的画面

                if frame_id <= initial_frame_id:

                    await client.sleep(interval)

                    continue

                # 忽略已经处理过的画面

                if (
                    frame_id
                    == self.last_confirmation_frame_id
                ):

                    await client.sleep(interval)

                    continue

                detection = self.detect_qr(
                    frame,
                    expected=expected,
                    min_area_ratio=min_area_ratio
                )

                confirmed = (
                    self.confirm_detection(
                        detection,
                        frame_id=frame_id,
                        required=confirmations
                    )
                )

                if confirmed is not None:

                    self.successful_scans += 1

                    print(
                        f"Código QR confirmado: "
                        f"{confirmed['id']}"
                    )

                    return confirmed

                await client.sleep(interval)

            print(
                "Nenhum código QR confirmado."
            )

            return None

        finally:

            self.scan_started_at = None

            await robot.stop()


    # ==========================
    # 保留原来的扫码接口
    # ==========================

    def scan_qr(self, frame):

        result = self.detect_qr(frame)

        if result is None:

            return None

        print(
            f"Código QR: {result['id']}"
        )

        return result["id"]


    # ==========================
    # 判断二维码是否居中
    # ==========================

    def is_centered(
        self,
        detection,
        tolerance=ALIGN_TOLERANCE
    ):

        if detection is None:

            return False

        error = detection.get("error_x")

        if error is None:

            return False

        if not np.isfinite(error):

            return False

        return abs(error) <= tolerance


    # ==========================
    # 获取视觉对准方向
    # ==========================

    def get_alignment_direction(
        self,
        detection,
        tolerance=ALIGN_TOLERANCE
    ):

        if detection is None:

            return None

        if detection.get("id") != "BOX_left":

            return None

        if self.is_centered(
            detection,
            tolerance
        ):

            return "CENTERED"

        error = detection.get("error_x")

        if error is None:

            return None

        if not np.isfinite(error):

            return None

        if error > 0:

            return "RIGHT"

        return "LEFT"


    # ==========================
    # 判断是否识别到箱子左侧
    # ==========================

    def is_box_left(self, detection):

        return (
            detection is not None
            and detection.get("id") == "BOX_left"
        )


    # ==========================
    # 判断是否识别到箱子右侧
    # ==========================

    def is_box_right(self, detection):

        return (
            detection is not None
            and detection.get("id") == "BOX_right"
        )


    # ==========================
    # 获取二维码面积比例
    # ==========================

    def get_qr_area(self, detection):

        if detection is None:

            return 0.0

        return float(
            detection.get("area_ratio", 0.0)
        )


    # ==========================
    # 获取最近一次识别结果
    # ==========================

    def get_last_detection(self):

        return self.last_detection


    # ==========================
    # 获取连续识别次数
    # ==========================

    def get_confirmation_count(self):

        return self.confirmation_count


    # ==========================
    # 绘制摄像头中心辅助线
    # ==========================

    def draw_alignment(
        self,
        frame,
        tolerance=ALIGN_TOLERANCE
    ):

        if not self.is_valid_frame(frame):

            return frame

        height, width = frame.shape[:2]

        center_x = width // 2

        center_y = height // 2

        # 允许的中心偏移范围

        margin = int(
            width / 2 * tolerance
        )

        left_x = center_x - margin

        right_x = center_x + margin

        # 中心允许区域

        overlay = frame.copy()

        cv2.rectangle(
            overlay,
            (left_x, 0),
            (right_x, height - 1),
            (0, 180, 0),
            -1
        )

        cv2.addWeighted(
            overlay,
            0.12,
            frame,
            0.88,
            0,
            frame
        )

        # 中心竖线

        cv2.line(
            frame,
            (center_x, 0),
            (center_x, height - 1),
            (0, 255, 0),
            1
        )

        # 中心横线

        cv2.line(
            frame,
            (center_x - 20, center_y),
            (center_x + 20, center_y),
            (0, 255, 0),
            1
        )

        # 对准范围边界

        cv2.line(
            frame,
            (left_x, 0),
            (left_x, height - 1),
            (0, 180, 0),
            1
        )

        cv2.line(
            frame,
            (right_x, 0),
            (right_x, height - 1),
            (0, 180, 0),
            1
        )

        return frame


    # ==========================
    # 绘制二维码识别框
    # ==========================

    def draw_detection(
        self,
        frame,
        detection,
        show_alignment=False
    ):

        if not self.is_valid_frame(frame):

            return frame

        if show_alignment:

            frame = self.draw_alignment(
                frame
            )

        if detection is None:

            return frame

        # 避免绘制过期识别结果

        timestamp = detection.get("timestamp")

        if timestamp is not None:

            if (
                monotonic() - timestamp
                > FRAME_MAX_AGE
            ):

                return frame

        corners = detection.get("corners")

        if corners is None:

            return frame

        corners = np.asarray(
            corners,
            dtype=np.int32
        ).reshape(-1, 2)

        if len(corners) != 4:

            return frame

        # 判断二维码是否居中

        centered = self.is_centered(
            detection
        )

        if centered:

            color = (0, 255, 0)

        else:

            color = (0, 180, 255)

        # 绘制二维码边框

        cv2.polylines(
            frame,
            [corners],
            True,
            color,
            2
        )

        # 绘制二维码中心点

        center = (

            int(detection["center_x"]),

            int(detection["center_y"])
        )

        cv2.circle(
            frame,
            center,
            5,
            (0, 255, 255),
            -1
        )

        # 获取文字位置

        height, width = frame.shape[:2]

        text_x = max(
            5,
            min(
                int(corners[:, 0].min()),
                width - 10
            )
        )

        text_y = max(
            25,
            int(corners[:, 1].min()) - 10
        )

        # 显示二维码编号

        cv2.putText(
            frame,
            detection["id"],
            (text_x, text_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            color,
            2
        )

        # 显示二维码面积比例

        area = (
            detection["area_ratio"] * 100
        )

        cv2.putText(
            frame,
            f"Area: {area:.1f}%",
            (10, height - 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            1
        )

        # 显示水平偏移

        error_x = detection["error_x"]

        cv2.putText(
            frame,
            f"Desvio: {error_x:+.3f}",
            (10, height - 15),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            1
        )

        # 箱子视觉对准状态

        if detection["id"] == "BOX_left":

            direction = (
                self.get_alignment_direction(
                    detection
                )
            )

            messages = {

                "CENTERED": "Alinhado",

                "LEFT": "Rodar esquerda",

                "RIGHT": "Rodar direita"
            }

            message = messages.get(
                direction,
                ""
            )

            cv2.putText(
                frame,
                message,
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                color,
                2
            )

        return frame


    # ==========================
    # 获取摄像头状态
    # 提供给 UI 模块
    # ==========================

    def get_status(self):

        available = self.is_available()

        with self.lock:

            frame_id = self.frame_id

            total_frames = self.total_frames

            read_failures = self.read_failures

            error_message = self.error_message

            frame_time = self.latest_frame_time

        if frame_time is None:

            frame_age = None

        else:

            frame_age = (
                monotonic() - frame_time
            )

        return {

            "camera_id": self.camera_id,

            "available": available,

            "running": self.running,

            "closed": self.closed,

            "frame_id": frame_id,

            "total_frames": total_frames,

            "frame_age": frame_age,

            "read_failures": read_failures,

            "last_qr": self.last_qr_id,

            "confirmed_qr": self.confirmed_qr,

            "confirmation_count": (
                self.confirmation_count
            ),

            "scan_count": self.scan_count,

            "successful_scans": (
                self.successful_scans
            ),

            "scanning": (
                self.scan_started_at is not None
            ),

            "error": error_message
        }


    # ==========================
    # 关闭摄像头
    # ==========================

    def close(self):

        if self.closed:

            return

        self.closed = True

        self.stop_event.set()

        # 等待后台线程退出

        if self.thread.is_alive():

            self.thread.join(timeout=2.0)

        if self.thread.is_alive():

            print(
                "A aguardar o encerramento "
                "da câmara."
            )

        self.running = False

        with self.lock:

            self.latest_frame = None

            self.latest_frame_time = None

        self.reset_confirmation()

        print("Câmara encerrada.")