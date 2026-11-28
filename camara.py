import cv2
import json
import numpy as np

from maze import QR_POSITIONS

CAMERA_ID = 0

BOX_CODES = {
    "BOX_left",
    "BOX_right"
}


class Camera:

    def __init__(self, camera_id=CAMERA_ID):

        self.cap = cv2.VideoCapture(
            camera_id,
            cv2.CAP_DSHOW
        )

        if not self.cap.isOpened():

            self.cap.release()

            raise RuntimeError(
                "Não foi possível abrir a câmara."
            )

        self.detector = cv2.QRCodeDetector()

        print("Câmara inicializada.")

    # 获取摄像头画面
    def read(self):

        success, frame = self.cap.read()

        if not success:

            return None

        return frame

    # ==========================
    # 解析二维码内容
    # ==========================

    def parse_qr(self, raw):

        raw = raw.strip()

        if not raw:

            return None

        try:

            payload = json.loads(raw)

            if not isinstance(payload, dict):

                return None

        except json.JSONDecodeError:

            payload = {"id": raw}

        qr_id = payload.get("id")

        if not isinstance(qr_id, str):

            return None

        if qr_id not in QR_POSITIONS:

            if qr_id not in BOX_CODES:

                return None

        return payload

    # ==========================
    # 获取二维码详细信息
    # ==========================

    def detect_qr(self, frame):

        if frame is None:

            return None

        raw, points, _ = (
            self.detector.detectAndDecode(frame)
        )

        if not raw or points is None:

            return None

        payload = self.parse_qr(raw)

        if payload is None:

            return None

        corners = np.asarray(
            points,
            dtype=float
        ).reshape(-1, 2)

        center_x = float(
            corners[:, 0].mean()
        )

        center_y = float(
            corners[:, 1].mean()
        )

        height, width = frame.shape[:2]

        area = abs(
            cv2.contourArea(
                corners.astype(np.float32)
            )
        )

        return {
            "id": payload["id"],
            "payload": payload,
            "center_x": center_x,
            "center_y": center_y,
            "frame_width": width,
            "frame_height": height,
            "error_x": (
                center_x - width / 2
            ) / (width / 2),
            "area_ratio": area / (width * height),
            "corners": corners
        }

    # 保留旧接口兼容性
    def scan_qr(self, frame):

        result = self.detect_qr(frame)

        if result is None:

            return None

        print(f"Código QR: {result['id']}")

        return result["id"]

    # 判断二维码是否位于画面中心
    def is_centered(self, detection, tolerance=0.08):

        if detection is None:

            return False

        return abs(
            detection["error_x"]
        ) <= tolerance

    # 绘制二维码识别框
    def draw_detection(self, frame, detection):

        if detection is None:

            return frame

        corners = detection["corners"].astype(
            np.int32
        )

        cv2.polylines(
            frame,
            [corners],
            True,
            (0, 255, 0),
            2
        )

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

        cv2.putText(
            frame,
            detection["id"],
            center,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2
        )

        return frame

    def close(self):

        self.cap.release()