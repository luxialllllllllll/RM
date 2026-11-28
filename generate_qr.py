import json
from pathlib import Path

import qrcode

from maze import QR_POSITIONS
from clues import CLUES


# ==========================
# 二维码输出配置
# ==========================

OUTPUT_DIR = Path(__file__).resolve().parent / "qrcodes"

BOX_SIZE = 12

BORDER = 4


# ==========================
# 创建二维码
# ==========================

def generate_qr(content, filename):

    qr = qrcode.QRCode(

        version=None,

        error_correction=(
            qrcode.constants.ERROR_CORRECT_M
        ),

        box_size=BOX_SIZE,

        border=BORDER
    )

    qr.add_data(content)

    qr.make(fit=True)

    image = qr.make_image(

        fill_color="black",

        back_color="white"
    )

    path = OUTPUT_DIR / filename

    image.save(path)

    print(
        f"Código QR criado: {path.name}"
    )


# ==========================
# 创建固定二维码内容
# ==========================

def create_payload(qr_id):

    payload = {
        "id": qr_id
    }

    clue = CLUES.get(qr_id)

    if isinstance(clue, dict):

        payload.update(clue)

    elif isinstance(clue, str):

        payload["message"] = clue

    # 防止线索覆盖二维码编号
    payload["id"] = qr_id

    # 钥匙二维码
    if qr_id == "QR13":

        payload["type"] = "KEY"

        payload["message"] = (
            "Encontraste a chave!"
        )

    # 出口二维码
    elif qr_id == "QR15":

        payload["type"] = "EXIT"

        payload["message"] = (
            "Saída encontrada."
        )

    else:

        payload.setdefault(
            "type",
            "CLUE"
        )

    return json.dumps(
        payload,
        ensure_ascii=False,
        separators=(",", ":")
    )


# ==========================
# 生成全部二维码
# ==========================

def main():

    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True
    )

    # 生成固定地图二维码
    for qr_id in QR_POSITIONS:

        payload = create_payload(qr_id)

        generate_qr(
            payload,
            f"{qr_id}.png"
        )

    # 箱子左侧二维码
    generate_qr(
        "BOX_left",
        "BOX_left.png"
    )

    # 箱子右侧二维码
    generate_qr(
        "BOX_right",
        "BOX_right.png"
    )

    print(
        "\nTodos os códigos QR foram criados."
    )

    print(
        f"Pasta: {OUTPUT_DIR}"
    )


if __name__ == "__main__":

    main()