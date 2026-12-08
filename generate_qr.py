from pathlib import Path

import qrcode

from maze import QR_POSITIONS

from clues import CLUES


# ==========================
# 二维码输出配置
# ==========================

OUTPUT_DIR = Path(__file__).resolve().parent / "qrcodes"

BOX_SIZE = 24

BORDER = 4


# ==========================
# 箱子二维码
# ==========================

BOX_CODES = (
    "BOX_left",
    "BOX_right"
)


# ==========================
# 获取全部二维码编号
# ==========================

def get_all_qr_ids():

    return list(QR_POSITIONS.keys()) + list(BOX_CODES)


# ==========================
# 检查二维码线索配置
# ==========================

def validate_qrs():

    for qr_id in get_all_qr_ids():

        if qr_id not in CLUES:

            raise ValueError(
                f"Pista não definida: {qr_id}"
            )

    print("Configuração dos códigos QR validada.")

    return True


# ==========================
# 创建二维码内容
# ==========================

def create_payload(qr_id):

    if qr_id not in get_all_qr_ids():

        raise ValueError(
            f"Código QR desconhecido: {qr_id}"
        )

    # 统一使用 clues.py 中定义的内容
    # 不在这里重复定义机关线索

    # 只编码编号，完整提示和动作由本地 CLUES 提供。
    return qr_id


# ==========================
# 创建二维码图片
# ==========================

def generate_qr(content, filename):

    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True
    )

    qr = qrcode.QRCode(

        version=None,
        # QR19's automatic mask is not decoded reliably by our OpenCV build.
        mask_pattern=0 if content == "QR19" else None,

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

    return path


# ==========================
# 生成单个二维码
# ==========================

def generate_single_qr(qr_id):

    payload = create_payload(qr_id)

    return generate_qr(
        payload,
        f"{qr_id}.png"
    )


# ==========================
# 显示二维码信息
# ==========================

def print_qr_information(qr_id):

    clue = CLUES.get(qr_id, {})

    print(f"\nCódigo: {qr_id}")

    print(
        f"Tipo: {clue.get('type', '-')}"
    )

    print(
        f"Direção: {clue.get('direction', '-')}"
    )

    print(
        f"Ação: {clue.get('action', '-')}"
    )

    print(
        f"Mensagem: {clue.get('message', '-')}"
    )

    if clue.get("turn"):

        print(
            f"Rotação: {clue['turn']}"
        )

        print(
            f"Ângulo: {clue.get('angle', 90)} graus"
        )

    if clue.get("next_qr"):

        print(
            f"Próximo código: {clue['next_qr']}"
        )

    print(
        "Desbloqueio de região: "
        + (
            "Sim"
            if clue.get("unlock_region", False)
            else "Não"
        )
    )


# ==========================
# 检查旧版二维码文件
# ==========================

def check_old_qrs():

    valid_files = {
        f"{qr_id}.png"
        for qr_id in get_all_qr_ids()
    }

    old_files = []

    for path in OUTPUT_DIR.glob("*.png"):

        if path.name not in valid_files:

            old_files.append(path.name)

    if old_files:

        print(
            "\nAviso: foram encontrados "
            "ficheiros antigos."
        )

        for filename in sorted(old_files):

            print(f" - {filename}")

        print(
            "Estes ficheiros não fazem parte "
            "do mapa atual."
        )

    return old_files


# ==========================
# 生成全部二维码
# ==========================

def main():

    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True
    )

    validate_qrs()

    generated_files = []

    print("\nA criar os códigos QR do mapa...\n")

    # 生成固定地图二维码

    for qr_id in QR_POSITIONS:

        path = generate_single_qr(qr_id)

        generated_files.append(path)

    # 生成箱子左右两侧二维码

    print("\nA criar os códigos QR da caixa...\n")

    for qr_id in BOX_CODES:

        path = generate_single_qr(qr_id)

        generated_files.append(path)

    # 显示全部二维码对应的线索

    print("\nInformações dos códigos QR:")

    for qr_id in get_all_qr_ids():

        print_qr_information(qr_id)

    # 检查是否存在旧版二维码
    # 不自动删除用户已有的文件

    check_old_qrs()

    # 显示生成结果

    print("\n================================")

    print("Todos os códigos QR foram criados.")

    print(
        f"Total: {len(generated_files)}"
    )

    print(
        f"Pasta: {OUTPUT_DIR}"
    )

    print("================================")


if __name__ == "__main__":

    main()
