import json

from maze import QR_POSITIONS


# ==========================
# 二维码线索
# ==========================

CLUES = {

    # ==========================
    # 第一阶段：普通地图探索
    # ==========================

    "QR4": {
        "type": "DIRECTION_HINT",
        "direction": "EAST",
        "action": "EXPLORE",
        "unlock_region": True,
        "message": "Procura uma passagem a leste."
    },

    "QR5": {
        "type": "DIRECTION_HINT",
        "direction": "SOUTH",
        "action": "EXPLORE",
        "unlock_region": True,
        "message": "Procura a ligação pelo corredor inferior."
    },

    "QR6": {
        "type": "DIRECTION_HINT",
        "direction": "SOUTH",
        "action": "EXPLORE",
        "unlock_region": True,
        "message": "Este caminho não tem saída. Regressa ao cruzamento."
    },

    "QR7": {
        "type": "DIRECTION_HINT",
        "direction": "EAST",
        "action": "EXPLORE",
        "unlock_region": True,
        "message": "Procura uma passagem a leste."
    },

    "QR8": {
        "type": "DIRECTION_HINT",
        "direction": "NORTH",
        "action": "EXPLORE",
        "unlock_region": True,
        "message": "Explora para norte."
    },


    # ==========================
    # 第二阶段：发现机关
    # ==========================

    "QR13": {
        "type": "MECHANISM",
        "direction": "WEST",
        "action": "FIND_BOX",
        "turn": "LEFT",
        "angle": 90,
        "next_qr": "BOX_right",
        "unlock_region": False,
        "title": "Chave bloqueada!",
        "message": (
            "A chave está protegida por um mecanismo secreto. "
            "Encontra a caixa localizada à esquerda "
            "e ativa o mecanismo para desbloquear a chave."
        )
    },


    # ==========================
    # 第三阶段：发现箱子右侧
    # ==========================

    "BOX_right": {
        "type": "BOX",
        "direction": "SOUTH",
        "action": "BYPASS_BOX",
        "turn": "LEFT",
        "angle": 90,
        "next_qr": "QR16",
        "unlock_region": False,
        "title": "Caixa encontrada!",
        "message": (
            "Encontraste o lado direito da caixa. "
            "Vira 90 graus à esquerda e segue em frente "
            "para contornar a caixa pelo corredor inferior."
        )
    },


    # ==========================
    # 第四阶段：绕过箱子
    # ==========================

    "QR16": {
        "type": "PUZZLE_HINT",
        "direction": "WEST",
        "action": "BYPASS_BOX",
        "turn": "RIGHT",
        "angle": 90,
        "next_qr": "QR14",
        "unlock_region": False,
        "title": "Pista do mecanismo",
        "message": (
            "Vira 90 graus à direita e segue em frente "
            "até encontrares a próxima pista."
        )
    },

    "QR14": {
        "type": "PUZZLE_HINT",
        "direction": "NORTH",
        "action": "BYPASS_BOX",
        "turn": "RIGHT",
        "angle": 90,
        "next_qr": "QR17",
        "unlock_region": False,
        "title": "Estás perto do mecanismo!",
        "message": (
            "Vira 90 graus à direita e continua em frente. "
            "Estás perto do lado esquerdo da caixa."
        )
    },

    "QR17": {
        "type": "PUZZLE_HINT",
        "direction": "EAST",
        "action": "SEEK_BOX_LEFT",
        "turn": "RIGHT",
        "angle": 90,
        "next_qr": "BOX_left",
        "unlock_region": False,
        "title": "Última pista do mecanismo",
        "message": (
            "Roda 90 graus no sentido horário. "
            "O lado esquerdo da caixa encontra-se "
            "à tua frente."
        )
    },


    # ==========================
    # 第五阶段：推动箱子
    # ==========================

    "BOX_left": {
        "type": "PUSH_HINT",
        "direction": "EAST",
        "action": "ALIGN_AND_PUSH",
        "unlock_region": False,
        "title": "Mecanismo encontrado!",
        "message": (
            "Esta caixa faz parte do mecanismo secreto. "
            "Empurra a caixa até à posição de ativação "
            "para desbloquear a chave virtual."
        )
    },


    # ==========================
    # 第六阶段：寻找出口
    # ==========================

    "QR19": {
        "type": "EXIT_HINT",
        "direction": "EAST",
        "action": "FIND_EXIT",
        "next_qr": "QR15",
        "requires_key": True,
        "unlock_region": False,
        "title": "Caminho para a saída",
        "message": (
            "Com a chave obtida, segue pelo corredor para leste. "
            "Procura QR15 para validar a chave e sair do labirinto."
        )
    },

    "QR18": {
        "type": "EXIT_HINT",
        "direction": "NORTH",
        "action": "FIND_EXIT",
        "unlock_region": False,
        "title": "Pista da saída",
        "message": (
            "A saída encontra-se a norte. "
            "Utiliza o mapa conhecido para encontrar "
            "um caminho até à saída."
        )
    },


    # ==========================
    # 第七阶段：验证钥匙
    # ==========================

    "QR15": {
        "type": "EXIT",
        "direction": "NORTH",
        "action": "VALIDATE_KEY",
        "turn": "LEFT",
        "angle": 90,
        "requires_key": True,
        "unlock_region": False,
        "title": "Saída encontrada!",
        "message": (
            "A saída foi encontrada. "
            "É necessário validar a chave virtual "
            "antes de sair."
        )
    }
}


# ==========================
# 游戏事件提示
# ==========================

GAME_MESSAGES = {

    "MECHANISM_FOUND": {
        "title": "Mecanismo descoberto!",
        "message": (
            "Encontra a caixa para desbloquear a chave."
        )
    },

    "ALIGNING_BOX": {
        "title": "A alinhar com a caixa",
        "message": (
            "O robô está a ajustar a sua posição."
        )
    },

    "PUSHING_BOX": {
        "title": "A empurrar a caixa",
        "message": (
            "O robô está a tentar ativar o mecanismo."
        )
    },

    "MECHANISM_ACTIVATED": {
        "title": "Mecanismo ativado!",
        "message": (
            "O mecanismo foi ativado com sucesso."
        )
    },

    "KEY_OBTAINED": {
        "title": "Chave obtida!",
        "message": (
            "A chave virtual foi desbloqueada. "
            "Encontra agora um caminho até à saída."
        )
    },

    "REPLANNING": {
        "title": "A calcular um novo caminho",
        "message": (
            "O mapa foi atualizado. "
            "O robô está a procurar um caminho "
            "para contornar a caixa."
        )
    },

    "FINDING_EXIT": {
        "title": "À procura da saída",
        "message": (
            "O robô está a utilizar o mapa conhecido "
            "para encontrar a saída."
        )
    },

    "EXIT_LOCKED": {
        "title": "Saída bloqueada!",
        "message": (
            "É necessário obter a chave virtual "
            "antes de sair."
        )
    },

    "EXIT_UNLOCKED": {
        "title": "Saída desbloqueada!",
        "message": (
            "Chave validada com sucesso. "
            "Segue em direção à saída."
        )
    },

    "FINISHED": {
        "title": "Escape Room concluído!",
        "message": (
            "O robô conseguiu escapar com sucesso."
        )
    },

    "BLOCKED": {
        "title": "Passagem bloqueada",
        "message": (
            "Não foi encontrado um caminho seguro."
        )
    },

    "PUSH_FAILED": {
        "title": "Falha no mecanismo",
        "message": (
            "Não foi possível confirmar "
            "a ativação do mecanismo."
        )
    }
}


# ==========================
# 获取二维码完整线索
# ==========================

def get_clue(qr_id):

    clue = CLUES.get(qr_id)

    if clue is None:

        return None

    return {
        "id": qr_id,
        **clue
    }


# ==========================
# 获取二维码类型
# ==========================

def get_clue_type(qr_id):

    clue = CLUES.get(qr_id, {})

    return clue.get("type")


# ==========================
# 获取二维码任务指令
# ==========================

def get_action(qr_id):

    clue = CLUES.get(qr_id, {})

    return clue.get("action")


# ==========================
# 获取方向线索
# ==========================

def get_direction(qr_id):

    clue = CLUES.get(qr_id, {})

    return clue.get("direction")


# ==========================
# 获取下一个任务二维码
# ==========================

def get_next_qr(qr_id):

    clue = CLUES.get(qr_id, {})

    return clue.get("next_qr")


# ==========================
# 获取旋转指令
# ==========================

def get_turn_instruction(qr_id):

    clue = CLUES.get(qr_id, {})

    direction = clue.get("turn")

    if direction not in ("LEFT", "RIGHT"):

        return None

    return {
        "direction": direction,
        "angle": clue.get("angle", 90)
    }


# ==========================
# 判断是否允许随机解锁地图
# ==========================

def should_unlock_region(qr_id):

    clue = CLUES.get(qr_id, {})

    return clue.get("unlock_region", False)


# ==========================
# 判断是否为普通探索二维码
# ==========================

def is_exploration_clue(qr_id):

    return (
        get_clue_type(qr_id)
        == "DIRECTION_HINT"
    )


# ==========================
# 判断是否为机关任务二维码
# ==========================

def is_puzzle_clue(qr_id):

    return get_clue_type(qr_id) in {
        "MECHANISM",
        "BOX",
        "PUZZLE_HINT",
        "PUSH_HINT"
    }


# ==========================
# 判断是否为出口二维码
# ==========================

def is_exit_clue(qr_id):

    return get_clue_type(qr_id) in {
        "EXIT",
        "EXIT_HINT"
    }


# ==========================
# 获取游戏事件提示
# ==========================

def get_game_message(event):

    message = GAME_MESSAGES.get(event)

    if message is None:

        return {
            "title": "Informação",
            "message": str(event)
        }

    return message.copy()


# ==========================
# 编码二维码内容
# ==========================

def encode(qr):

    clue = get_clue(qr)

    if clue is None:

        return qr

    return json.dumps(
        clue,
        ensure_ascii=False,
        separators=(",", ":")
    )


# ==========================
# 解码二维码内容
# ==========================

def decode(data):

    try:

        obj = json.loads(data)

        if isinstance(obj, dict):

            data = obj.get("id", "")

        elif isinstance(obj, str):

            data = obj

        else:

            return None

    except (ValueError, TypeError):

        pass

    if not isinstance(data, str):

        return None

    data = data.strip()

    if data in QR_POSITIONS:

        return data

    if data in ("BOX_left", "BOX_right"):

        return data

    return None


# ==========================
# 获取完整二维码数据
# ==========================

def decode_payload(data):

    qr_id = decode(data)

    if qr_id is None:

        return None

    # 使用本地配置中的可信任务指令
    # 不直接执行二维码中任意提供的运动命令

    clue = get_clue(qr_id)

    if clue is None:

        return {
            "id": qr_id
        }

    return clue


# ==========================
# 根据线索计算探索奖励
# ==========================

def hint_bonus(clues, frontier, start):

    if not clues:

        return 0

    direction = None

    # 从最新记录向前寻找普通探索线索
    # 机关和出口线索不参与普通探索评分

    for qr_id, clue in reversed(
        list(clues.items())
    ):

        if qr_id in CLUES:

            if not is_exploration_clue(qr_id):

                continue

        if isinstance(clue, dict):

            clue_type = clue.get("type")

            if clue_type not in (
                None,
                "DIRECTION_HINT"
            ):

                continue

            candidate = clue.get("direction")

        elif isinstance(clue, (list, tuple)):

            if not clue:

                continue

            candidate = clue[0]

        elif isinstance(clue, str):

            candidate = clue

        else:

            continue

        if candidate in (
            "NORTH",
            "SOUTH",
            "EAST",
            "WEST"
        ):

            direction = candidate

            break

    if direction is None:

        return 0

    dx = frontier[0] - start[0]

    dy = frontier[1] - start[1]

    matches = {
        "NORTH": dy < 0,
        "SOUTH": dy > 0,
        "EAST": dx > 0,
        "WEST": dx < 0
    }

    if matches.get(direction, False):

        return 3

    return 0
