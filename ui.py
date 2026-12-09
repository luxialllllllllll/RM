import pygame
import cv2

from time import monotonic
from math import ceil
from robot import PUSH_TIME

from maze import (
    ROWS,
    COLS,
    START,
    EXIT,
    QR_POSITIONS
)

from fog_map import (
    UNKNOWN,
    WALL,
    REVEALED,
    EXPLORED
)

from clues import (
    get_clue,
    get_game_message
)


# ==========================
# 窗口配置
# ==========================

WINDOW_WIDTH = 1440
WINDOW_HEIGHT = 900

FPS = 30

CAMERA_X = 25
CAMERA_Y = 90

CAMERA_WIDTH = 760
CAMERA_HEIGHT = 500

MAP_X = 850
MAP_Y = 115

CELL_SIZE = 17

POPUP_DURATION = 5.0

PUSH_DURATION = PUSH_TIME


# ==========================
# 界面颜色
# ==========================

BACKGROUND = (12, 17, 27)

PANEL = (22, 30, 44)

BORDER = (48, 61, 80)

WHITE = (235, 240, 248)

GRAY = (145, 158, 178)

BLACK = (0, 0, 0)

UNKNOWN_COLOR = (29, 36, 48)

WALL_COLOR = (66, 75, 90)

REVEALED_COLOR = (193, 205, 220)

EXPLORED_COLOR = (65, 130, 180)
ESTIMATED_CELL_COLOR = (55, 88, 112)

GRID_COLOR = (43, 53, 68)

ROBOT_COLOR = (0, 229, 255)

START_COLOR = (70, 130, 255)

EXIT_COLOR = (65, 220, 130)

QR_COLOR = (255, 213, 65)

QR_SCANNED_COLOR = (180, 145, 40)

PATH_COLOR = (0, 229, 255)

VISITED_COLOR = (80, 220, 150)

ESTIMATED_COLOR = (255, 170, 65)

TARGET_COLOR = (190, 130, 255)

FRONTIER_COLOR = (255, 150, 65)

BOX_COLOR = (240, 85, 95)

KEY_COLOR = (255, 220, 80)

SUCCESS_COLOR = (65, 220, 130)

ERROR_COLOR = (255, 85, 100)

MECHANISM_COLOR = (185, 110, 255)

WARNING_COLOR = (255, 170, 65)


# ==========================
# 方向名称
# ==========================

DIRECTION_NAMES = {

    0: "Norte",
    1: "Este",
    2: "Sul",
    3: "Oeste",

    "NORTH": "Norte",
    "EAST": "Este",
    "SOUTH": "Sul",
    "WEST": "Oeste"
}


DIRECTION_VECTORS = {

    0: (0, -1),
    1: (1, 0),
    2: (0, 1),
    3: (-1, 0),

    "NORTH": (0, -1),
    "EAST": (1, 0),
    "SOUTH": (0, 1),
    "WEST": (-1, 0)
}


# ==========================
# 游戏状态名称
# ==========================

STATE_NAMES = {

    "INITIALIZING": "A inicializar",

    "IDLE": "Em espera",

    "EXPLORING": "A explorar",

    "EXPLORATION": "Exploração",

    "MOVING": "Em movimento",

    "FORWARD": "A avançar",

    "TURNING": "A rodar",

    "SCANNING": "A ler código QR",

    "OBSERVE": "A observar",

    "PLANNING": "A planear",

    "MECHANISM": "Mecanismo",

    "FIND_BOX": "A procurar a caixa",

    "BYPASS": "A contornar a caixa",

    "BYPASS_QR16": "A procurar QR16",

    "BYPASS_QR14": "A procurar QR14",

    "BYPASS_QR17": "A procurar QR17",

    "SEEK_LEFT": "A procurar BOX_left",

    "ALIGN": "A alinhar a caixa",

    "ALIGNING": "A alinhar a caixa",

    "CHECK_PUSH": "A verificar condições",

    "PUSH": "A empurrar a caixa",

    "PUSHING": "A empurrar a caixa",

    "VERIFY": "A verificar mecanismo",

    "FIND_KEY": "A obter a chave",

    "KEY_OBTAINED": "Chave obtida",

    "RETREAT": "A recuar",

    "REPLANNING": "A recalcular caminho",

    "FIND_EXIT": "A procurar a saída",

    "EXIT_SEARCH": "A procurar a saída",

    "VALIDATE_KEY": "A validar a chave",

    "EXIT_AUTHORIZED": "Saída desbloqueada",

    "EXITING": "A sair do labirinto",

    "DONE": "Mecanismo concluído",

    "FINISHED": "Missão concluída",

    "PAUSED": "Em pausa",

    "STOPPED": "Parado",

    "BLOCKED": "Caminho bloqueado",

    "ERROR": "Erro"
}


# ==========================
# 机关任务顺序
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
# 游戏界面
# ==========================

class GameUI:

    def __init__(self):

        pygame.init()

        desktop_width, desktop_height = pygame.display.get_desktop_sizes()[0]
        initial_scale = min(1.0, desktop_width * .9 / WINDOW_WIDTH,
                            desktop_height * .85 / WINDOW_HEIGHT)
        self.window = pygame.display.set_mode(
            (max(1, int(WINDOW_WIDTH * initial_scale)),
             max(1, int(WINDOW_HEIGHT * initial_scale))), pygame.RESIZABLE)
        # Keep layout coordinates stable; fit the complete canvas to the window.
        self.screen = pygame.Surface((WINDOW_WIDTH, WINDOW_HEIGHT)).convert()

        pygame.display.set_caption(
            "Escape Room Robótico Inteligente"
        )

        self.clock = pygame.time.Clock()

        # 字体

        self.font = pygame.font.SysFont(
            "Arial",
            18
        )

        self.small_font = pygame.font.SysFont(
            "Arial",
            14
        )

        self.tiny_font = pygame.font.SysFont(
            "Arial",
            12
        )

        self.title_font = pygame.font.SysFont(
            "Arial",
            26,
            bold=True
        )

        self.value_font = pygame.font.SysFont(
            "Arial",
            25,
            bold=True
        )

        self.section_font = pygame.font.SysFont(
            "Arial",
            20,
            bold=True
        )

        self.popup_font = pygame.font.SysFont(
            "Arial",
            23,
            bold=True
        )

        self.running = True

        self.paused = False

        self.closed = False

        # 弹窗状态

        self.popup_title = None

        self.popup_message = None

        self.popup_color = QR_COLOR

        self.popup_until = 0.0

        self.popup_priority = 0

        # 最近一次二维码及游戏事件

        self.last_qr = None

        self.last_reward = None

        self.last_state = None

        self.last_key_status = False

        self.last_exit_status = False

        self.last_box_moved = False

        self.last_finished = False

        # 推箱子计时状态

        self.push_started_at = None

        self.push_duration = PUSH_DURATION

        self.push_elapsed = 0.0

        self.push_active = False

        self.push_completed = False

        self.push_success = False

        # 当前任务信息

        self.current_message = None

        self.expected_qr = None

        print("Interface gráfica inicializada.")


    # ==========================
    # 获取状态名称
    # ==========================

    def get_state_name(self, state):

        return STATE_NAMES.get(
            state,
            str(state)
        )


    # ==========================
    # 获取方向名称
    # ==========================

    def get_direction_name(self, heading):

        return DIRECTION_NAMES.get(
            heading,
            "--"
        )


    # ==========================
    # 绘制文字
    # ==========================

    def draw_text(
        self,
        text,
        x,
        y,
        color=WHITE,
        font=None
    ):

        if font is None:

            font = self.font

        surface = font.render(
            str(text),
            True,
            color
        )

        self.screen.blit(
            surface,
            (x, y)
        )


    # ==========================
    # 绘制右对齐文字
    # ==========================

    def draw_right_text(
        self,
        text,
        right,
        y,
        color=WHITE,
        font=None
    ):

        if font is None:

            font = self.font

        surface = font.render(
            str(text),
            True,
            color
        )

        self.screen.blit(
            surface,
            (
                right - surface.get_width(),
                y
            )
        )


    # ==========================
    # 绘制居中文字
    # ==========================

    def draw_center_text(
        self,
        text,
        center_x,
        y,
        color=WHITE,
        font=None
    ):

        if font is None:

            font = self.font

        surface = font.render(
            str(text),
            True,
            color
        )

        self.screen.blit(
            surface,
            (
                center_x - surface.get_width() // 2,
                y
            )
        )


    # ==========================
    # 自动换行文字
    # ==========================

    def draw_wrapped_text(
        self,
        text,
        x,
        y,
        max_width,
        color=WHITE,
        font=None,
        max_lines=3
    ):

        if font is None:

            font = self.font

        words = str(text).split()

        lines = []

        current = ""

        for word in words:

            candidate = (
                current + " " + word
            ).strip()

            if font.size(candidate)[0] <= max_width:

                current = candidate

            else:

                if current:

                    lines.append(current)

                current = word

        if current:

            lines.append(current)

        visible_lines = lines[:max_lines]

        # 超出显示范围时添加省略号

        if len(lines) > max_lines:

            last = visible_lines[-1]

            while (
                last
                and font.size(last + "...")[0] > max_width
            ):

                last = last[:-1]

            visible_lines[-1] = last + "..."

        for index, line in enumerate(
            visible_lines
        ):

            self.draw_text(
                line,
                x,
                y + index * (font.get_linesize() + 2),
                color,
                font
            )


    # ==========================
    # 绘制面板
    # ==========================

    def draw_panel(
        self,
        x,
        y,
        width,
        height,
        color=PANEL,
        border_color=BORDER
    ):

        rect = pygame.Rect(
            x,
            y,
            width,
            height
        )

        pygame.draw.rect(
            self.screen,
            color,
            rect,
            border_radius=10
        )

        pygame.draw.rect(
            self.screen,
            border_color,
            rect,
            width=1,
            border_radius=10
        )


    # ==========================
    # 地图坐标转换
    # ==========================

    def cell_rect(self, x, y):

        return pygame.Rect(
            MAP_X + x * CELL_SIZE,
            MAP_Y + y * CELL_SIZE,
            CELL_SIZE,
            CELL_SIZE
        )


    def cell_center(self, position):

        x, y = position

        return (

            MAP_X + x * CELL_SIZE
            + CELL_SIZE // 2,

            MAP_Y + y * CELL_SIZE
            + CELL_SIZE // 2
        )


    def valid_position(self, position):

        if position is None:

            return False

        if len(position) != 2:

            return False

        x, y = position

        return (
            0 <= x < COLS
            and 0 <= y < ROWS
        )


    # ==========================
    # 设置当前任务信息
    # ==========================

    def set_expected_qr(self, qr_id):

        self.expected_qr = qr_id


    def set_message(self, message):

        self.current_message = message


    # ==========================
    # 显示非阻塞弹窗
    # ==========================

    def show_popup(
        self,
        title,
        message,
        duration=POPUP_DURATION,
        color=QR_COLOR,
        priority=2
    ):

        # Background navigation notices must not replace an unread QR clue.
        if (self.popup_title is not None
                and monotonic() < self.popup_until
                and priority < self.popup_priority):
            return

        self.popup_priority = priority

        self.popup_title = str(title)

        self.popup_message = str(message)

        self.popup_color = color

        self.popup_until = (
            monotonic() + duration
        )


    def clear_popup(self):

        self.popup_priority = 0

        self.popup_title = None

        self.popup_message = None

        self.popup_until = 0.0


    # ==========================
    # 显示二维码线索
    # ==========================

    def show_clue(self, qr_id):

        clue = get_clue(qr_id)

        if clue is None:

            return

        title = clue.get(
            "title",
            f"Código QR: {qr_id}"
        )

        message = clue.get(
            "message",
            "Nova pista encontrada."
        )

        self.current_message = message

        self.expected_qr = clue.get(
            "next_qr"
        )

        color = QR_COLOR

        if qr_id in PUZZLE_SEQUENCE:

            color = MECHANISM_COLOR

        elif qr_id in ("QR15", "QR18", "QR19"):

            color = EXIT_COLOR

        self.show_popup(
            title,
            message,
            duration=POPUP_DURATION,
            color=color,
            priority=1
        )


    # ==========================
    # 显示游戏事件
    # ==========================

    def show_event(
        self,
        event,
        duration=POPUP_DURATION
    ):

        data = get_game_message(event)

        color = QR_COLOR

        if event in (

            "KEY_OBTAINED",

            "MECHANISM_ACTIVATED",

            "EXIT_UNLOCKED",

            "FINISHED"
        ):

            color = SUCCESS_COLOR

        elif event in (

            "PUSH_FAILED",

            "BLOCKED",

            "EXIT_LOCKED"
        ):

            color = ERROR_COLOR

        elif event in (

            "MECHANISM_FOUND",

            "ALIGNING_BOX",

            "PUSHING_BOX"
        ):

            color = MECHANISM_COLOR

        elif event in (

            "REPLANNING",

            "FINDING_EXIT"
        ):

            color = ROBOT_COLOR

        self.show_popup(
            data.get("title", "Informação"),
            data.get("message", ""),
            duration,
            color,
            priority=2 if event in (
                "PUSH_FAILED", "BLOCKED", "EXIT_LOCKED", "FINISHED"
            ) else 0
        )


    # ==========================
    # 推箱子计时开始
    # ==========================

    def start_push_timer(
        self,
        duration=PUSH_DURATION
    ):

        self.push_duration = max(
            0.1,
            float(duration)
        )

        self.push_started_at = monotonic()

        self.push_elapsed = 0.0

        self.push_active = True

        self.push_completed = False

        self.push_success = False

        self.show_event(
            "PUSHING_BOX"
        )


    # ==========================
    # 更新实际推动时间
    # ==========================

    def update_push_timer(self, elapsed):

        self.push_elapsed = max(
            0.0,
            min(
                self.push_duration,
                float(elapsed)
            )
        )


    # ==========================
    # 获取推动时间
    # ==========================

    def get_push_elapsed(self):

        return self.push_elapsed


    def get_push_remaining(self):

        return max(
            0.0,
            self.push_duration
            - self.get_push_elapsed()
        )


    def get_push_progress(self):

        if self.push_duration <= 0:

            return 0.0

        return min(
            100.0,
            self.get_push_elapsed()
            / self.push_duration * 100
        )


    # ==========================
    # 停止推动计时
    # ==========================

    def stop_push_timer(self, success=False):

        self.push_active = False

        self.push_completed = True

        self.push_success = bool(success)

        if success:

            self.push_elapsed = self.push_duration

        else:

            self.show_event(
                "PUSH_FAILED"
            )

        self.push_started_at = None


    # ==========================
    # 自动同步游戏事件
    # ==========================

    def sync_game_events(
        self,
        fog_map,
        state
    ):

        qr_id = getattr(
            fog_map,
            "last_qr",
            None
        )

        # 新二维码

        if qr_id not in (None, "START"):

            if qr_id != self.last_qr:

                self.last_qr = qr_id

                self.show_clue(qr_id)

        # 随机解锁区域

        reward = getattr(
            fog_map,
            "last_reward",
            None
        )

        if reward is not None:

            if reward != self.last_reward:

                self.last_reward = reward

                if isinstance(reward, dict):

                    name = reward.get(
                        "name",
                        reward.get(
                            "region",
                            str(reward)
                        )
                    )

                else:

                    name = str(reward)

                self.show_popup(

                    "Nova região desbloqueada",

                    f"Região: {name}. "
                    "O caminho será recalculado.",

                    duration=4.0,

                    color=TARGET_COLOR,
                    priority=0
                )

        # 箱子移动完成

        box_moved = getattr(
            fog_map,
            "box_moved",
            False
        )

        if box_moved and not self.last_box_moved:

            self.show_event(
                "MECHANISM_ACTIVATED"
            )

        self.last_box_moved = box_moved

        # 获取虚拟钥匙

        key_status = getattr(
            fog_map,
            "has_key",
            False
        )

        if key_status and not self.last_key_status:

            self.show_event(
                "KEY_OBTAINED",
                duration=6.0
            )

            self.expected_qr = "QR15"

        self.last_key_status = key_status

        # 出口解锁

        exit_status = getattr(
            fog_map,
            "exit_authorized",
            False
        )

        if exit_status and not self.last_exit_status:

            self.show_event(
                "EXIT_UNLOCKED",
                duration=6.0
            )

            self.expected_qr = None

        self.last_exit_status = exit_status

        # 游戏完成

        finished = getattr(
            fog_map,
            "finished",
            False
        )

        if finished and not self.last_finished:

            self.show_event(
                "FINISHED",
                duration=10.0
            )

        self.last_finished = finished

        # 状态切换

        if state != self.last_state:

            if state == "REPLANNING":

                self.show_event(
                    "REPLANNING"
                )

            elif state == "BLOCKED":

                self.show_event(
                    "BLOCKED"
                )

            self.last_state = state


    # ==========================
    # 顶部标题
    # ==========================

    def draw_header(self, state):

        self.draw_text(

            "ESCAPE ROOM ROBÓTICO",

            25,
            20,

            WHITE,

            self.title_font
        )

        self.draw_text(

            "Exploração Autónoma | A* | Frontier",

            27,
            53,

            GRAY,

            self.small_font
        )

        color = SUCCESS_COLOR

        if state in (

            "ERROR",

            "BLOCKED",

            "STOPPED"
        ):

            color = ERROR_COLOR

        elif state in (

            "PAUSED",

            "SCANNING",

            "OBSERVE"
        ):

            color = QR_COLOR

        elif state in (

            "PUSH",

            "PUSHING",

            "ALIGN",

            "MECHANISM"
        ):

            color = MECHANISM_COLOR

        label = self.get_state_name(state)

        text_width = self.section_font.size(
            label
        )[0]

        pygame.draw.circle(

            self.screen,

            color,

            (
                1400 - text_width - 15,
                35
            ),

            6
        )

        self.draw_right_text(

            label,

            1400,
            23,

            color,

            self.section_font
        )


    # ==========================
    # 摄像头画面
    # ==========================

    def draw_camera(self, frame):

        self.draw_panel(

            CAMERA_X,

            CAMERA_Y,

            CAMERA_WIDTH,

            CAMERA_HEIGHT
        )

        self.draw_text(

            "Câmara em tempo real",

            CAMERA_X + 15,

            CAMERA_Y + 12,

            WHITE,

            self.section_font
        )

        area_x = CAMERA_X + 12

        area_y = CAMERA_Y + 45

        area_width = CAMERA_WIDTH - 24

        area_height = CAMERA_HEIGHT - 57

        pygame.draw.rect(

            self.screen,

            BLACK,

            (
                area_x,
                area_y,
                area_width,
                area_height
            )
        )

        if frame is None or getattr(
            frame,
            "size",
            0
        ) == 0:

            self.draw_center_text(

                "Sem imagem da câmara",

                area_x + area_width // 2,

                area_y + area_height // 2,

                GRAY
            )

            return

        try:

            # 转换图像颜色格式

            if frame.ndim == 2:

                rgb = cv2.cvtColor(
                    frame,
                    cv2.COLOR_GRAY2RGB
                )

            elif frame.shape[2] == 4:

                rgb = cv2.cvtColor(
                    frame,
                    cv2.COLOR_BGRA2RGB
                )

            else:

                rgb = cv2.cvtColor(
                    frame,
                    cv2.COLOR_BGR2RGB
                )

            height, width = rgb.shape[:2]

            scale = min(

                area_width / width,

                area_height / height
            )

            new_width = max(
                1,
                int(width * scale)
            )

            new_height = max(
                1,
                int(height * scale)
            )

            rgb = cv2.resize(

                rgb,

                (
                    new_width,
                    new_height
                )
            )

            surface = pygame.surfarray.make_surface(
                rgb.swapaxes(0, 1)
            )

            image_x = (

                area_x

                + (area_width - new_width) // 2
            )

            image_y = (

                area_y

                + (area_height - new_height) // 2
            )

            self.screen.blit(

                surface,

                (image_x, image_y)
            )

        except (
            cv2.error,
            ValueError,
            TypeError,
            IndexError
        ):

            self.draw_center_text(

                "Imagem indisponível",

                area_x + area_width // 2,

                area_y + area_height // 2,

                ERROR_COLOR
            )


    # ==========================
    # 绘制迷雾地图
    # ==========================

    def draw_map(
        self,
        fog_map,
        exploration=None,
        heading=None
    ):

        self.draw_panel(
            810,
            75,
            605,
            575
        )

        self.draw_text(

            "Mapa de exploração",

            830,
            85,

            WHITE,

            self.section_font
        )

        colors = {

            UNKNOWN: UNKNOWN_COLOR,

            WALL: WALL_COLOR,

            REVEALED: REVEALED_COLOR,

            EXPLORED: EXPLORED_COLOR
        }

        # 只补画已记录运动经过的格子，不显示整张静态底图。
        # 估算足迹仅用于显示，不作为 A* 的已知可通行道路。
        motion_paths = list(getattr(fog_map, "estimated_history", []))
        motion_paths.append(getattr(fog_map, "estimated_path", []) or [])
        motion_paths.extend(getattr(fog_map, "reconciled_paths", []))
        motion_cells = {
            tuple(position) for path in motion_paths for position in path
            if self.valid_position(position)
        }

        # 绘制地图格子

        for y in range(ROWS):

            for x in range(COLS):

                value = fog_map.get_cell(x, y)

                color = colors.get(
                    value,
                    UNKNOWN_COLOR
                )
                # 已解锁的格子也显示估算足迹；否则 QR5 短退后的路线
                # 只有橙色线，格子仍是浅灰。仅着色记录的格子，不改地图。
                if value in (UNKNOWN, REVEALED) and (x, y) in motion_cells:
                    color = ESTIMATED_CELL_COLOR

                # 未解锁出口显示红色

                if (

                    value != UNKNOWN

                    and fog_map.is_exit_locked(x, y)
                ):

                    color = ERROR_COLOR

                rect = self.cell_rect(x, y)

                pygame.draw.rect(

                    self.screen,

                    color,

                    rect
                )

                pygame.draw.rect(

                    self.screen,

                    GRID_COLOR,

                    rect,

                    width=1
                )

        # 绘制已确认路线

        self.draw_visited_path(
            fog_map
        )

        # 绘制估计路线

        self.draw_estimated_path(
            fog_map
        )

        # 绘制规划路线

        self.draw_planned_path(
            fog_map
        )

        # 绘制入口出口

        self.draw_special_positions(
            fog_map
        )

        # 绘制二维码

        self.draw_qrs(
            fog_map
        )

        # 绘制动态障碍物及箱子

        self.draw_obstacles(
            fog_map
        )

        # 绘制目标

        self.draw_target(
            fog_map
        )

        # 绘制探索边界

        if exploration is not None:

            self.draw_frontier(
                exploration
            )

        # 最后绘制机器人

        self.draw_robot(
            fog_map,
            heading
        )

        self.draw_coordinates()


    # ==========================
    # 绘制地图坐标
    # ==========================

    def draw_coordinates(self):

        for x in range(COLS):

            if x % 2 == 0:

                self.draw_text(

                    x,

                    MAP_X + x * CELL_SIZE + 2,

                    MAP_Y - 15,

                    GRAY,

                    self.tiny_font
                )

        for y in range(ROWS):

            if y % 2 == 0:

                self.draw_text(

                    y,

                    MAP_X - 23,

                    MAP_Y + y * CELL_SIZE,

                    GRAY,

                    self.tiny_font
                )


    # ==========================
    # 绘制已确认路线
    # ==========================

    def draw_visited_path(self, fog_map):
        # QR 已定位的点与已校正的路线，不连接两个无可靠路径的定位点。
        for position in fog_map.visited_path or []:
            if self.valid_position(position):
                pygame.draw.circle(self.screen, VISITED_COLOR, self.cell_center(position), 3)
        for path in getattr(fog_map, "reconciled_paths", []):
            for first, second in zip(path, path[1:]):
                if not self.valid_position(first) or not self.valid_position(second):
                    continue
                if abs(first[0] - second[0]) + abs(first[1] - second[1]) != 1:
                    continue
                pygame.draw.line(self.screen, VISITED_COLOR,
                                 self.cell_center(first), self.cell_center(second), 2)


    # ==========================
    # 绘制估计路线
    # ==========================

    def draw_estimated_path(self, fog_map):
        # 橙色虚线只表示时间估计；不修改 known_map，也不作为 A* 已知道路。
        paths = list(getattr(fog_map, "estimated_history", []))
        paths.append(getattr(fog_map, "estimated_path", []) or [])
        for path in paths:
            for first, second in zip(path, path[1:]):
                if not self.valid_position(first) or not self.valid_position(second):
                    continue
                if abs(first[0] - second[0]) + abs(first[1] - second[1]) != 1:
                    continue
                # 两段短线保留间隙，以区别已校正路线。
                ax, ay = self.cell_center(first)
                bx, by = self.cell_center(second)
                dx, dy = bx - ax, by - ay
                for start, end in ((0.0, 0.35), (0.65, 1.0)):
                    p1 = (round(ax + dx * start), round(ay + dy * start))
                    p2 = (round(ax + dx * end), round(ay + dy * end))
                    pygame.draw.line(self.screen, ESTIMATED_COLOR, p1, p2, 2)
            for position in path:
                if self.valid_position(position):
                    pygame.draw.circle(self.screen, ESTIMATED_COLOR,
                                       self.cell_center(position), 3, width=1)


    # ==========================
    # 绘制规划路线
    # ==========================

    def draw_planned_path(self, fog_map):

        path = fog_map.planned_path or []

        color = PATH_COLOR

        # 获得钥匙后使用绿色规划路线

        if getattr(
            fog_map,
            "has_key",
            False
        ):

            color = EXIT_COLOR

        for first, second in zip(
            path,
            path[1:]
        ):

            if not self.valid_position(first):

                continue

            if not self.valid_position(second):

                continue

            distance = (

                abs(first[0] - second[0])

                + abs(first[1] - second[1])
            )

            if distance != 1:

                continue

            pygame.draw.line(

                self.screen,

                color,

                self.cell_center(first),

                self.cell_center(second),

                3
            )

        for position in path:

            if not self.valid_position(position):

                continue

            pygame.draw.circle(

                self.screen,

                color,

                self.cell_center(position),

                3
            )


    # ==========================
    # 绘制入口和出口
    # ==========================

    def draw_special_positions(self, fog_map):

        pygame.draw.rect(

            self.screen,

            START_COLOR,

            self.cell_rect(*START)
        )

        if (

            not fog_map.is_unknown(*EXIT)

            or fog_map.is_qr_scanned("QR15")
        ):

            color = (

                ERROR_COLOR

                if fog_map.is_exit_locked(*EXIT)

                else EXIT_COLOR
            )

            pygame.draw.rect(

                self.screen,

                color,

                self.cell_rect(*EXIT)
            )


    # ==========================
    # 绘制二维码
    # ==========================

    def draw_qrs(self, fog_map):

        for qr_id, position in QR_POSITIONS.items():

            x, y = position

            if not fog_map.in_bounds(x, y):

                continue

            scanned = fog_map.is_qr_scanned(
                qr_id
            )

            # 未解锁的二维码不显示

            if (

                fog_map.is_unknown(x, y)

                and not scanned
            ):

                continue

            color = QR_COLOR

            if scanned:

                color = QR_SCANNED_COLOR

            elif qr_id in PUZZLE_SEQUENCE:

                color = MECHANISM_COLOR

            elif qr_id in ("QR15", "QR18", "QR19"):

                color = EXIT_COLOR

            center = self.cell_center(
                position
            )

            pygame.draw.circle(

                self.screen,

                color,

                center,

                5
            )

            number = qr_id.replace(
                "QR",
                ""
            )

            self.draw_text(

                number,

                center[0] + 5,

                center[1] - 13,

                WHITE,

                self.tiny_font
            )


    # ==========================
    # 绘制动态障碍物
    # ==========================

    def draw_obstacles(self, fog_map):

        obstacles = (
            fog_map.get_dynamic_obstacles()
        )

        box_cells = set(
            getattr(
                fog_map,
                "box_cells",
                set()
            )
        )

        estimated = getattr(
            fog_map,
            "box_position_estimated",
            False
        )

        for position in obstacles:

            if not self.valid_position(position):

                continue

            rect = self.cell_rect(
                *position
            ).inflate(-3, -3)

            if position in box_cells:

                if estimated:

                    # 估计箱子位置使用空心边框

                    pygame.draw.rect(

                        self.screen,

                        BOX_COLOR,

                        rect,

                        width=2,

                        border_radius=2
                    )

                else:

                    pygame.draw.rect(

                        self.screen,

                        BOX_COLOR,

                        rect,

                        border_radius=2
                    )

            else:

                pygame.draw.rect(

                    self.screen,

                    ERROR_COLOR,

                    rect,

                    border_radius=2
                )

        # 标记箱子的中心位置

        box = fog_map.get_box_position()

        if self.valid_position(box):

            pygame.draw.rect(

                self.screen,

                WARNING_COLOR if estimated else WHITE,

                self.cell_rect(*box),

                width=2
            )

            center = self.cell_center(box)

            self.draw_center_text(

                "C?" if estimated else "C",

                center[0],

                center[1] - 7,

                WHITE,

                self.tiny_font
            )


    # ==========================
    # 绘制当前目标
    # ==========================

    def draw_target(self, fog_map):

        target = fog_map.current_target

        if not self.valid_position(target):

            return

        pygame.draw.rect(

            self.screen,

            TARGET_COLOR,

            self.cell_rect(*target),

            width=3
        )


    # ==========================
    # 绘制 Frontier
    # ==========================

    def draw_frontier(self, exploration):

        frontier = (
            exploration.get_current_frontier()
        )

        if not self.valid_position(frontier):

            return

        pygame.draw.circle(

            self.screen,

            FRONTIER_COLOR,

            self.cell_center(frontier),

            CELL_SIZE // 2,

            width=2
        )


    # ==========================
    # 绘制机器人及朝向
    # ==========================

    def draw_robot(
        self,
        fog_map,
        heading=None
    ):

        position = fog_map.robot_position

        if not self.valid_position(position):

            return

        center = self.cell_center(
            position
        )

        if heading is None:

            heading = getattr(
                fog_map,
                "heading",
                None
            )

        confirmed = getattr(
            fog_map,
            "position_valid",
            False
        )

        if confirmed:

            pygame.draw.circle(

                self.screen,

                ROBOT_COLOR,

                center,

                7
            )

            pygame.draw.circle(

                self.screen,

                WHITE,

                center,

                7,

                width=1
            )

        else:

            # 空心机器人表示估计位置

            pygame.draw.circle(

                self.screen,

                WARNING_COLOR,

                center,

                7,

                width=2
            )

            pygame.draw.circle(

                self.screen,

                WARNING_COLOR,

                center,

                2
            )

        if heading not in DIRECTION_VECTORS:

            return

        dx, dy = DIRECTION_VECTORS[heading]

        end = (

            center[0] + dx * 12,

            center[1] + dy * 12
        )

        pygame.draw.line(

            self.screen,

            WHITE if confirmed else WARNING_COLOR,

            center,

            end,

            3
        )


    # ==========================
    # 地图图例
    # ==========================

    def draw_legend(self):

        items = [

            ("Desconhecido", UNKNOWN_COLOR),

            ("Parede", WALL_COLOR),

            ("Desbloqueado", REVEALED_COLOR),

            ("Explorado", EXPLORED_COLOR),

            ("Robô localizado", ROBOT_COLOR),

            ("Código QR", QR_COLOR),

            ("Objetivo", TARGET_COLOR),

            ("Fronteira", FRONTIER_COLOR),

            ("Caixa", BOX_COLOR),

            ("Caminho A*", PATH_COLOR),

            ("Entrada", START_COLOR),

            ("Saída", EXIT_COLOR),

            ("Saída bloqueada", ERROR_COLOR),

            ("Pos./rota estim.", WARNING_COLOR),

            ("Rota conciliada", VISITED_COLOR),

            ("Mecanismo", MECHANISM_COLOR)
        ]

        start_x = 830

        start_y = 578

        column_width = 145

        for index, (label, color) in enumerate(
            items
        ):

            column = index % 4

            row = index // 4

            x = start_x + column * column_width

            y = start_y + row * 16

            pygame.draw.rect(

                self.screen,

                color,

                (x, y, 10, 10)
            )

            self.draw_text(

                label,

                x + 15,

                y - 2,

                GRAY,

                self.tiny_font
            )


    # ==========================
    # 绘制进度条
    # ==========================

    def draw_progress_bar(
        self,
        x,
        y,
        width,
        height,
        progress,
        color
    ):

        progress = max(
            0,
            min(100, progress)
        )

        pygame.draw.rect(

            self.screen,

            UNKNOWN_COLOR,

            (
                x,
                y,
                width,
                height
            ),

            border_radius=5
        )

        filled = int(
            width * progress / 100
        )

        if filled > 0:

            pygame.draw.rect(

                self.screen,

                color,

                (
                    x,
                    y,
                    filled,
                    height
                ),

                border_radius=5
            )


    # ==========================
    # 绘制探索进度
    # ==========================

    def draw_progress(self, fog_map):

        self.draw_panel(

            25,
            610,
            760,
            105
        )

        explored = fog_map.get_progress()

        known = fog_map.get_known_progress()

        self.draw_text(

            f"Exploração: {explored:.1f}%",

            40,
            620
        )

        self.draw_progress_bar(

            40,
            646,
            730,
            10,

            explored,

            ROBOT_COLOR
        )

        self.draw_text(

            f"Mapa conhecido: {known:.1f}%",

            40,
            665
        )

        self.draw_progress_bar(

            40,
            690,
            730,
            10,

            known,

            TARGET_COLOR
        )


    # ==========================
    # 绘制导航信息
    # ==========================

    def draw_navigation(
        self,
        fog_map,
        exploration,
        heading
    ):

        self.draw_panel(

            810,
            665,
            605,
            145
        )

        self.draw_text(

            "Navegação",

            830,
            675,

            WHITE,

            self.section_font
        )

        position = fog_map.robot_position

        target = fog_map.current_target

        mode = "IDLE"

        frontier = None

        if exploration is not None:

            mode = exploration.get_mode()

            frontier = (
                exploration.get_current_frontier()
            )

        if heading is None:

            heading = getattr(
                fog_map,
                "heading",
                None
            )

        confirmed = getattr(
            fog_map,
            "position_valid",
            False
        )

        position_label = (

            "Posição confirmada"

            if confirmed

            else "Posição estimada"
        )

        self.draw_text(

            f"{position_label}: {position}",

            830,
            708,

            WHITE if confirmed else WARNING_COLOR,

            self.small_font
        )

        self.draw_text(

            f"Direção: {self.get_direction_name(heading)}",

            1110,
            708,

            WHITE,

            self.small_font
        )

        self.draw_text(

            f"Algoritmo: {mode}",

            830,
            731,

            ROBOT_COLOR,

            self.small_font
        )

        self.draw_text(

            f"Objetivo: {target or '--'}",

            1110,
            731,

            TARGET_COLOR,

            self.small_font
        )

        self.draw_text(

            f"Fronteira: {frontier or '--'}",

            830,
            754,

            FRONTIER_COLOR,

            self.small_font
        )

        path_length = max(

            0,

            len(fog_map.planned_path or []) - 1
        )

        self.draw_text(

            f"Caminho: {path_length} passos",

            1110,
            754,

            WHITE,

            self.small_font
        )

        # 当前任务阶段

        phase = getattr(

            fog_map,

            "mission_phase",

            "EXPLORATION"
        )

        self.draw_text(

            f"Fase: {self.get_state_name(phase)}",

            830,
            777,

            MECHANISM_COLOR,

            self.small_font
        )

        self.draw_text(

            f"Próximo QR: {self.expected_qr or '--'}",

            1110,
            777,

            QR_COLOR,

            self.small_font
        )


    # ==========================
    # 绘制二维码线索
    # ==========================

    def draw_clue(self, fog_map):

        self.draw_panel(

            25,
            730,
            760,
            125
        )

        self.draw_text(

            "Última pista",

            40,
            740,

            QR_COLOR,

            self.section_font
        )

        clues = fog_map.get_clues()

        message = "Nenhuma pista encontrada."

        latest_id = getattr(
            fog_map,
            "last_qr",
            None
        )

        if isinstance(clues, dict) and clues:

            if latest_id not in clues:

                latest_id = next(
                    reversed(clues)
                )

            clue = clues[latest_id]

            if isinstance(clue, dict):

                message = clue.get(
                    "message",
                    str(clue)
                )

            else:

                message = str(clue)

            message = (
                f"{latest_id}: {message}"
            )

        if self.current_message:

            message = self.current_message

        self.draw_wrapped_text(

            message,

            40,
            775,
            720,

            WHITE,

            max_lines=3
        )


    # ==========================
    # 获取机关任务进度
    # ==========================

    def get_puzzle_progress(self, fog_map):

        completed = 0

        history = list(
            getattr(
                fog_map,
                "qr_history",
                []
            )
        )

        # 按顺序计算机关进度
        # 不能仅根据扫描集合判断

        for item in history:

            if completed >= len(PUZZLE_SEQUENCE):

                break

            if isinstance(item, dict):

                qr_id = item.get("id")

            else:

                qr_id = item

            if qr_id == PUZZLE_SEQUENCE[completed]:

                completed += 1

        return completed


    # ==========================
    # 绘制机关及钥匙状态
    # ==========================

    def draw_puzzle(
        self,
        fog_map,
        has_key,
        puzzle
    ):

        puzzle_state = "IDLE"

        if puzzle is not None:

            puzzle_state = puzzle.get_state()

        label = self.get_state_name(
            puzzle_state
        )

        # 以地图中的钥匙状态为准

        key_obtained = getattr(

            fog_map,

            "has_key",

            has_key
        )

        exit_authorized = getattr(

            fog_map,

            "exit_authorized",

            False
        )

        self.draw_panel(

            810,
            820,
            605,
            50
        )

        self.draw_text(

            f"Puzzle: {label}",

            825,
            827,

            MECHANISM_COLOR,

            self.small_font
        )

        completed = self.get_puzzle_progress(
            fog_map
        )

        self.draw_text(

            f"Pistas: {completed}/{len(PUZZLE_SEQUENCE)}",

            825,
            848,

            GRAY,

            self.tiny_font
        )

        if key_obtained:

            key_text = "Chave: Obtida"

            key_color = SUCCESS_COLOR

        else:

            key_text = "Chave: Em falta"

            key_color = GRAY

        self.draw_right_text(

            key_text,

            1400,
            827,

            key_color,

            self.small_font
        )

        exit_text = (

            "Saída: Desbloqueada"

            if exit_authorized

            else "Saída: Bloqueada"
        )

        self.draw_right_text(

            exit_text,

            1400,
            848,

            SUCCESS_COLOR
            if exit_authorized
            else ERROR_COLOR,

            self.tiny_font
        )

        # 显示钥匙图标

        self.draw_key_icon(

            1145,
            844,

            key_color
        )


    # ==========================
    # 绘制钥匙图标
    # ==========================

    def draw_key_icon(
        self,
        x,
        y,
        color
    ):

        pygame.draw.circle(

            self.screen,

            color,

            (x, y),

            6,

            width=2
        )

        pygame.draw.line(

            self.screen,

            color,

            (x + 6, y),

            (x + 22, y),

            3
        )

        pygame.draw.line(

            self.screen,

            color,

            (x + 17, y),

            (x + 17, y + 6),

            3
        )

        pygame.draw.line(

            self.screen,

            color,

            (x + 22, y),

            (x + 22, y + 5),

            3
        )


    # ==========================
    # 绘制推箱子倒计时
    # ==========================

    def draw_push_timer(self):

        if not self.push_active:

            return

        x = CAMERA_X + 25

        y = CAMERA_Y + CAMERA_HEIGHT - 130

        width = CAMERA_WIDTH - 50

        height = 105

        self.draw_panel(

            x,
            y,
            width,
            height,

            color=(20, 25, 38),

            border_color=MECHANISM_COLOR
        )

        self.draw_text(

            "A empurrar a caixa",

            x + 18,
            y + 12,

            MECHANISM_COLOR,

            self.section_font
        )

        remaining = ceil(
            self.get_push_remaining()
        )

        self.draw_right_text(

            f"{remaining:02d}s",

            x + width - 18,

            y + 8,

            WHITE,

            self.value_font
        )

        progress = self.get_push_progress()

        self.draw_progress_bar(

            x + 18,

            y + 50,

            width - 36,

            13,

            progress,

            MECHANISM_COLOR
        )

        self.draw_text(

            "A deslocar a caixa para o mecanismo.",

            x + 18,

            y + 76,

            GRAY,

            self.small_font
        )

        self.draw_right_text(

            f"{progress:.0f}%",

            x + width - 18,

            y + 76,

            MECHANISM_COLOR,

            self.small_font
        )


    # ==========================
    # 绘制线索弹窗
    # ==========================

    def draw_popup(self):

        if self.popup_title is None:

            return

        remaining = (
            self.popup_until - monotonic()
        )

        if remaining <= 0:

            self.clear_popup()

            return

        # 弹窗位于摄像头上方
        # 不遮挡右侧地图

        width = CAMERA_WIDTH - 50

        height = 145

        x = CAMERA_X + 25

        y = CAMERA_Y + 65

        self.draw_panel(

            x,
            y,
            width,
            height,

            color=(24, 32, 48),

            border_color=self.popup_color
        )

        pygame.draw.rect(

            self.screen,

            self.popup_color,

            (
                x,
                y + 10,
                5,
                height - 20
            ),

            border_radius=2
        )

        self.draw_text(

            self.popup_title,

            x + 22,

            y + 14,

            self.popup_color,

            self.popup_font
        )

        self.draw_wrapped_text(

            self.popup_message,

            x + 22,

            y + 52,

            width - 44,

            WHITE,

            self.font,

            max_lines=3
        )

        self.draw_right_text(

            f"{ceil(remaining)}s",

            x + width - 15,

            y + height - 23,

            GRAY,

            self.tiny_font
        )


    # ==========================
    # 绘制游戏完成提示
    # ==========================

    def draw_finished(self, fog_map):

        if not getattr(
            fog_map,
            "finished",
            False
        ):

            return

        x = CAMERA_X + 100

        y = CAMERA_Y + 180

        width = CAMERA_WIDTH - 200

        height = 160

        self.draw_panel(

            x,
            y,
            width,
            height,

            color=(20, 45, 37),

            border_color=SUCCESS_COLOR
        )

        self.draw_center_text(

            "MISSÃO CONCLUÍDA",

            x + width // 2,

            y + 25,

            SUCCESS_COLOR,

            self.title_font
        )

        self.draw_center_text(

            "Chave obtida. Saída desbloqueada.",

            x + width // 2,

            y + 75,

            WHITE
        )

        self.draw_center_text(

            "ESC para terminar.",

            x + width // 2,

            y + 115,

            GRAY,

            self.small_font
        )


    # ==========================
    # 绘制底部操作提示
    # ==========================

    def draw_footer(self):

        self.draw_text(

            "ESC: Sair   |   ESPAÇO: Pausa / Continuar",

            25,
            875,

            GRAY,

            self.small_font
        )

        self.draw_right_text(

            "Thymio Wireless | Navegação Autónoma",

            1410,
            875,

            GRAY,

            self.small_font
        )


    # ==========================
    # 渲染完整界面
    # ==========================

    def render(
        self,
        frame,
        fog_map,
        state="EXPLORING",
        has_key=False,
        exploration=None,
        puzzle=None,
        heading=None,
        push_elapsed=None,
        expected_qr=None
    ):

        if self.closed:

            return

        # 更新实际推动时间

        if push_elapsed is not None:

            self.update_push_timer(
                push_elapsed
            )

        # 更新下一个目标二维码

        if expected_qr is not None:

            self.set_expected_qr(
                expected_qr
            )

        # 同步地图中的任务事件

        self.sync_game_events(
            fog_map,
            state
        )

        self.screen.fill(
            BACKGROUND
        )

        display_state = state

        if self.paused:

            display_state = "PAUSED"

        self.draw_header(
            display_state
        )

        self.draw_camera(
            frame
        )

        self.draw_map(

            fog_map,

            exploration,

            heading
        )

        self.draw_legend()

        self.draw_progress(
            fog_map
        )

        self.draw_clue(
            fog_map
        )

        self.draw_navigation(

            fog_map,

            exploration,

            heading
        )

        self.draw_puzzle(

            fog_map,

            has_key,

            puzzle
        )

        self.draw_footer()

        # 弹窗及倒计时最后绘制

        self.draw_push_timer()

        self.draw_popup()

        self.draw_finished(
            fog_map
        )

        self.present()

        # 限制界面刷新频率
        # 机器人控制循环仍由主程序负责

        self.clock.tick(FPS)


    # ==========================
    # 处理窗口事件
    # ==========================

    def present(self):
        width, height = self.window.get_size()
        scale = min(width / WINDOW_WIDTH, height / WINDOW_HEIGHT)
        size = (max(1, int(WINDOW_WIDTH * scale)),
                max(1, int(WINDOW_HEIGHT * scale)))
        self.window.fill(BACKGROUND)
        canvas = (self.screen if size == self.screen.get_size()
                  else pygame.transform.smoothscale(self.screen, size))
        self.window.blit(canvas, ((width - size[0]) // 2, (height - size[1]) // 2))
        pygame.display.flip()

    def handle_events(self):

        if self.closed:

            return False

        for event in pygame.event.get():

            if event.type == pygame.QUIT:

                self.running = False

            elif event.type == pygame.VIDEORESIZE:
                self.window = pygame.display.set_mode(
                    (max(1, event.w), max(1, event.h)), pygame.RESIZABLE)
                self.present()

            elif event.type == pygame.WINDOWSIZECHANGED:
                self.window = pygame.display.get_surface()
                self.present()

            elif event.type == pygame.KEYDOWN:

                if event.key == pygame.K_ESCAPE:

                    self.running = False

                elif event.key == pygame.K_SPACE:

                    self.paused = not self.paused

                    if self.paused:

                        print("Jogo em pausa.")

                    else:

                        print("Jogo retomado.")

        return self.running


    # ==========================
    # 判断是否暂停
    # ==========================

    def is_paused(self):

        return self.paused


    # ==========================
    # 键盘辅助转向：按住 ← / →
    # ==========================

    def get_steer(self):

        # 依赖 handle_events() 中的 pygame.event.get() 刷新按键状态；
        # 需要游戏窗口处于焦点。两个键同时按下时不修正。
        if self.closed or self.paused:
            return 0

        keys = pygame.key.get_pressed()

        return int(keys[pygame.K_RIGHT]) - int(keys[pygame.K_LEFT])


    # ==========================
    # 判断是否退出或取消运动
    # ==========================

    def is_cancelled(self):

        self.handle_events()

        return (

            not self.running

            or self.paused
        )


    # ==========================
    # 获取界面运行状态
    # ==========================

    def is_running(self):

        return (

            self.running

            and not self.closed
        )


    # ==========================
    # 重置界面任务状态
    # ==========================

    def reset(self):

        self.paused = False

        self.clear_popup()

        self.last_qr = None

        self.last_reward = None

        self.last_state = None

        self.last_key_status = False

        self.last_exit_status = False

        self.last_box_moved = False

        self.last_finished = False

        self.current_message = None

        self.expected_qr = None

        self.push_started_at = None

        self.push_elapsed = 0.0

        self.push_active = False

        self.push_completed = False

        self.push_success = False


    # ==========================
    # 关闭窗口
    # ==========================

    def close(self):

        if self.closed:

            return

        self.running = False

        self.closed = True

        pygame.quit()

        print("Interface encerrada.")
