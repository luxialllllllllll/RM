import pygame
import cv2

from maze import (
    MAZE,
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

GRID_COLOR = (43, 53, 68)

ROBOT_COLOR = (0, 229, 255)

START_COLOR = (70, 130, 255)

EXIT_COLOR = (65, 220, 130)

QR_COLOR = (255, 213, 65)

QR_SCANNED_COLOR = (180, 145, 40)

PATH_COLOR = (0, 229, 255)

VISITED_COLOR = (65, 155, 220)

TARGET_COLOR = (190, 130, 255)

FRONTIER_COLOR = (255, 150, 65)

BOX_COLOR = (240, 85, 95)

KEY_COLOR = (255, 220, 80)

SUCCESS_COLOR = (65, 220, 130)

ERROR_COLOR = (255, 85, 100)


# ==========================
# 游戏界面
# ==========================

class GameUI:

    def __init__(self):

        pygame.init()

        self.screen = pygame.display.set_mode(
            (
                WINDOW_WIDTH,
                WINDOW_HEIGHT
            )
        )

        pygame.display.set_caption(
            "Escape Room Robótico Inteligente"
        )

        self.clock = pygame.time.Clock()

        self.font = pygame.font.SysFont(
            "Arial",
            18
        )

        self.small_font = pygame.font.SysFont(
            "Arial",
            14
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

        self.running = True

        self.paused = False

        print("Interface gráfica inicializada.")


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

        for index, line in enumerate(
            lines[:max_lines]
        ):

            self.draw_text(
                line,
                x,
                y + index * 21,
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
        height
    ):

        rect = pygame.Rect(
            x,
            y,
            width,
            height
        )

        pygame.draw.rect(
            self.screen,
            PANEL,
            rect,
            border_radius=10
        )

        pygame.draw.rect(
            self.screen,
            BORDER,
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

        pygame.draw.circle(
            self.screen,
            color,
            (1170, 35),
            6
        )

        self.draw_text(
            state,
            1185,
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

        if frame is None:

            self.draw_text(
                "Sem imagem da câmara",
                area_x + 220,
                area_y + 190,
                GRAY
            )

            return

        # OpenCV 使用 BGR
        # Pygame 使用 RGB

        rgb = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2RGB
        )

        height, width = rgb.shape[:2]

        scale = min(
            area_width / width,
            area_height / height
        )

        new_width = int(width * scale)

        new_height = int(height * scale)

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

        # 绘制所有格子

        for y in range(ROWS):

            for x in range(COLS):

                value = fog_map.get_cell(x, y)

                if value == UNKNOWN:

                    color = UNKNOWN_COLOR

                elif value == WALL:

                    color = WALL_COLOR

                elif value == REVEALED:

                    color = REVEALED_COLOR

                elif value == EXPLORED:

                    color = EXPLORED_COLOR

                else:

                    color = UNKNOWN_COLOR

                if value != UNKNOWN and fog_map.is_exit_locked(x, y):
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

        # 绘制已经经过的路线

        self.draw_visited_path(fog_map)

        # 绘制 A* 规划路线

        self.draw_planned_path(fog_map)

        # 绘制入口和出口

        self.draw_special_positions(fog_map)

        # 绘制二维码

        self.draw_qrs(fog_map)

        # 绘制动态障碍物

        self.draw_obstacles(fog_map)

        # 绘制当前目标

        self.draw_target(fog_map)

        # 绘制 Frontier

        if exploration is not None:

            self.draw_frontier(exploration)

        # 最后绘制机器人
        # 防止机器人被其他元素覆盖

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
                    self.small_font
                )

        for y in range(ROWS):

            if y % 2 == 0:

                self.draw_text(
                    y,
                    MAP_X - 23,
                    MAP_Y + y * CELL_SIZE,
                    GRAY,
                    self.small_font
                )


    # ==========================
    # 绘制已经经过的路线
    # ==========================

    def draw_visited_path(self, fog_map):

        path = fog_map.visited_path

        for position in path:

            pygame.draw.circle(
                self.screen,
                VISITED_COLOR,
                self.cell_center(position),
                3
            )

        # 只连接相邻坐标
        # 避免二维码校正产生虚假的直线轨迹

        for first, second in zip(
            path,
            path[1:]
        ):

            distance = (
                abs(first[0] - second[0])
                + abs(first[1] - second[1])
            )

            if distance != 1:

                continue

            pygame.draw.line(
                self.screen,
                VISITED_COLOR,
                self.cell_center(first),
                self.cell_center(second),
                2
            )


    # ==========================
    # 绘制规划路线
    # ==========================

    def draw_planned_path(self, fog_map):

        path = fog_map.planned_path

        if not path:

            return

        points = [
            self.cell_center(position)

            for position in path
        ]

        if len(points) >= 2:

            pygame.draw.lines(
                self.screen,
                PATH_COLOR,
                False,
                points,
                3
            )

        for point in points:

            pygame.draw.circle(
                self.screen,
                PATH_COLOR,
                point,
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

        # 出口只有在已经解锁
        # 或识别 QR15 后才显示

        if (
            not fog_map.is_unknown(*EXIT)
            or fog_map.is_qr_scanned("QR15")
        ):

            pygame.draw.rect(
                self.screen,
                ERROR_COLOR if fog_map.is_exit_locked(*EXIT) else EXIT_COLOR,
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

            # 未解锁区域的二维码不显示

            if (
                fog_map.is_unknown(x, y)
                and not scanned
            ):

                continue

            color = (
                QR_SCANNED_COLOR
                if scanned
                else QR_COLOR
            )

            center = self.cell_center(
                position
            )

            pygame.draw.circle(
                self.screen,
                color,
                center,
                5
            )

            # 显示二维码编号

            number = qr_id.replace(
                "QR",
                ""
            )

            surface = self.small_font.render(
                number,
                True,
                WHITE
            )

            self.screen.blit(
                surface,
                (
                    center[0] + 5,
                    center[1] - 13
                )
            )


    # ==========================
    # 绘制动态障碍物
    # ==========================

    def draw_obstacles(self, fog_map):

        obstacles = (
            fog_map.get_dynamic_obstacles()
        )

        for x, y in obstacles:

            rect = self.cell_rect(x, y)

            pygame.draw.rect(
                self.screen,
                BOX_COLOR,
                rect.inflate(-3, -3),
                border_radius=2
            )

        # 箱子使用额外边框标记

        box = fog_map.get_box_position()

        if box is not None:

            pygame.draw.rect(
                self.screen,
                WHITE,
                self.cell_rect(*box),
                width=2
            )


    # ==========================
    # 绘制当前目标
    # ==========================

    def draw_target(self, fog_map):

        target = fog_map.current_target

        if target is None:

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

        if frontier is None:

            return

        pygame.draw.circle(
            self.screen,
            FRONTIER_COLOR,
            self.cell_center(frontier),
            CELL_SIZE // 2,
            width=3
        )


    # ==========================
    # 绘制机器人及朝向
    # ==========================

    def draw_robot(
        self,
        fog_map,
        heading=None
    ):

        center = self.cell_center(
            fog_map.robot_position
        )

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

        directions = {
            "NORTH": (0, -1),
            "EAST": (1, 0),
            "SOUTH": (0, 1),
            "WEST": (-1, 0),

            0: (0, -1),
            1: (1, 0),
            2: (0, 1),
            3: (-1, 0)
        }

        if heading not in directions:

            return

        dx, dy = directions[heading]

        end = (
            center[0] + dx * 12,
            center[1] + dy * 12
        )

        pygame.draw.line(
            self.screen,
            WHITE,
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

            ("Robô", ROBOT_COLOR),

            ("Código QR", QR_COLOR),

            ("Objetivo", TARGET_COLOR),

            ("Fronteira", FRONTIER_COLOR),

            ("Caixa", BOX_COLOR),

            ("Caminho A*", PATH_COLOR),

            ("Entrada", START_COLOR),

            ("Saída", EXIT_COLOR),
            ("Saída bloqueada", ERROR_COLOR)
        ]

        start_x = 830
        start_y = 597

        column_width = 145

        for index, (label, color) in enumerate(
            items
        ):

            column = index % 4
            row = index // 4

            x = start_x + column * column_width

            y = start_y + row * 15

            pygame.draw.rect(
                self.screen,
                color,
                (x, y, 10, 10)
            )

            self.draw_text(
                label,
                x + 15,
                y - 3,
                GRAY,
                self.small_font
            )


    # ==========================
    # 绘制数据卡片
    # ==========================

    def draw_stat_card(
        self,
        x,
        y,
        width,
        height,
        label,
        value,
        color=WHITE
    ):

        self.draw_panel(
            x,
            y,
            width,
            height
        )

        self.draw_text(
            label,
            x + 14,
            y + 10,
            GRAY,
            self.small_font
        )

        self.draw_text(
            value,
            x + 14,
            y + 33,
            color,
            self.value_font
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

        self.draw_text(
            f"Posição estimada: {position}",
            830,
            710
        )

        self.draw_text(
            f"Direção: {heading or '--'}",
            1110,
            710
        )

        self.draw_text(
            f"Algoritmo: {mode}",
            830,
            740,
            ROBOT_COLOR
        )

        self.draw_text(
            f"Objetivo: {target or '--'}",
            1110,
            740,
            TARGET_COLOR
        )

        self.draw_text(
            f"Fronteira: {frontier or '--'}",
            830,
            770,
            FRONTIER_COLOR
        )

        path_length = max(
            0,
            len(fog_map.planned_path) - 1
        )

        self.draw_text(
            f"Caminho: {path_length} passos",
            1110,
            770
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

        if not clues:

            message = (
                "Nenhuma pista encontrada."
            )

        else:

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

        self.draw_wrapped_text(
            message,
            40,
            775,
            720,
            WHITE,
            max_lines=3
        )


    # ==========================
    # 绘制谜题和钥匙状态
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

        states = {

            "IDLE": "Por descobrir",

            "BYPASS": "A contornar",

            "SEEK_LEFT": "A procurar",

            "ALIGN": "A alinhar",

            "CHECK_PUSH": "A verificar",

            "PUSH": "A empurrar",

            "VERIFY": "A confirmar",

            "FIND_KEY": "À procura da chave",

            "DONE": "Resolvido",

            "ERROR": "Erro"
        }

        label = states.get(
            puzzle_state,
            puzzle_state
        )

        key_obtained = (
            has_key or fog_map.has_key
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
            835,
            BOX_COLOR
        )

        if key_obtained:

            key_text = "Chave: Obtida"

            key_color = SUCCESS_COLOR

        else:

            key_text = "Chave: Em falta"

            key_color = GRAY

        self.draw_text(
            key_text,
            1200,
            835,
            key_color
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


    # ==========================
    # 渲染完整界面
    # ==========================

    def render(
        self,
        frame,
        fog_map,
        state="A explorar",
        has_key=False,
        exploration=None,
        puzzle=None,
        heading=None
    ):

        self.screen.fill(BACKGROUND)

        if self.paused:

            state = "PAUSED"

        self.draw_header(state)

        self.draw_camera(frame)

        self.draw_map(
            fog_map,
            exploration,
            heading
        )

        self.draw_legend()

        self.draw_progress(fog_map)

        self.draw_clue(fog_map)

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

        pygame.display.flip()

        self.clock.tick(FPS)


    # ==========================
    # 处理窗口事件
    # ==========================

    def handle_events(self):

        for event in pygame.event.get():

            if event.type == pygame.QUIT:

                self.running = False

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
    # 判断是否退出
    # ==========================

    def is_cancelled(self):

        self.handle_events()

        return (
            not self.running
            or self.paused
        )


    # ==========================
    # 关闭窗口
    # ==========================

    def close(self):

        self.running = False

        pygame.quit()

        print("Interface encerrada.")