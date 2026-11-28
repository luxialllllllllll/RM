import pygame
import cv2
import numpy as np

from maze import START, EXIT, QR_POSITIONS
from maze import ROWS, COLS

from fog_map import (
    UNKNOWN,
    WALL,
    REVEALED,
    EXPLORED
)


# ==========================
# 窗口配置
# ==========================

WINDOW_WIDTH = 1280
WINDOW_HEIGHT = 800

CAMERA_X = 20
CAMERA_Y = 100

CAMERA_WIDTH = 780
CAMERA_HEIGHT = 580

MAP_X = 820
MAP_Y = 100

CELL_SIZE = 14


# ==========================
# 颜色配置
# ==========================

BACKGROUND = (15, 23, 42)
PANEL = (30, 41, 59)

WHITE = (248, 250, 252)
GRAY = (148, 163, 184)

FOG_COLOR = (48, 57, 70)
WALL_COLOR = (8, 12, 20)

REVEALED_COLOR = (147, 197, 253)
EXPLORED_COLOR = (134, 239, 172)

GRID_COLOR = (65, 75, 90)

GREEN = (34, 197, 94)
BLUE = (37, 99, 235)
YELLOW = (250, 204, 21)
RED = (248, 113, 113)
PURPLE = (192, 132, 252)
ORANGE = (251, 146, 60)


# ==========================
# 游戏界面
# ==========================

class GameUI:

    def __init__(self):

        pygame.init()

        self.screen = pygame.display.set_mode(
            (WINDOW_WIDTH, WINDOW_HEIGHT)
        )

        pygame.display.set_caption(
            "Escape Room Robótico Inteligente"
        )

        self.font_title = pygame.font.SysFont(
            "Arial", 28, bold=True
        )

        self.font = pygame.font.SysFont(
            "Arial", 18
        )

        self.font_small = pygame.font.SysFont(
            "Arial", 12
        )

        self.font_value = pygame.font.SysFont(
            "Arial", 20, bold=True
        )

    # ==========================
    # 绘制文字
    # ==========================

    def draw_text(
        self, text, x, y,
        color=WHITE, font=None
    ):

        if font is None:
            font = self.font

        surface = font.render(
            str(text), True, color
        )

        self.screen.blit(surface, (x, y))

    # ==========================
    # 绘制摄像头画面
    # 保留原来的显示方式
    # ==========================

    def draw_camera(self, frame):

        self.draw_text(
            "Câmara em tempo real",
            CAMERA_X,
            CAMERA_Y - 30
        )

        pygame.draw.rect(
            self.screen,
            WALL_COLOR,
            (
                CAMERA_X,
                CAMERA_Y,
                CAMERA_WIDTH,
                CAMERA_HEIGHT
            )
        )

        if frame is None:

            self.draw_text(
                "Sem imagem da câmara",
                CAMERA_X + 250,
                CAMERA_Y + 250,
                GRAY
            )

            return

        # 获取原始画面尺寸
        height, width = frame.shape[:2]

        # 保持画面比例
        scale = min(
            CAMERA_WIDTH / width,
            CAMERA_HEIGHT / height
        )

        new_width = int(width * scale)
        new_height = int(height * scale)

        frame = cv2.resize(
            frame,
            (new_width, new_height)
        )

        # 转换颜色格式
        frame = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2RGB
        )

        # 转换为 Pygame 图像
        surface = pygame.surfarray.make_surface(
            np.transpose(frame, (1, 0, 2))
        )

        # 将画面居中
        x = CAMERA_X + (
            CAMERA_WIDTH - new_width
        ) // 2

        y = CAMERA_Y + (
            CAMERA_HEIGHT - new_height
        ) // 2

        self.screen.blit(surface, (x, y))

    # ==========================
    # 获取格子中心坐标
    # ==========================

    def cell_center(self, position):

        x, y = position

        return (
            MAP_X + x * CELL_SIZE
            + CELL_SIZE // 2,

            MAP_Y + y * CELL_SIZE
            + CELL_SIZE // 2
        )

    # ==========================
    # 绘制地图
    # 只读取机器人掌握的部分地图
    # ==========================

    def draw_map(self, fog_map, exploration=None):

        self.draw_text(
            "Mapa de exploração",
            MAP_X,
            MAP_Y - 30
        )

        colors = {
            UNKNOWN: FOG_COLOR,
            WALL: WALL_COLOR,
            REVEALED: REVEALED_COLOR,
            EXPLORED: EXPLORED_COLOR
        }

        for y in range(ROWS):

            for x in range(COLS):

                state = fog_map.get_cell(x, y)

                color = colors.get(
                    state,
                    FOG_COLOR
                )

                rect = pygame.Rect(
                    MAP_X + x * CELL_SIZE,
                    MAP_Y + y * CELL_SIZE,
                    CELL_SIZE,
                    CELL_SIZE
                )

                pygame.draw.rect(
                    self.screen,
                    color,
                    rect
                )

                pygame.draw.rect(
                    self.screen,
                    GRID_COLOR,
                    rect,
                    1
                )

        # 绘制实际移动轨迹
        self.draw_visited_path(fog_map)

        # 绘制规划路线
        self.draw_planned_path(fog_map)

        # 绘制探索边界
        if exploration is not None:

            self.draw_frontiers(exploration)

        # 绘制入口
        self.draw_marker(START, GREEN, "S")

        # 只有实际探索到出口才显示
        if fog_map.is_explored(*EXIT):

            self.draw_marker(EXIT, RED, "E")

        # 只显示已经扫描的二维码
        for qr_id, position in QR_POSITIONS.items():

            if fog_map.is_qr_scanned(qr_id):

                self.draw_marker(
                    position,
                    YELLOW,
                    qr_id
                )

        # 绘制探索目标
        self.draw_targets(fog_map)

        # 最后绘制机器人
        self.draw_robot(fog_map)

    # ==========================
    # 绘制地图标记
    # ==========================

    def draw_marker(
        self, position, color, label=None
    ):

        center = self.cell_center(position)

        pygame.draw.circle(
            self.screen,
            color,
            center,
            5
        )

        if label is not None:

            text = self.font_small.render(
                str(label),
                True,
                color
            )

            label_rect = text.get_rect(
                topleft=(
                    center[0] + 6,
                    center[1] - 8
                )
            )

            # 防止地图标签超出窗口
            label_rect.clamp_ip(
                self.screen.get_rect()
            )

            self.screen.blit(
                text,
                label_rect
            )

    # ==========================
    # 绘制实际移动轨迹
    # ==========================

    def draw_visited_path(self, fog_map):

        path = fog_map.visited_path

        if len(path) < 2:
            return

        # 只连接相邻格子
        # 避免二维码定位校正产生虚假路线
        for start, end in zip(path, path[1:]):

            distance = (
                abs(start[0] - end[0])
                + abs(start[1] - end[1])
            )

            if distance != 1:
                continue

            pygame.draw.line(
                self.screen,
                GREEN,
                self.cell_center(start),
                self.cell_center(end),
                2
            )

    # ==========================
    # 绘制算法规划路线
    # ==========================

    def draw_planned_path(self, fog_map):

        path = fog_map.planned_path

        if len(path) < 2:
            return

        current = fog_map.robot_position

        # 只显示尚未执行的路线
        if current not in path:
            return

        index = path.index(current)

        path = path[index:]

        if len(path) < 2:
            return

        points = [
            self.cell_center(position)
            for position in path
        ]

        pygame.draw.lines(
            self.screen,
            BLUE,
            False,
            points,
            3
        )

    # ==========================
    # 绘制 Frontier 探索边界
    # ==========================

    def draw_frontiers(self, exploration):

        frontiers = exploration.find_frontiers()

        for position in frontiers:

            pygame.draw.circle(
                self.screen,
                ORANGE,
                self.cell_center(position),
                3
            )

        # 高亮当前选择的探索边界
        frontier = exploration.current_frontier

        if frontier is not None:

            pygame.draw.circle(
                self.screen,
                ORANGE,
                self.cell_center(frontier),
                6,
                2
            )

    # ==========================
    # 绘制等待探索的目标
    # ==========================

    def draw_targets(self, fog_map):

        # 等待探索的目标使用空心圆
        for target in fog_map.pending_targets:

            pygame.draw.circle(
                self.screen,
                PURPLE,
                self.cell_center(target),
                5,
                2
            )

        # 当前探索目标使用实心圆
        target = fog_map.current_target

        if target is not None:

            center = self.cell_center(target)

            pygame.draw.circle(
                self.screen,
                PURPLE,
                center,
                6
            )

            pygame.draw.circle(
                self.screen,
                WHITE,
                center,
                6,
                1
            )

    # ==========================
    # 绘制机器人
    # ==========================

    def draw_robot(self, fog_map):

        center = self.cell_center(
            fog_map.robot_position
        )

        pygame.draw.circle(
            self.screen,
            BLUE,
            center,
            6
        )

        pygame.draw.circle(
            self.screen,
            WHITE,
            center,
            6,
            2
        )

    # ==========================
    # 绘制地图图例
    # ==========================

    def draw_legend(self):

        legend = [
            (FOG_COLOR, "Desconhecido"),
            (WALL_COLOR, "Parede"),
            (REVEALED_COLOR, "Caminho conhecido"),
            (EXPLORED_COLOR, "Caminho explorado"),
            (BLUE, "Robô / Caminho planeado"),
            (PURPLE, "Objetivo"),
            (ORANGE, "Fronteira"),
            (YELLOW, "Código QR")
        ]

        start_y = MAP_Y + ROWS * CELL_SIZE + 12

        for i, (color, label) in enumerate(legend):

            x = MAP_X + (i % 2) * 220

            y = start_y + (i // 2) * 22

            pygame.draw.rect(
                self.screen,
                color,
                (x, y, 12, 12)
            )

            self.draw_text(
                label,
                x + 19,
                y - 1,
                GRAY,
                self.font_small
            )

    # ==========================
    # 绘制路径规划信息
    # ==========================

    def draw_navigation_info(
        self,
        fog_map,
        exploration=None
    ):

        mode = "IDLE"

        if exploration is not None:

            mode = exploration.get_mode()

        target = fog_map.current_target

        target_text = (
            str(target)
            if target is not None
            else "Nenhum"
        )

        reward = (
            fog_map.last_reward
            if fog_map.last_reward is not None
            else "---"
        )

        y = MAP_Y + ROWS * CELL_SIZE + 110

        self.draw_text(
            f"Modo: {mode}",
            MAP_X,
            y,
            ORANGE,
            self.font_small
        )

        self.draw_text(
            f"Objetivo: {target_text}",
            MAP_X + 220,
            y,
            PURPLE,
            self.font_small
        )

        self.draw_text(
            f"Região: {reward}",
            MAP_X,
            y + 20,
            REVEALED_COLOR,
            self.font_small
        )

        self.draw_text(
            f"Posição: {fog_map.robot_position}",
            MAP_X + 220,
            y + 20,
            WHITE,
            self.font_small
        )

    # ==========================
    # 绘制状态卡片
    # ==========================

    def draw_card(
        self, x, title, value, color
    ):

        y = 700
        width = 240
        height = 65

        pygame.draw.rect(
            self.screen,
            PANEL,
            (x, y, width, height),
            border_radius=8
        )

        self.draw_text(
            title,
            x + 12,
            y + 8,
            GRAY,
            self.font_small
        )

        self.draw_text(
            value,
            x + 12,
            y + 30,
            color,
            self.font_value
        )

    # ==========================
    # 绘制游戏状态
    # ==========================

    def draw_status(
        self, fog_map, state, has_key
    ):

        self.draw_card(
            20,
            "Estado",
            state,
            GREEN
        )

        self.draw_card(
            270,
            "Último código QR",
            fog_map.last_qr,
            YELLOW
        )

        key_text = (
            "Encontrada"
            if has_key
            else "Não encontrada"
        )

        self.draw_card(
            520,
            "Chave",
            key_text,
            GREEN if has_key else YELLOW
        )

        self.draw_card(
            770,
            "Mapa conhecido",
            f"{fog_map.get_known_progress():.1f}%",
            REVEALED_COLOR
        )

        self.draw_card(
            1020,
            "Mapa explorado",
            f"{fog_map.get_progress():.1f}%",
            EXPLORED_COLOR
        )

    # ==========================
    # 更新整个游戏界面
    # ==========================

    def render(
        self,
        frame,
        fog_map,
        state="A explorar",
        has_key=False,
        exploration=None
    ):

        self.screen.fill(BACKGROUND)

        self.draw_text(
            "ESCAPE ROOM ROBÓTICO",
            20,
            15,
            WHITE,
            self.font_title
        )

        # 显示实时摄像头
        self.draw_camera(frame)

        # 显示部分地图
        self.draw_map(
            fog_map,
            exploration
        )

        # 显示地图图例
        self.draw_legend()

        # 显示导航信息
        self.draw_navigation_info(
            fog_map,
            exploration
        )

        # 显示游戏状态
        self.draw_status(
            fog_map,
            state,
            has_key
        )

        self.draw_text(
            "ESC - Sair do jogo",
            20,
            778,
            GRAY,
            self.font_small
        )

        if fog_map.clues:
            qr, (_, message) = list(fog_map.clues.items())[-1]
            self.draw_text(f"{qr}: {message}", 20, 75, YELLOW, self.font_small)
        pygame.display.flip()

    # ==========================
    # 处理退出事件
    # ==========================

    def handle_events(self):

        for event in pygame.event.get():

            if event.type == pygame.QUIT:
                return False

            if event.type == pygame.KEYDOWN:

                if event.key == pygame.K_ESCAPE:
                    return False

        return True

    # ==========================
    # 关闭游戏窗口
    # ==========================

    def close(self):

        pygame.quit()


# ==========================
# 独立测试游戏界面
# ==========================

