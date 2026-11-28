import pygame

from maze import MAZE, START, QR_POSITIONS
from maze import is_walkable

from fog_map import (
    FogMap,
    QR_STOP_POSITIONS,
    UNKNOWN,
    WALL,
    REVEALED,
    EXPLORED
)

from exploration import Exploration


# ==========================
# 模拟参数
# ==========================

CELL_SIZE = 23

ROWS = len(MAZE)
COLS = max(len(row) for row in MAZE)

OFFSET_X = 40
OFFSET_Y = 45

MAP_WIDTH = COLS * CELL_SIZE
MAP_HEIGHT = ROWS * CELL_SIZE

WIDTH = MAP_WIDTH + 400
HEIGHT = MAP_HEIGHT + 100

# 每次移动的时间间隔（毫秒）
MOVE_INTERVAL = 150

# 模拟传感器探测范围
SENSOR_RADIUS = 1

# 随机种子
RANDOM_SEED = 42


# ==========================
# 颜色配置
# ==========================

BACKGROUND = (15, 20, 30)
PANEL = (25, 33, 46)

UNKNOWN_COLOR = (48, 57, 70)
WALL_COLOR = (8, 11, 16)

REVEALED_COLOR = (147, 197, 253)
EXPLORED_COLOR = (134, 239, 172)

GRID_COLOR = (65, 75, 90)

WHITE = (240, 240, 240)
GRAY = (160, 170, 185)

BLUE = (37, 99, 235)
GREEN = (34, 197, 94)
YELLOW = (250, 204, 21)
PURPLE = (192, 132, 252)
ORANGE = (251, 146, 60)
RED = (239, 68, 68)


# ==========================
# 模拟系统
# ==========================

class Simulation:

    def __init__(self):

        pygame.init()

        self.screen = pygame.display.set_mode(
            (WIDTH, HEIGHT)
        )

        pygame.display.set_caption(
            "Thymio - Exploracao Autonoma"
        )

        self.clock = pygame.time.Clock()

        self.font = pygame.font.SysFont(
            "Arial", 16
        )

        self.font_small = pygame.font.SysFont(
            "Arial", 12
        )

        self.font_title = pygame.font.SysFont(
            "Arial", 23, bold=True
        )

        self.font_number = pygame.font.SysFont(
            "Arial", 26, bold=True
        )

        self.running = True

        self.reset()


    # ==========================
    # 初始化模拟状态
    # ==========================

    def reset(self):

        self.fog_map = FogMap(
            seed=RANDOM_SEED
        )

        self.exploration = Exploration(
            self.fog_map
        )

        self.paused = True

        self.show_full_map = False

        self.move_interval = MOVE_INTERVAL

        self.last_move_time = 0

        self.total_steps = 0

        self.total_replans = 0

        self.status = "Pronto"

        self.last_detected_qr = None

        self.last_unlocked_region = None

        self.finished = False

        # 获取初始位置附近的地图
        self.fog_map.observe_surroundings(
            SENSOR_RADIUS
        )

        print("Simulação inicializada.")


    # ==========================
    # 获取格子的屏幕中心坐标
    # ==========================

    def cell_center(self, position):

        x, y = position

        return (
            OFFSET_X + x * CELL_SIZE
            + CELL_SIZE // 2,

            OFFSET_Y + y * CELL_SIZE
            + CELL_SIZE // 2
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
    # 检测当前位置的二维码
    # 模拟实体摄像头扫码
    # ==========================

    def detect_qr(self):

        position = self.fog_map.robot_position

        detected = None

        for qr_id, stop_position in (
            QR_STOP_POSITIONS.items()
        ):

            if qr_id not in QR_POSITIONS:
                continue

            if position == stop_position:

                detected = qr_id

                break

        # 离开二维码位置后允许再次识别
        if detected is None:

            self.last_detected_qr = None

            return False

        # 避免停在原地时重复扫码
        if detected == self.last_detected_qr:

            return False

        self.last_detected_qr = detected

        # 判断是否首次扫描
        first_scan = (
            not self.fog_map.is_qr_scanned(
                detected
            )
        )

        success = self.fog_map.process_qr(
            detected,
            robot_position=position
        )

        if not success:
            return False

        if self.fog_map.last_reward is not None:

            self.last_unlocked_region = (
                self.fog_map.last_reward
            )

        if first_scan:

            self.status = (
                f"QR encontrado: {detected}"
            )

        return True


    # ==========================
    # 重新规划路线
    # ==========================

    def replan(self):

        self.total_replans += 1

        path = self.exploration.plan_next_action()

        if path is None:

            self.status = (
                "Sem caminhos acessíveis"
            )

            self.finished = True

            self.paused = True

            print(
                "Exploração terminada: "
                "sem caminhos acessíveis."
            )

            return False

        return True


    # ==========================
    # 执行一次模拟移动
    # ==========================

    def step(self):

        if self.finished:
            return

        # 记录当前已知地图
        before = [
            row.copy()
            for row in self.fog_map.known_map
        ]

        # 模拟传感器观测
        self.fog_map.observe_surroundings(
            SENSOR_RADIUS
        )

        # 判断是否发现新的地图信息
        map_changed = (
            before != self.fog_map.known_map
        )

        # 检测当前位置的二维码
        qr_detected = self.detect_qr()

        # 判断是否到达探索边界
        frontier_reached = (
            self.exploration.check_frontier_reached()
        )

        # 出现新信息时重新规划
        if (
            map_changed
            or qr_detected
            or frontier_reached
            or not self.fog_map.planned_path
        ):

            if not self.replan():
                return

        # 获取下一步移动位置
        next_position = (
            self.exploration.get_next_step()
        )

        # 当前路线已经执行完毕
        if next_position is None:

            if not self.replan():
                return

            next_position = (
                self.exploration.get_next_step()
            )

        # 防止机器人在原地无限规划
        if next_position is None:

            self.status = (
                "Sem progresso na exploração"
            )

            self.paused = True

            print(
                "Exploração interrompida: "
                "sem progresso."
            )

            return

        # ==========================
        # 模拟物理环境碰撞检测
        # 真实地图仅用于模拟环境
        # ==========================

        if not is_walkable(*next_position):

            self.fog_map.observe_cell(
                *next_position,
                WALL
            )

            self.fog_map.set_planned_path(
                None
            )

            self.status = (
                "Obstáculo detetado"
            )

            return

        # 更新机器人实际位置
        success = self.fog_map.update_position(
            *next_position
        )

        if not success:

            self.paused = True

            self.status = "Erro de posição"

            return

        self.total_steps += 1

        # 更新运行状态
        mode = self.exploration.get_mode()

        if mode == "TARGET":

            self.status = (
                "A navegar até ao objetivo"
            )

        elif mode == "FRONTIER":

            self.status = (
                "A explorar uma fronteira"
            )

        # 到达新位置后立即检测二维码
        self.detect_qr()


    # ==========================
    # 绘制地图坐标
    # ==========================

    def draw_coordinates(self):

        for x in range(COLS):

            self.draw_text(
                x,
                OFFSET_X + x * CELL_SIZE + 5,
                OFFSET_Y - 20,
                GRAY,
                self.font_small
            )

        for y in range(ROWS):

            self.draw_text(
                y,
                OFFSET_X - 25,
                OFFSET_Y + y * CELL_SIZE + 4,
                GRAY,
                self.font_small
            )


    # ==========================
    # 绘制部分地图
    # ==========================

    def draw_map(self):

        colors = {
            UNKNOWN: UNKNOWN_COLOR,
            WALL: WALL_COLOR,
            REVEALED: REVEALED_COLOR,
            EXPLORED: EXPLORED_COLOR
        }

        for y in range(ROWS):

            for x in range(COLS):

                state = self.fog_map.get_cell(
                    x, y
                )

                # 调试模式显示完整地图
                # 不影响算法掌握的信息
                if (
                    self.show_full_map
                    and state == UNKNOWN
                ):

                    if is_walkable(x, y):

                        color = (100, 110, 125)

                    else:

                        color = WALL_COLOR

                else:

                    color = colors.get(
                        state,
                        UNKNOWN_COLOR
                    )

                rect = pygame.Rect(
                    OFFSET_X + x * CELL_SIZE,
                    OFFSET_Y + y * CELL_SIZE,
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


    # ==========================
    # 绘制机器人历史轨迹
    # ==========================

    def draw_visited_path(self):

        path = self.fog_map.visited_path

        if len(path) < 2:
            return

        points = [
            self.cell_center(position)
            for position in path
        ]

        pygame.draw.lines(
            self.screen,
            GREEN,
            False,
            points,
            2
        )


    # ==========================
    # 绘制当前规划路线
    # ==========================

    def draw_planned_path(self):

        path = self.fog_map.planned_path

        if len(path) < 2:
            return

        current = self.fog_map.robot_position

        # 只显示尚未执行的路线
        if current in path:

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
            4
        )


    # ==========================
    # 绘制探索边界
    # ==========================

    def draw_frontiers(self):

        frontiers = (
            self.exploration.find_frontiers()
        )

        for position in frontiers:

            center = self.cell_center(
                position
            )

            pygame.draw.circle(
                self.screen,
                ORANGE,
                center,
                4
            )

        # 高亮当前选择的探索边界
        frontier = (
            self.exploration.current_frontier
        )

        if frontier is not None:

            center = self.cell_center(
                frontier
            )

            pygame.draw.circle(
                self.screen,
                ORANGE,
                center,
                10,
                3
            )


    # ==========================
    # 绘制二维码
    # ==========================

    def draw_qrs(self):

        for qr_id, position in (
            QR_POSITIONS.items()
        ):

            scanned = (
                self.fog_map.is_qr_scanned(
                    qr_id
                )
            )

            # 未扫描的二维码默认隐藏
            if (
                not scanned
                and not self.show_full_map
            ):

                continue

            center = self.cell_center(
                position
            )

            color = (
                YELLOW if scanned
                else GRAY
            )

            pygame.draw.circle(
                self.screen,
                color,
                center,
                9
            )

            label = qr_id.replace(
                "QR", ""
            )

            text = self.font_small.render(
                label,
                True,
                WALL_COLOR
            )

            self.screen.blit(
                text,
                text.get_rect(center=center)
            )


    # ==========================
    # 绘制当前探索目标
    # ==========================

    def draw_targets(self):

        for target in (
            self.fog_map.pending_targets
        ):

            center = self.cell_center(
                target
            )

            pygame.draw.circle(
                self.screen,
                PURPLE,
                center,
                6,
                2
            )

        target = self.fog_map.current_target

        if target is None:
            return

        center = self.cell_center(target)

        pygame.draw.circle(
            self.screen,
            PURPLE,
            center,
            10
        )

        pygame.draw.circle(
            self.screen,
            WHITE,
            center,
            10,
            2
        )


    # ==========================
    # 绘制机器人
    # ==========================

    def draw_robot(self):

        center = self.cell_center(
            self.fog_map.robot_position
        )

        pygame.draw.circle(
            self.screen,
            BLUE,
            center,
            9
        )

        pygame.draw.circle(
            self.screen,
            WHITE,
            center,
            9,
            2
        )


    # ==========================
    # 绘制右侧信息面板
    # ==========================

    def draw_panel(self):

        x = OFFSET_X + MAP_WIDTH + 25

        pygame.draw.rect(
            self.screen,
            PANEL,
            (
                x - 10,
                OFFSET_Y,
                315,
                MAP_HEIGHT
            ),
            border_radius=10
        )

        y = OFFSET_Y + 15

        self.draw_text(
            "Exploração Autónoma",
            x,
            y,
            WHITE,
            self.font_title
        )

        y += 45

        information = [
            (
                "Estado",
                self.status
            ),
            (
                "Modo",
                self.exploration.get_mode()
            ),
            (
                "Posição",
                self.fog_map.robot_position
            ),
            (
                "Objetivo",
                self.fog_map.current_target
            ),
            (
                "Último QR",
                self.fog_map.last_qr
            ),
            (
                "Última região",
                self.last_unlocked_region
            ),
            (
                "Regiões desbloqueadas",
                len(self.fog_map.unlocked_regions)
            ),
            (
                "Objetivos pendentes",
                len(self.fog_map.pending_targets)
            ),
            (
                "Objetivos concluídos",
                len(self.fog_map.completed_targets)
            ),
            (
                "Movimentos",
                self.total_steps
            ),
            (
                "Replaneamentos",
                self.total_replans
            ),
            (
                "Mapa conhecido",
                f"{self.fog_map.get_known_progress():.1f}%"
            ),
            (
                "Mapa explorado",
                f"{self.fog_map.get_progress():.1f}%"
            )
        ]

        for label, value in information:

            self.draw_text(
                label,
                x,
                y,
                GRAY,
                self.font_small
            )

            self.draw_text(
                value,
                x,
                y + 15,
                WHITE
            )

            y += 40

        y += 10

        self.draw_text(
            "Legenda",
            x,
            y,
            WHITE,
            self.font_title
        )

        y += 32

        legend = [
            (UNKNOWN_COLOR, "Desconhecido"),
            (WALL_COLOR, "Parede"),
            (REVEALED_COLOR, "Caminho conhecido"),
            (EXPLORED_COLOR, "Caminho explorado"),
            (BLUE, "Robô / Caminho planeado"),
            (PURPLE, "Objetivo"),
            (ORANGE, "Fronteira"),
            (YELLOW, "Código QR")
        ]

        for color, label in legend:

            pygame.draw.rect(
                self.screen,
                color,
                (x, y + 3, 13, 13)
            )

            self.draw_text(
                label,
                x + 23,
                y,
                WHITE,
                self.font_small
            )

            y += 19


    # ==========================
    # 绘制操作提示
    # ==========================

    def draw_controls(self):

        self.draw_text(
            "SPACE: Iniciar/Pausa   "
            "N: Passo   "
            "M: Mapa completo   "
            "R: Reiniciar   "
            "+/-: Velocidade   "
            "ESC: Sair",
            20,
            HEIGHT - 30,
            GRAY,
            self.font_small
        )


    # ==========================
    # 绘制完整界面
    # ==========================

    def render(self):

        self.screen.fill(BACKGROUND)

        self.draw_coordinates()

        self.draw_map()

        self.draw_visited_path()

        self.draw_planned_path()

        self.draw_frontiers()

        self.draw_qrs()

        self.draw_targets()

        self.draw_robot()

        self.draw_panel()

        self.draw_controls()

        pygame.display.flip()


    # ==========================
    # 处理键盘事件
    # ==========================

    def handle_events(self):

        for event in pygame.event.get():

            if event.type == pygame.QUIT:

                self.running = False

            elif event.type == pygame.KEYDOWN:

                if event.key == pygame.K_ESCAPE:

                    self.running = False

                elif event.key == pygame.K_SPACE:

                    if not self.finished:

                        self.paused = (
                            not self.paused
                        )

                elif event.key == pygame.K_n:

                    if self.paused:

                        self.step()

                elif event.key == pygame.K_m:

                    self.show_full_map = (
                        not self.show_full_map
                    )

                elif event.key == pygame.K_r:

                    self.reset()

                elif event.key in (
                    pygame.K_PLUS,
                    pygame.K_EQUALS,
                    pygame.K_KP_PLUS
                ):

                    self.move_interval = max(
                        30,
                        self.move_interval - 30
                    )

                elif event.key in (
                    pygame.K_MINUS,
                    pygame.K_KP_MINUS
                ):

                    self.move_interval = min(
                        1000,
                        self.move_interval + 30
                    )


    # ==========================
    # 主循环
    # ==========================

    def run(self):

        while self.running:

            self.handle_events()

            now = pygame.time.get_ticks()

            if not self.paused:

                if (
                    now - self.last_move_time
                    >= self.move_interval
                ):

                    self.step()

                    self.last_move_time = now

            self.render()

            self.clock.tick(30)

        pygame.quit()


# ==========================
# 程序入口
# ==========================

if __name__ == "__main__":

    simulation = Simulation()

    simulation.run()