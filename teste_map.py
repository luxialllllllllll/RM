import pygame

from maze import MAZE, START, EXIT, BOX, PUZZLE
from maze import BOX_right, BOX_left
from maze import QR_POSITIONS, ROWS, COLS
from maze import is_walkable

# ==========================
# 地图显示配置
# ==========================

CELL_SIZE = 25

OFFSET_X = 45
OFFSET_Y = 45

WIDTH = COLS * CELL_SIZE + 90
HEIGHT = ROWS * CELL_SIZE + 110

# ==========================
# 颜色配置
# ==========================

BACKGROUND = (245, 245, 245)

WALL = (45, 45, 45)
PATH = (255, 255, 255)
GRID = (150, 150, 150)

BLACK = (0, 0, 0)
GREEN = (40, 190, 80)
RED = (230, 60, 60)
YELLOW = (255, 210, 0)
BLUE = (40, 130, 255)
PURPLE = (180, 80, 220)

pygame.init()

screen = pygame.display.set_mode((WIDTH, HEIGHT))

pygame.display.set_caption("Mapa completo - Thymio")

font = pygame.font.SysFont("Arial", 13)
font_small = pygame.font.SysFont("Arial", 10, bold=True)

clock = pygame.time.Clock()


# ==========================
# 绘制坐标文字
# ==========================

def draw_text(text, x, y, color=BLACK):

    surface = font.render(str(text), True, color)

    rect = surface.get_rect(center=(x, y))

    screen.blit(surface, rect)


# ==========================
# 绘制地图标记
# ==========================

def draw_marker(position, color, label):

    x, y = position

    rect = pygame.Rect(
        OFFSET_X + x * CELL_SIZE,
        OFFSET_Y + y * CELL_SIZE,
        CELL_SIZE,
        CELL_SIZE
    )

    pygame.draw.rect(screen, color, rect)

    pygame.draw.rect(screen, GRID, rect, 1)

    text = font_small.render(label, True, BLACK)

    screen.blit(
        text,
        text.get_rect(center=rect.center)
    )


# ==========================
# 主循环
# ==========================

running = True

while running:

    # 处理窗口事件
    for event in pygame.event.get():

        if event.type == pygame.QUIT:
            running = False

        elif event.type == pygame.KEYDOWN:

            if event.key == pygame.K_ESCAPE:
                running = False

    screen.fill(BACKGROUND)

    # 绘制 X 坐标
    for x in range(COLS):

        draw_text(
            x,
            OFFSET_X + x * CELL_SIZE + CELL_SIZE // 2,
            OFFSET_Y - 15
        )

    # 绘制 Y 坐标
    for y in range(ROWS):

        draw_text(
            y,
            OFFSET_X - 20,
            OFFSET_Y + y * CELL_SIZE + CELL_SIZE // 2
        )

    # 绘制完整地图和网格
    for y, row in enumerate(MAZE):

        for x, cell in enumerate(row):

            rect = pygame.Rect(
                OFFSET_X + x * CELL_SIZE,
                OFFSET_Y + y * CELL_SIZE,
                CELL_SIZE,
                CELL_SIZE
            )

            color = PATH if cell == "1" else WALL

            pygame.draw.rect(screen, color, rect)

            pygame.draw.rect(screen, GRID, rect, 1)

    # ==========================
    # 绘制特殊区域
    # ==========================

    draw_marker(START, GREEN, "S")
    draw_marker(EXIT, RED, "E")

    # 绘制箱子和箱子两侧
    draw_marker(BOX, GREEN, "B")



    # 绘制钥匙位置
    draw_marker(PUZZLE, PURPLE, "P")

    # 绘制全部二维码
    for qr_id, position in QR_POSITIONS.items():

        draw_marker(position, YELLOW, qr_id)

    # ==========================
    # 获取鼠标对应的地图坐标
    # ==========================

    mouse_x, mouse_y = pygame.mouse.get_pos()

    grid_x = (mouse_x - OFFSET_X) // CELL_SIZE
    grid_y = (mouse_y - OFFSET_Y) // CELL_SIZE

    if 0 <= grid_x < COLS and 0 <= grid_y < ROWS:

        # 高亮鼠标所在格子
        rect = pygame.Rect(
            OFFSET_X + grid_x * CELL_SIZE,
            OFFSET_Y + grid_y * CELL_SIZE,
            CELL_SIZE,
            CELL_SIZE
        )

        pygame.draw.rect(screen, BLUE, rect, 3)

        # 判断是否可以通行
        status = (
            "Livre"
            if is_walkable(grid_x, grid_y)
            else "Parede"
        )

        # 显示当前坐标
        draw_text(
            f"X: {grid_x}    Y: {grid_y}    Estado: {status}",
            WIDTH // 2,
            HEIGHT - 25
        )

    # 刷新画面
    pygame.display.flip()

    # 限制刷新频率
    clock.tick(30)

pygame.quit()