try:
    import pygame
except ImportError:
    pygame = None

from maze import (
    MAZE,
    START,
    EXIT,
    BOX,
    is_walkable
)

from fog_map import (
    FogMap,
    QR_STOP_POSITIONS
)

from exploration import Exploration
from navigation import Navigation, DIRECTIONS
from puzzle import Puzzle



# ==========================
# 模拟参数
# ==========================

MOVE_INTERVAL = 150

SENSOR_RADIUS = 1

RANDOM_SEED = 42

MAX_STEPS = 3000

# 模拟箱子推动后的坐标
SIMULATED_BOX_FINAL = (19, 2)


class Simulation:

    def __init__(self, headless=False):

        self.ui = None
        if not headless:
            from ui import GameUI
            self.ui = GameUI()

        self.fog_map = FogMap(
            seed=RANDOM_SEED
        )
        self.fog_map.register_box(BOX)

        self.exploration = Exploration(
            self.fog_map
        )

        self.navigation = Navigation()

        self.puzzle = Puzzle()

        self.state = "SIMULATION"

        self.finished = False

        self.step_count = 0

        self.last_move = 0

        self.move_interval = MOVE_INTERVAL

        self.single_step = False

        self.running = True

        self.paused = False

        self.show_full_map = False

        print("Simulação inicializada.")

    # ==========================
    # 重置模拟
    # ==========================

    def reset(self):

        self.fog_map = FogMap(
            seed=RANDOM_SEED
        )
        self.fog_map.register_box(BOX)

        self.exploration = Exploration(
            self.fog_map
        )

        self.navigation = Navigation()

        self.puzzle = Puzzle()

        self.state = "SIMULATION"

        self.finished = False

        self.step_count = 0

        self.last_move = 0

        self.single_step = False

        self.paused = False

        self.ui.paused = False

        self.show_full_map = False

        print("Simulação reiniciada.")

    # ==========================
    # 模拟传感器观测
    # ==========================

    def observe(self):

        self.fog_map.observe_surroundings(
            radius=SENSOR_RADIUS
        )

    # ==========================
    # 模拟识别固定二维码
    # ==========================

    def detect_qrs(self):

        position = self.fog_map.robot_position

        detected = []

        for qr_id, stop_position in (
            QR_STOP_POSITIONS.items()
        ):

            if position == stop_position:

                detected.append(qr_id)

        return detected

    # ==========================
    # 模拟识别箱子二维码
    # ==========================

    def detect_box(self):

        if self.puzzle.state != "IDLE":

            return

        x, y = self.fog_map.robot_position

        bx, by = BOX

        distance = (
            abs(x - bx)
            + abs(y - by)
        )

        # 模拟机器人从箱子右侧发现箱子
        if x > bx and distance <= 2:

            if self.fog_map.get_box_position() == BOX:

                self.fog_map.process_box_qr(
                    "BOX_right"
                )

                self.puzzle.scan(
                    "BOX_right"
                )

                print(
                    "Caixa detetada na simulação."
                )

    # ==========================
    # 处理二维码
    # ==========================

    def process_qrs(self):

        for qr_id in self.detect_qrs():

            # 普通二维码只处理一次
            if (
                qr_id not in ("QR13", "QR15", "QR17")
                and self.fog_map.is_qr_scanned(qr_id)
            ):

                continue

            # 箱子未移动时不能获得钥匙
            if qr_id == "QR13":

                if not self.fog_map.box_moved:

                    continue

            # 避免重复扫描普通 QR17
            if (
                qr_id == "QR17"
                and self.fog_map.is_qr_scanned(qr_id)
                and self.puzzle.state != "BYPASS"
            ):

                continue

            success = self.fog_map.process_qr(
                qr_id,
                robot_position=(
                    self.fog_map.robot_position
                )
            )

            if not success:

                continue

            if qr_id == "QR13":

                if self.fog_map.obtain_key():

                    self.puzzle.scan("QR13")

            elif qr_id == "QR15":
                if self.fog_map.has_key:
                    print("Saída autorizada.")
                else:
                    self.fog_map.scanned_qrs.discard("QR15")

            else:

                self.puzzle.scan(qr_id)

    # ==========================
    # 设置谜题任务目标
    # ==========================

    def update_puzzle_target(self):

        target = None

        if self.puzzle.state == "BYPASS":

            target = QR_STOP_POSITIONS["QR17"]

        elif self.puzzle.state == "FIND_KEY":

            target = QR_STOP_POSITIONS["QR13"]

        elif self.fog_map.has_key:

            target = EXIT if self.fog_map.is_qr_scanned("QR15") else QR_STOP_POSITIONS["QR15"]

        if target is None:

            return

        if target == self.fog_map.robot_position:

            return

        if self.fog_map.is_known_walkable(*target):

            self.fog_map.set_priority_target(
                target
            )

    # ==========================
    # 模拟推箱子
    # 注意：不模拟真实物理碰撞
    # ==========================

    def simulate_puzzle(self):

        state = self.puzzle.get_state()

        # 先从 QR17 停车点移动到箱子左侧，再对准和推动
        if state == "SEEK_LEFT":
            bx, by = self.fog_map.get_box_position()
            contact = (bx - 1, by)
            if self.fog_map.robot_position != contact:
                path = self.exploration.planner.find_path(self.fog_map.robot_position, contact)
                if not path or len(path) < 2:
                    self.puzzle.state = "ERROR"
                else:
                    self.state = "APPROACH_BOX"
                    self.move(path[1])
                return True
            self.navigation.heading = 1
            self.fog_map.process_box_qr("BOX_left")
            self.puzzle.scan("BOX_left")
            self.state = "ALIGN"
            return True

        if state == "ALIGN":
            self.puzzle.state = "CHECK_PUSH"
            self.state = "CHECK_PUSH"
            return True

        if state == "CHECK_PUSH":
            self.puzzle.aligned(confirmed=True)
            self.state = "PUSH"
            return True

        if state == "PUSH":
            old = self.fog_map.get_box_position()
            new = (old[0] + 1, old[1])
            contact = (old[0] - 1, old[1])
            if (self.fog_map.robot_position != contact
                    or self.navigation.heading != 1
                    or not is_walkable(*new)
                    or not is_walkable(*old)
                    or self.fog_map.is_exit_locked(*new)
                    or self.fog_map.is_dynamic_obstacle(*new)):
                self.puzzle.state = "ERROR"
                return True
            self.fog_map.observe_cell(*new, 1)
            if not self.fog_map.update_box_position(new):
                self.puzzle.state = "ERROR"
                return True
            if not self.move(old):
                self.puzzle.state = "ERROR"
                return True
            print(f"Empurrão: robô {contact} -> {old}; caixa {old} -> {new}")
            self.state = "PUSH"
            if new == SIMULATED_BOX_FINAL:
                self.puzzle.state = "VERIFY"
            else:
                self.fog_map.box_moved = False
            return True

        if state == "VERIFY":
            self.puzzle.verify(self.fog_map.get_box_position() == SIMULATED_BOX_FINAL)
            self.state = self.puzzle.get_state()
            return True

        if state == "ERROR":

            self.state = "ERROR"

            self.finished = True

            print("Erro no puzzle simulado.")

            return True

        return False

    # ==========================
    # 模拟执行一步移动
    # ==========================

    def move(self, target):

        current = self.fog_map.robot_position

        dx = target[0] - current[0]

        dy = target[1] - current[1]

        if (dx, dy) not in DIRECTIONS:

            self.state = "ERROR"

            self.finished = True

            print("Movimento inválido.")

            return False

        # 模拟环境碰撞检测
        if not is_walkable(*target):

            self.fog_map.observe_cell(
                *target,
                0
            )

            self.fog_map.set_planned_path(None)

            print("Parede detetada.")

            return False

        if self.fog_map.is_exit_locked(*target):
            return False

        # 检查动态障碍物
        if self.fog_map.is_dynamic_obstacle(
            *target
        ):

            self.fog_map.set_planned_path(None)

            return False

        # 更新模拟机器人朝向
        self.navigation.heading = (
            DIRECTIONS.index((dx, dy))
        )

        success = self.fog_map.update_position(
            *target
        )

        if not success:

            return False

        self.step_count += 1

        self.observe()

        self.exploration.check_frontier_reached()

        self.fog_map.check_target_reached()

        print(
            f"Passo {self.step_count}: "
            f"{target}"
        )

        return True

    # ==========================
    # 模拟执行一次决策
    # ==========================

    def step(self):

        if self.finished:

            return

        if self.step_count >= MAX_STEPS:

            self.finished = True

            self.state = "BLOCKED"

            print(
                "Limite de passos atingido."
            )

            return

        self.observe()

        self.detect_box()

        self.process_qrs()
        if self.fog_map.reach_exit():
            self.finished = True
            self.state = "FINISHED"
            return

        if self.finished:

            return

        # 谜题特殊状态优先执行
        if self.simulate_puzzle():

            return

        self.update_puzzle_target()

        # 使用 A* 或 Frontier
        path = self.exploration.plan_next_action()

        if not path or len(path) < 2:

            self.state = "BLOCKED"

            self.finished = True

            print(
                "Não existem caminhos disponíveis."
            )

            return

        self.state = self.exploration.get_mode()

        self.move(path[1])

    # ==========================
    # 键盘操作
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

                    self.ui.paused = self.paused

                elif event.key == pygame.K_n:

                    self.paused = True

                    self.ui.paused = True

                    self.single_step = True

                elif event.key == pygame.K_r:

                    self.reset()

                elif event.key == pygame.K_m:

                    self.show_full_map = (
                        not self.show_full_map
                    )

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
                        2000,
                        self.move_interval + 30
                    )

    # ==========================
    # 渲染完整地图调试视图
    # 不修改机器人掌握的部分地图
    # ==========================

    def render(self):

        original_map = self.fog_map.known_map

        try:

            if self.show_full_map:

                self.fog_map.known_map = [

                    [
                        2 if (x, y)
                        in self.fog_map.explored

                        else int(value)

                        for x, value in enumerate(row)
                    ]

                    for y, row in enumerate(MAZE)
                ]

            self.ui.render(
                frame=None,
                fog_map=self.fog_map,
                state=self.state,
                has_key=self.fog_map.has_key,
                exploration=self.exploration,
                puzzle=self.puzzle,
                heading=(
                    self.navigation.get_heading()
                )
            )

        finally:

            # 恢复部分地图
            # 完整地图只用于调试显示
            self.fog_map.known_map = original_map

    # ==========================
    # 输出模拟结果
    # ==========================

    def print_results(self):

        print("\n===== RESULTADOS =====")

        print(
            f"Estado final: {self.state}"
        )

        print(
            f"Passos: {self.step_count}"
        )

        print(
            f"Posição final: "
            f"{self.fog_map.robot_position}"
        )

        print(
            f"Exploração: "
            f"{self.fog_map.get_progress():.1f}%"
        )

        print(
            f"Mapa conhecido: "
            f"{self.fog_map.get_known_progress():.1f}%"
        )

        print(
            f"Códigos QR: "
            f"{len(self.fog_map.scanned_qrs)}"
        )

        print(
            f"Regiões desbloqueadas: "
            f"{len(self.fog_map.unlocked_regions)}"
        )

        print(
            f"Caixa deslocada: "
            f"{self.fog_map.box_moved}"
        )

        print(
            f"Chave obtida: "
            f"{self.fog_map.has_key}"
        )

        print(
            f"Puzzle: {self.puzzle.get_state()}"
        )

        print("======================")

    # ==========================
    # 模拟主循环
    # ==========================

    def run(self):

        try:

            while self.running:

                self.handle_events()

                now = pygame.time.get_ticks()

                if self.single_step:

                    self.step()

                    self.single_step = False

                elif (
                    not self.paused
                    and not self.finished
                    and now - self.last_move
                    >= self.move_interval
                ):

                    self.step()

                    self.last_move = now

                self.render()

        finally:

            self.print_results()

            self.ui.close()


# ==========================
# 程序入口
# ==========================

if __name__ == "__main__":

    import sys
    if "--headless" in sys.argv:
        simulation = Simulation(headless=True)
        for _ in range(MAX_STEPS + 100):
            simulation.step()
            if simulation.finished:
                break
        simulation.print_results()
        sys.exit(0 if simulation.state == "FINISHED" else 1)
    simulation = Simulation()
    simulation.run()