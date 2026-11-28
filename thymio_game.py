from time import monotonic

from tdmclient import ClientAsync

from maze import START, BOX, EXIT
from robot import Robot
from camara import Camera
from fog_map import FogMap, QR_STOP_POSITIONS
from exploration import Exploration
from navigation import Navigation, DIRECTIONS, NORTH
from puzzle import Puzzle
from ui import GameUI


# ==========================
# 系统配置
# ==========================

LOOP_INTERVAL = 0.05

STOP_TIME = 0.3

SCAN_TIMEOUT = 3.0

SCAN_INTERVAL = 0.2

INITIAL_HEADING = NORTH

# 是否已经确认实体迷宫的物理尺寸
from physical_config import (PHYSICAL_CONFIG_CONFIRMED, NAVIGATION_POSITIONS, SAFE_TURN_POSITIONS, QR_LOCALIZATION, BOX_FINAL_POSITION, PUSH_CLEARANCE_CONFIRMED, KEY_REVEAL_CONFIRMED, CALIBRATED, CONTACT_AREA_RANGE, CONTACT_PROX_RANGE, CONTACT_EDGE_RATIO)

# ==========================
# 游戏控制器
# ==========================

class ThymioGame:

    def __init__(self, client, node):

        self.client = client

        self.robot = Robot(node)

        self.camera = None

        self.ui = None

        self.fog_map = FogMap()

        self.exploration = Exploration(
            self.fog_map
        )

        self.navigation = Navigation(
            heading=INITIAL_HEADING
        )

        self.puzzle = Puzzle()

        self.state = "INITIALIZING"

        self.frame = None

        self.detection = None

        self.finished = False

        self.error = False

        self.last_detection_id = None


    # ==========================
    # 初始化游戏
    # ==========================

    async def initialize(self):

        await self.robot.stop()

        await self.robot.init_sensors()

        self.camera = Camera()

        self.ui = GameUI()

        self.fog_map.enable_physical_mode()

        self.refresh_navigation_positions()

        print("Sistema inicializado.")

        if not (PHYSICAL_CONFIG_CONFIRMED and CALIBRATED and START in NAVIGATION_POSITIONS):

            self.state = "STOPPED"

            self.error = True

            print(
                "Configuração física ainda "
                "não confirmada."
            )

        else:

            self.state = "EXPLORING"


    # ==========================
    # 更新已解锁的导航位置
    # ==========================

    def refresh_navigation_positions(self):

        for position in NAVIGATION_POSITIONS:

            self.fog_map.register_navigation_position(
                position
            )

        for position in SAFE_TURN_POSITIONS:

            self.fog_map.register_safe_turn(
                position
            )


    # ==========================
    # 判断是否取消当前操作
    # ==========================

    def cancelled(self):

        if self.ui is None:

            return True

        return self.ui.is_cancelled()


    # ==========================
    # 更新摄像头画面
    # ==========================

    def update_camera(self):

        self.frame = self.camera.read()

        return self.frame


    # ==========================
    # 更新游戏界面
    # ==========================

    def render(self):

        frame = self.frame

        if (
            frame is not None
            and self.detection is not None
        ):

            frame = self.camera.draw_detection(
                frame.copy(),
                self.detection
            )

        heading = None

        if self.navigation.position_valid:

            heading = self.navigation.get_heading()

        self.ui.render(
            frame=frame,
            fog_map=self.fog_map,
            state=self.state,
            has_key=self.fog_map.has_key,
            exploration=self.exploration,
            puzzle=self.puzzle,
            heading=heading
        )


    # ==========================
    # 停止游戏并显示错误
    # ==========================

    async def fail(self, message):

        await self.robot.stop()

        self.state = "ERROR"

        self.error = True

        print(message)


    # ==========================
    # 停车扫描二维码
    # ==========================

    async def scan_qr(
        self,
        timeout=SCAN_TIMEOUT,
        expected=None
    ):

        await self.robot.stop()

        self.state = "SCANNING"

        self.detection = None

        await self.client.sleep(STOP_TIME)

        start = monotonic()

        while monotonic() - start < timeout:

            if self.cancelled():

                return None

            self.update_camera()

            detection = self.camera.detect_qr(
                self.frame
            )

            self.detection = detection

            self.render()

            if detection is not None:

                qr_id = detection["id"]

                if (
                    expected is None
                    or qr_id == expected
                ):

                    print(
                        f"Código QR detetado: {qr_id}"
                    )

                    return detection

            await self.client.sleep(
                SCAN_INTERVAL
            )

        return None


    # ==========================
    # 二维码定位
    # ==========================

    def localize_qr(self, qr_id):

        # 必须使用经过实际确认的停车位置和朝向

        config = QR_LOCALIZATION.get(qr_id)

        if config is None:

            print(
                f"Localização não calibrada: {qr_id}"
            )

            return False

        position, heading = config

        if position != QR_STOP_POSITIONS.get(qr_id):

            print(
                "Posição incompatível com o mapa."
            )

            return False

        if self.navigation.position_valid and (self.fog_map.robot_position != position or self.navigation.heading != heading):
            return False

        return self.navigation.correct_position(
            self.fog_map,
            position,
            heading
        )


    # ==========================
    # 处理二维码
    # ==========================

    async def process_qr(self, detection):

        if detection is None:

            return False

        qr_id = detection["id"]

        # ==========================
        # 动态箱子二维码
        # ==========================

        if qr_id in ("BOX_left", "BOX_right"):

            self.fog_map.process_box_qr(qr_id)

            if (
                qr_id == "BOX_right"
                and self.puzzle.state == "IDLE"
            ):

                if not self.fog_map.register_box(BOX):

                    await self.fail(
                        "Não foi possível registar a caixa."
                    )

                    return False

            self.puzzle.scan(qr_id)

            return True

        if qr_id == "QR13" and not self.fog_map.box_moved:
            return False

        # ==========================
        # 固定二维码定位
        # ==========================

        if not self.localize_qr(qr_id):
            print("Código fora da pose calibrada.")
            return False

        success = self.fog_map.process_qr(
            qr_id,
            robot_position=self.fog_map.robot_position
        )

        if not success:

            return False

        self.refresh_navigation_positions()

        # ==========================
        # 钥匙二维码
        # ==========================

        if qr_id == "QR13":

            if self.puzzle.state == "FIND_KEY":

                if self.fog_map.obtain_key():

                    self.puzzle.scan("QR13")

                    print("Puzzle concluído.")

            else:

                print(
                    "É necessário resolver o puzzle."
                )

        # ==========================
        # 出口二维码
        # ==========================

        elif qr_id == "QR15":
            await self.robot.stop()
            if self.fog_map.has_key:
                print("Saída autorizada.")
            else:
                self.fog_map.scanned_qrs.discard("QR15")
                print("A saída necessita de uma chave.")

        else:

            self.puzzle.scan(qr_id)

        return True


    # ==========================
    # 观测当前朝向的通道
    # ==========================

    async def observe_front(self):

        await self.robot.stop()

        self.state = "OBSERVE"

        if not self.navigation.position_valid:

            return False

        x, y = self.fog_map.robot_position

        dx, dy = DIRECTIONS[
            self.navigation.heading
        ]

        target = (
            x + dx,
            y + dy
        )

        if not self.fog_map.in_bounds(*target):

            return False

        # 前方红外传感器只能判断近距离障碍
        # 不能单独证明整个目标格子可以安全通行

        if self.robot.has_obstacle():

            print("Obstáculo frontal detetado.")

            return False

        # 只允许进入已经测量的中心导航位置

        if self.fog_map.is_exit_locked(*target):
            return False

        if target not in NAVIGATION_POSITIONS:

            return False

        if self.fog_map.is_wall(*target):

            return False

        if self.fog_map.is_dynamic_obstacle(*target):

            return False

        # 将已测量且当前方向未检测到障碍的
        # 相邻导航位置加入部分地图

        from fog_map import REVEALED

        self.fog_map.observe_cell(
            *target,
            REVEALED
        )

        return self.fog_map.register_navigation_position(
            target
        )


    # ==========================
    # 停车检测其他方向
    # ==========================

    async def observe_directions(self):

        if not self.navigation.position_valid:

            return False

        changed = await self.observe_front()

        # 只有经过实际确认的位置才允许旋转

        if not self.fog_map.can_rotate():

            return changed

        # 顺时针检测其他方向
        # 最后恢复原来的方向

        for index in range(4):

            if self.cancelled():

                return False

            self.state = "OBSERVE"

            success = await self.robot.rotate(
                self.client,
                "RIGHT",
                angle=90,
                cancelled=self.cancelled,
                clearance_confirmed=True
            )

            if not success:

                self.navigation.invalidate_position()

                await self.fail(
                    "Rotação interrompida."
                )

                return False

            self.navigation.confirm_turn("RIGHT")
            self.fog_map.heading = self.navigation.heading

            if await self.observe_front():

                changed = True

            self.update_camera()

            self.render()

        return changed


    # ==========================
    # 执行下一步导航
    # ==========================

    async def move_next(self, target):

        self.state = "MOVING"

        self.detection = None

        if not self.fog_map.is_navigation_walkable(
            *target
        ):

            return False

        success = await self.navigation.execute_step(
            self.client,
            self.robot,
            self.fog_map,
            target,
            cancelled=self.cancelled,
            clearance_confirmed=(
                self.fog_map.can_rotate()
            )
        )

        if not success:

            await self.robot.stop()

            if self.cancelled():

                if not self.navigation.position_valid:

                    await self.fail(
                        "Posição perdida durante o movimento."
                    )

                return False

            if not self.navigation.position_valid:

                await self.fail(
                    "Posição do robô não confirmada."
                )

                return False

            # 停车后尝试识别二维码

            detection = await self.scan_qr()

            if detection is not None:

                await self.process_qr(detection)

                return False

            # 不直接假设前方障碍属于目标格子

            await self.fail(
                "Passagem bloqueada. "
                "Localização do obstáculo não confirmada."
            )

            return False

        # 移动完成后更新观测

        await self.observe_front()

        self.exploration.check_frontier_reached()

        self.fog_map.check_target_reached()

        return True


    # ==========================
    # 普通探索
    # ==========================

    async def explore(self):

        self.state = "EXPLORING"

        # 停车时尝试识别二维码

        self.update_camera()

        detection = self.camera.detect_qr(
            self.frame
        )

        self.detection = detection

        if detection is not None:

            qr_id = detection["id"]

            if qr_id != self.last_detection_id:

                self.last_detection_id = qr_id

                await self.process_qr(detection)

                return

        else:

            self.last_detection_id = None

        # 更新当前朝向的通道信息

        await self.observe_front()

        self.refresh_navigation_positions()

        # A* 或 Frontier 路径规划

        path = self.exploration.plan_next_action()

        if not path or len(path) < 2:

            # 没有路径时尝试检测其他方向

            await self.observe_directions()

            if self.error:

                return

            path = self.exploration.plan_next_action()

        if not path or len(path) < 2:

            await self.fail(
                "Não existem caminhos confirmados."
            )

            return

        target = path[1]

        await self.move_next(target)


    # ==========================
    # 绕过箱子
    # ==========================

    async def bypass_box(self):

        self.state = "BYPASS"

        target = QR_STOP_POSITIONS["QR17"]

        # QR17 附近必须是已经确认的导航位置

        if self.fog_map.is_navigation_walkable(
            *target
        ):

            self.fog_map.set_priority_target(
                target
            )

        # 到达 QR17 附近后停车扫描

        if self.fog_map.robot_position == target:

            detection = await self.scan_qr(
                expected="QR17"
            )

            if detection is None:

                await self.fail(
                    "QR17 não encontrado."
                )

                return

            await self.process_qr(detection)

            return

        # 使用普通探索及路径规划寻找绕行路线

        await self.explore()


    # ==========================
    # 寻找箱子左侧
    # ==========================

    async def seek_box_left(self):

        self.state = "SEEK_LEFT"

        if not self.fog_map.can_rotate():

            await self.fail(
                "Espaço de procura não confirmado."
            )

            return

        # 搜索过程会产生非 90 度方向
        # 因此原来的地图朝向不再有效

        self.navigation.invalidate_position()

        success = await self.puzzle.search_left(
            self.client,
            self.robot,
            self.camera,
            cancelled=self.cancelled,
            clearance_confirmed=True
        )

        if not success:

            await self.fail(
                "Não foi possível encontrar BOX_left."
            )


    # ==========================
    # 对准箱子
    # ==========================

    async def align_box(self):

        self.state = "ALIGN"

        success = await self.puzzle.align_box(
            self.client,
            self.robot,
            self.camera,
            cancelled=self.cancelled,
            clearance_confirmed=(
                self.fog_map.can_rotate()
            )
        )

        if not success:

            if self.puzzle.state == "ERROR":

                await self.fail(
                    "Falha no alinhamento da caixa."
                )


    # ==========================
    # 确认推动条件
    # ==========================

    async def check_push(self):

        self.state = "CHECK_PUSH"

        if not PUSH_CLEARANCE_CONFIRMED:

            await self.fail(
                "Espaço de deslocação da caixa "
                "não confirmado."
            )

            return

        if BOX_FINAL_POSITION is None:

            await self.fail(
                "Posição final da caixa não configurada."
            )

            return

        if not KEY_REVEAL_CONFIRMED:

            await self.fail(
                "Método de verificação do puzzle "
                "não confirmado."
            )

            return

        detection = await self.scan_qr(
            expected="BOX_left"
        )

        if detection is None:

            await self.fail(
                "BOX_left não encontrado."
            )

            return

        if not self.camera.is_centered(detection):

            self.puzzle.state = "ALIGN"

            return

        # 接触距离和正面角度必须通过实物标定
        if CONTACT_AREA_RANGE is None or CONTACT_PROX_RANGE is None or CONTACT_EDGE_RATIO is None:
            await self.fail("Contacto da caixa não calibrado.")
            return
        import numpy as np
        for _ in range(12):
            if self.cancelled():
                return
            d = self.camera.detect_qr(self.camera.read())
            if not d or d["id"] != "BOX_left" or not self.camera.is_centered(d):
                await self.fail("Alinhamento perdido.")
                return
            c = d["corners"]
            edges = np.linalg.norm(c-np.roll(c,1,axis=0),axis=1)
            prox = self.robot.get_proximity()
            if len(prox)<7 or min(edges)<=0 or max(edges)/min(edges)>CONTACT_EDGE_RATIO:
                await self.fail("Ângulo de contacto inválido.")
                return
            area = d["area_ratio"]
            if CONTACT_AREA_RANGE[0]<=area<=CONTACT_AREA_RANGE[1] and CONTACT_PROX_RANGE[0]<=prox[2]<=CONTACT_PROX_RANGE[1]:
                self.puzzle.aligned(confirmed=True)
                return
            if area>CONTACT_AREA_RANGE[1] or prox[2]>CONTACT_PROX_RANGE[1] or self.robot.has_obstacle():
                break
            if not await self.robot.approach_box(self.client,cancelled=self.cancelled):
                break
        await self.fail("Contacto não confirmado.")

    # ==========================
    # 推动箱子
    # ==========================

    async def push_box(self):

        self.state = "PUSH"

        success = await self.puzzle.push(
            self.client,
            self.robot,
            cancelled=self.cancelled,
            clearance_confirmed=(
                PUSH_CLEARANCE_CONFIRMED
            )
        )

        self.navigation.invalidate_position()

        if not success:

            await self.fail(
                "Falha ao empurrar a caixa."
            )


    # ==========================
    # 验证箱子推动结果
    # ==========================

    async def verify_box(self):

        self.state = "VERIFY"

        if not KEY_REVEAL_CONFIRMED:

            await self.fail(
                "Verificação física não configurada."
            )

            return

        detection = await self.scan_qr(
            expected="QR13"
        )

        if detection is None:

            self.puzzle.verify(False)

            await self.fail(
                "Deslocação da caixa não confirmada."
            )

            return

        if not self.fog_map.update_box_position(
            BOX_FINAL_POSITION
        ):

            await self.fail(
                "Nova posição da caixa inválida."
            )

            return

        self.puzzle.verify(True)

        await self.process_qr(detection)


    # ==========================
    # 寻找钥匙
    # ==========================

    async def find_key(self):

        self.state = "FIND_KEY"

        detection = await self.scan_qr(
            expected="QR13"
        )

        if detection is not None:

            await self.process_qr(detection)

            return

        if not self.navigation.position_valid:

            await self.fail(
                "É necessário localizar novamente o robô."
            )

            return

        target = QR_STOP_POSITIONS["QR13"]

        if self.fog_map.is_navigation_walkable(
            *target
        ):

            self.fog_map.set_priority_target(
                target
            )

        await self.explore()


    # ==========================
    # 寻找出口
    # ==========================

    async def find_exit(self):

        self.state = "FIND_EXIT"

        if self.fog_map.reach_exit():
            await self.robot.stop()
            self.state = "FINISHED"
            self.finished = True
            return

        target = EXIT if self.fog_map.is_qr_scanned("QR15") else QR_STOP_POSITIONS["QR15"]

        if self.fog_map.robot_position == target:

            detection = await self.scan_qr(
                expected="QR15"
            )

            if detection is not None:

                await self.process_qr(detection)

            else:

                await self.fail(
                    "Código QR da saída não encontrado."
                )

            return

        if self.fog_map.is_navigation_walkable(
            *target
        ):

            self.fog_map.set_priority_target(
                target
            )

        await self.explore()


    # ==========================
    # 游戏状态机
    # ==========================

    async def step(self):

        puzzle_state = self.puzzle.get_state()

        if puzzle_state == "ERROR":

            await self.fail(
                "Erro durante o puzzle."
            )

        elif puzzle_state == "BYPASS":

            await self.bypass_box()

        elif puzzle_state == "SEEK_LEFT":

            await self.seek_box_left()

        elif puzzle_state == "ALIGN":

            await self.align_box()

        elif puzzle_state == "CHECK_PUSH":

            await self.check_push()

        elif puzzle_state == "PUSH":

            await self.push_box()

        elif puzzle_state == "VERIFY":

            await self.verify_box()

        elif puzzle_state == "FIND_KEY":

            await self.find_key()

        elif (
            puzzle_state == "DONE"
            and self.fog_map.has_key
        ):

            await self.find_exit()

        else:

            await self.explore()


    # ==========================
    # 游戏主循环
    # ==========================

    async def run(self):

        await self.initialize()

        while self.ui.handle_events():

            self.update_camera()

            if self.ui.is_paused():

                await self.robot.stop()

                self.render()

                await self.client.sleep(
                    LOOP_INTERVAL
                )

                continue

            if self.finished or self.error:

                await self.robot.stop()

                self.render()

                await self.client.sleep(
                    LOOP_INTERVAL
                )

                continue

            await self.step()

            self.render()

            await self.client.sleep(
                LOOP_INTERVAL
            )


    # ==========================
    # 释放系统资源
    # ==========================

    async def close(self):

        try:

            await self.robot.stop()

        finally:

            if self.camera is not None:

                self.camera.close()

            if self.ui is not None:

                self.ui.close()

        print("Sistema encerrado.")


# ==========================
# 连接 Thymio
# ==========================

async def main():

    with ClientAsync() as client:

        print("A procurar Thymio...")

        node = await client.wait_for_node()

        start = monotonic()

        while (
            node.status
            != client.NODE_STATUS_AVAILABLE
        ):

            if monotonic() - start > 10:

                raise RuntimeError(
                    "Thymio indisponível."
                )

            await client.sleep(0.1)

        await node.lock()

        print("Thymio conectado!")

        game = None

        try:

            game = ThymioGame(
                client,
                node
            )

            await game.run()

        except KeyboardInterrupt:

            print(
                "Programa interrompido."
            )

        except Exception as error:

            print(
                f"Erro: {error}"
            )

        finally:

            try:

                if game is not None:

                    await game.close()

                else:

                    await node.set_variables({
                        "motor.left.target": [0],
                        "motor.right.target": [0]
                    })

            finally:

                await node.unlock()

                print("Thymio desconectado.")


# ==========================
# 程序入口
# ==========================

if __name__ == "__main__":

    ClientAsync().run_async_program(main)