# ==========================
# 地图方向
# ==========================

NORTH = 0
EAST = 1
SOUTH = 2
WEST = 3

DIRECTIONS = (
    (0, -1),
    (1, 0),
    (0, 1),
    (-1, 0)
)


class Navigation:

    def __init__(self, heading=NORTH):

        self.heading = heading
        self.position_valid = True

    # 计算运动指令
    def commands(self, current, target):

        delta = (
            target[0] - current[0],
            target[1] - current[1]
        )

        if delta not in DIRECTIONS:

            raise ValueError("Passo inválido.")

        desired = DIRECTIONS.index(delta)

        turn = (desired - self.heading) % 4

        return {
            0: [],
            1: ["RIGHT"],
            2: [],
            3: ["LEFT"]
        }[turn] + (["BACKWARD"] if turn == 2 else ["FORWARD"])

    # 更新方向
    def confirm_turn(self, command):

        if command == "RIGHT":

            self.heading = (self.heading + 1) % 4

        elif command == "LEFT":

            self.heading = (self.heading - 1) % 4

    # ==========================
    # 执行一个路径单位
    # ==========================

    async def execute_step(
        self,
        client,
        robot,
        fog_map,
        target,
        cancelled=None,
        clearance_confirmed=False
    ):

        if not self.position_valid:

            print("Posição não confirmada.")

            return False

        if not fog_map.is_navigation_walkable(*target):

            print("Destino bloqueado ou desconhecido.")

            return False

        current = fog_map.robot_position

        commands = self.commands(current, target)

        # 转向前必须确认物理空间
        if any(c in ("LEFT", "RIGHT") for c in commands):

            if not clearance_confirmed:

                await robot.stop()

                print("Rotação não autorizada.")

                return False

        try:

            for command in commands:

                if cancelled and cancelled():

                    return False

                if command in ("LEFT", "RIGHT"):

                    success = await robot.rotate(
                        client,
                        command,
                        angle=90,
                        cancelled=cancelled,
                        clearance_confirmed=clearance_confirmed
                    )

                    if not success:

                        self.position_valid = False

                        return False

                    self.confirm_turn(command)

                elif command == "FORWARD":

                    # 转向后重新检测前方

                    if robot.has_obstacle():

                        print("Passagem bloqueada.")

                        return False

                    success = await robot.move_cell(
                        client,
                        cancelled=cancelled
                    )

                    if not success:

                        self.position_valid = False

                        return False

                elif command == "BACKWARD":
                    if robot.has_rear_obstacle():
                        return False
                    if not await robot.move_cell_backward(client, cancelled=cancelled):
                        self.position_valid = False
                        return False

            fog_map.heading = self.heading
            # 更新估计位置

            if not fog_map.update_position(*target):

                self.position_valid = False

                return False

            print(f"Posição estimada: {target}")

            return True

        except Exception:

            self.position_valid = False

            raise

        finally:

            await robot.stop()

    # ==========================
    # 二维码定位校正
    # ==========================

    def correct_position(
        self,
        fog_map,
        position,
        heading
    ):

        if heading not in range(4):

            return False

        if not fog_map.update_position(*position):

            return False

        self.heading = heading
        fog_map.heading = heading

        self.position_valid = True

        print(f"Posição corrigida: {position}")

        return True

    def get_heading(self):

        return (
            "NORTH",
            "EAST",
            "SOUTH",
            "WEST"
        )[self.heading]

    # 位置不确定时禁止继续自动导航
    def invalidate_position(self):

        self.position_valid = False