"""Thymio 实体校准工具，放在 RM 项目根目录。"""
import ast
import math
import re
from pathlib import Path
from statistics import median
from time import monotonic

from tdmclient import ClientAsync
from robot import Robot, SPEED, TURN_SPEED, SLOW_SPEED, PUSH_SPEED
from camara import Camera

CONFIG = Path(__file__).with_name('physical_config.py')


def number(prompt, minimum, maximum, default=None):
    while True:
        raw = input(prompt).strip().replace(',', '.')
        try:
            value = float(raw) if raw else float(default)
            if math.isfinite(value) and minimum <= value <= maximum:
                return value
        except (ValueError, TypeError):
            pass
        print(f'Introduza um valor entre {minimum} e {maximum}.')


def confirm(message):
    return input(message + ' [s/N]: ').strip().lower() == 's'


def save_values(values):
    # 仅修改指定参数，保留其余配置，禁止自动启动正式导航
    source = CONFIG.read_text(encoding='utf-8-sig')
    values = dict(values, CALIBRATED=False, PHYSICAL_CONFIG_CONFIRMED=False)
    for key, value in values.items():
        source, count = re.subn(r'^' + re.escape(key) + r'\s*=.*$',
                               lambda _: f'{key} = {value!r}', source, flags=re.M)
        if count != 1:
            raise RuntimeError(f'Parâmetro não encontrado ou duplicado: {key}')
    ast.parse(source)
    backup = CONFIG.with_suffix('.py.bak')
    if not backup.exists():
        backup.write_bytes(CONFIG.read_bytes())
    temp = CONFIG.with_suffix('.tmp')
    temp.write_text(source, encoding='utf-8')
    temp.replace(CONFIG)
    print('Parâmetros guardados. Navegação autónoma continua desativada.')


def emergency():
    # Windows 终端中按 ESC 或 Q 停止当前动作
    try:
        import msvcrt
        while msvcrt.kbhit():
            if msvcrt.getwch().lower() in ('\x1b', 'q'):
                return True
    except ImportError:
        pass
    return False


async def pulse(client, robot, left, right, duration, mode):
    # 独立校准动作，不修改 robot.py 的正式运行安全开关
    if not 0 < duration <= 2:
        raise ValueError('Duração inválida.')
    try:
        start = monotonic()
        while monotonic() - start < duration:
            p = robot.get_proximity()
            if len(p) < 7 or emergency():
                return False
            if mode == 'front': blocked = robot.has_obstacle()
            elif mode == 'rear': blocked = robot.has_rear_obstacle()
            elif mode == 'turn': blocked = robot.has_obstacle() or robot.has_rear_obstacle()
            elif mode == 'push': blocked = max(p[0], p[4], p[5], p[6]) >= 3000
            else: raise ValueError('Modo inválido.')
            if blocked:
                print('Movimento interrompido: obstáculo.')
                return False
            await robot.move(left, right)
            await client.sleep(0.05)
        return True
    finally:
        await robot.stop()
        await client.sleep(0.3)


async def measure(client, robot, mode, target):
    # 重复三次，使用中位数减少偶然误差
    commands = {'front': (SPEED, SPEED), 'rear': (-SLOW_SPEED, -SLOW_SPEED),
                'left': (-TURN_SPEED, TURN_SPEED), 'right': (TURN_SPEED, -TURN_SPEED)}
    left, right = commands[mode]
    duration = number('Duração de cada ensaio em segundos [0.5]: ', .1, 2, .5)
    samples = []
    for i in range(3):
        if not confirm(f'Ensaio {i+1}/3: robô reposicionado, espaço livre e pronto?'):
            return None
        if not await pulse(client, robot, left, right, duration,
                           'turn' if mode in ('left','right') else mode):
            return None
        unit = 'graus' if mode in ('left','right') else 'cm'
        actual = number(f'Medida real ({unit}): ', .01, 1000)
        samples.append(duration * target / actual)
    estimate = median(samples)
    print(f'Tempo estimado: {estimate:.3f} s; ensaios: {samples}')
    if not .05 <= estimate <= 3:
        print('Valor fora dos limites do controlador. Rever a medição.')
        return None
    if max(samples) / min(samples) > 1.25:
        print('Resultados inconsistentes. Repita os ensaios.')
        return None
    return round(estimate, 4)


async def main():
    with ClientAsync() as client:
        node = await client.wait_for_node()
        start = monotonic()
        while node.status != client.NODE_STATUS_AVAILABLE:
            if monotonic()-start > 10:
                raise RuntimeError('Thymio indisponível.')
            await client.sleep(.1)
        await node.lock()
        robot = Robot(node)
        values = {}
        turns = {}
        try:
            await robot.stop()
            await robot.init_sensors()
            print('Calibração: utilize uma superfície plana e livre. ESC/Q interrompe o movimento no Windows.')
            while True:
                await robot.stop()
                print('\n1 Frente | 2 Trás | 3 Esquerda | 4 Direita | 5 Sensores | 6 QR | 7 Caixa | 8 Guardar | 0 Sair')
                choice = input('Opção: ').strip()
                if choice == '0': break
                if choice in ('1','2','3','4'):
                    mode = {'1':'front','2':'rear','3':'left','4':'right'}[choice]
                    target = 90 if choice in ('3','4') else number('Comprimento real de uma célula (cm): ', .1, 1000)
                    result = await measure(client, robot, mode, target)
                    if result is None: continue
                    if choice == '1': values['CELL_MOVE_TIME'] = result
                    elif choice == '2': print(f'Tempo de marcha atrás por célula: {result} s (apenas relatório).')
                    else:
                        turns[mode] = result
                        if len(turns) == 2:
                            if max(turns.values()) / min(turns.values()) <= 1.15:
                                values['TURN_90_TIME'] = round(median(turns.values()),4)
                            else:
                                values.pop('TURN_90_TIME', None)
                                print('Rotações assimétricas. Rever antes de guardar um tempo comum.')
                elif choice == '5':
                    for _ in range(20):
                        print(robot.get_proximity())
                        await client.sleep(.25)
                elif choice == '6':
                    camera = Camera(int(number('Índice da câmara [0]: ',0,20,0)))
                    try:
                        for _ in range(20):
                            detection = camera.detect_qr(camera.read())
                            if detection is not None:
                                print(detection['id'], 'erro:', detection['error_x'], 'área:', detection['area_ratio'])
                            await client.sleep(.25)
                    finally:
                        camera.close()
                elif choice == '7':
                    print('Coloque o robô alinhado com BOX_left e confirme espaço livre para a caixa.')
                    if not confirm('Contacto e espaço verificados?'): continue
                    duration = number('Duração do impulso (s) [0.3]: ', .1, 1, .3)
                    if await pulse(client, robot, PUSH_SPEED, PUSH_SPEED, duration, 'push'):
                        distance = number('Deslocação real da caixa (cm): ', 0, 1000)
                        target = number('Deslocação necessária (cm): ', .01, 1000)
                        if distance > 0 and .05 <= duration*target/distance <= 1:
                            values['PUSH_TIME'] = round(duration*target/distance,4)
                        else: print('Deslocação insuficiente ou tempo fora do limite.')
                elif choice == '8':
                    print(values)
                    if values and confirm('Guardar estimativas para validação?'):
                        save_values(values)
        finally:
            try:
                await robot.stop()
            finally:
                await node.unlock()


if __name__ == '__main__':
    ClientAsync().run_async_program(main)
