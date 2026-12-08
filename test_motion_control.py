"""Deterministic motion checks; no robot connection or motor commands."""
import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import robot as m


async def scenario(proximity, cells=1, cancel_at=None, timeout=None):
    clock = [0.0]
    commands, progress = [], []
    node = SimpleNamespace(v=SimpleNamespace(prox=SimpleNamespace(horizontal=proximity(0))))

    async def send(values):
        commands.append((clock[0], values['motor.left.target'][0]))

    async def sleep(dt):
        assert dt > 0
        clock[0] += dt
        node.v.prox.horizontal = proximity(clock[0])

    node.set_variables = send
    robot = m.Robot(node)
    client = SimpleNamespace(sleep=sleep)
    with patch.object(m, 'monotonic', lambda: clock[0]), patch.object(
        m, 'MAX_FORWARD_TIME', timeout or m.MAX_FORWARD_TIME
    ):
        ok = await robot.move_cells(client, cells, on_progress=progress.append,
                                    cancelled=lambda: cancel_at is not None and clock[0] >= cancel_at)
    assert robot.last_command == (0, 0)
    return ok, robot, clock[0], commands, progress


async def main():
    def approaching(t):
        value = 0 if t < .15 else 2400 if t < .35 else m.OBSTACLE_THRESHOLD + 100
        return [0, value, 0, 0, 0, 0, 0]

    ok, r, _, commands, progress = await scenario(approaching)
    assert not ok and r.last_motion_result == m.OBSTACLE and r.wall_stop_latched
    assert any(0 < speed < m.SPEED for _, speed in commands) and progress[-1] < 1
    print('PASS: approach slows and stops before completing the segment', flush=True)

    ok, _, elapsed, _, progress = await scenario(lambda _: [0, 2400, 0, 0, 0, 0, 0])
    assert ok and abs(progress[-1] - 1) < 1e-7 and elapsed > m.CELL_MOVE_TIME + m.STOP_TIME
    print('PASS: slower motion needs more time; distance is not overstated', flush=True)

    ok, r, _, _, progress = await scenario(lambda _: [0, 2400, 0, 0, 0, 0, 0], timeout=.4)
    assert not ok and r.last_motion_result == m.TIMEOUT and progress[-1] < 1
    ok, r, _, _, _ = await scenario(lambda _: [0]*7, cancel_at=.1)
    assert not ok and r.last_motion_result == m.CANCELLED
    print('PASS: timeout and cancellation stop motors', flush=True)

    tree = ast.parse(Path('thymio_game.py').read_text(encoding='utf-8-sig'))
    fn = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'motion_update')
    scope = {}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), 'motion_update', 'exec'), scope)
    calls = []
    ready = [False]
    fake = SimpleNamespace(robot=r, ui=SimpleNamespace(wants_frame=lambda: ready[0]),
                           update_camera=lambda: calls.append('camera'), render=lambda: calls.append('render'))
    r.last_command = (100, 100)
    scope['motion_update'](fake)
    assert calls == []
    ready[0] = True
    scope['motion_update'](fake)
    assert calls == ['camera', 'render']
    print('PASS: live snapshots are sent only when the display queue is ready', flush=True)

    clock = [0.0]
    commands = []
    node = SimpleNamespace(v=SimpleNamespace(prox=SimpleNamespace(horizontal=[0]*7)))
    async def send(values):
        commands.append((clock[0], values['motor.left.target'][0], values['motor.right.target'][0]))
    async def sleep(dt):
        clock[0] += dt
    node.set_variables = send
    r = m.Robot(node)
    client = SimpleNamespace(sleep=sleep)
    with patch.object(m, 'monotonic', lambda: clock[0]):
        assert await r.timed_move(client, 70, -70, .2, mode='ROTATE')
        assert abs(commands[-1][0] - .2) < 1e-8
        node.v.prox.horizontal = [0, m.ROTATE_THRESHOLD+1, 0, 0, 0, 0, 0]
        assert not await r.timed_move(client, 70, -70, .2, mode='ROTATE')
        assert r.last_motion_result == m.BLOCKED
        node.v.prox.horizontal = [0, 0, 0, 0, 0, m.REAR_THRESHOLD+1, 0]
        assert not await r.retreat(client, duration=.1)
        assert r.last_motion_result == m.OBSTACLE and r.last_command == (0, 0)
        node.v.prox.horizontal = [0]*7
        r.current_speed = m.SPEED
        await r.smooth_forward(60)
        assert r.last_command == (60, 60)
    print('PASS: turn timing, turn/rear protection, and immediate deceleration', flush=True)
    turn_durations = []
    async def record_turn(client, left, right, duration, **kwargs):
        turn_durations.append(duration)
        return True
    with patch.object(r, 'timed_move', record_turn):
        r.last_command = (0, 0)
        assert await r.rotate(client, 'LEFT', turn_90_time=m.QR8_TURN_90_TIME)
        assert await r.rotate(client, 'LEFT')
    assert turn_durations == [m.QR8_TURN_90_TIME, m.TURN_90_TIME]
    print('PASS: QR8 calibration does not change the default turn duration', flush=True)


if __name__ == '__main__':
    # Fake I/O completes synchronously; avoid creating a Windows event-loop socket.
    run = main()
    try:
        run.send(None)
    except StopIteration:
        pass
    else:
        raise AssertionError('Unexpected real asynchronous I/O in hardware-free test')
