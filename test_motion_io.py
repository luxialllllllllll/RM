"""Fault injection only: never opens a TDM connection or commands hardware."""
import types
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import motion_io
import robot as motion
from thymio_game import ThymioGame


def run(coro, clock=None):
    try:
        for _ in range(500):
            coro.send(None)
            if clock is not None:
                clock[0] += .1
    except StopIteration as result:
        return result.value
    finally:
        coro.close()
    raise AssertionError('Coroutine did not finish within bounded test time')


class Node:
    def __init__(self, replies=()):
        self.calls = []
        self.replies = iter(replies)
        self.listeners = set()
        self.v = SimpleNamespace(prox=SimpleNamespace(horizontal=[0] * 7))

    async def set_variables(self, values):
        self.calls.append(tuple(values[name][0] for name in ('motor.left.target', 'motor.right.target')))
        reply = next(self.replies, None)
        if isinstance(reply, Exception):
            raise reply
        return reply

    def remove_variables_changed_listener(self, listener):
        self.listeners.discard(listener)


class CommunicationTests(unittest.TestCase):
    def test_simulator_supports_sensor_initialization_and_shutdown(self):
        from test_simulation import VirtualWorld, VirtualNode, VirtualClient
        world = VirtualWorld()
        node = VirtualNode(world)
        client = VirtualClient(world)
        node.thymio = client
        robot = motion.Robot(node)
        rows = []
        log = SimpleNamespace(path='fake.csv', record=rows.append, close=lambda: None)
        async def no_wait(duration):
            pass
        with patch.object(motion, 'WheelLog', lambda: log), \
             patch('test_simulation.asyncio.sleep', no_wait):
            run(robot.init_sensors())
            self.assertTrue(robot.sensors_available())
            self.assertTrue(run(robot.forward(100)))
            run(client.sleep(.05))
            run(robot.shutdown())
        self.assertEqual(robot.last_command, (0, 0))
        self.assertFalse(node.listeners)
        self.assertTrue(any(row[1] == 'shutdown_stationary' for row in rows))

    def test_rejected_drive_is_not_cached_or_reissued(self):
        node = Node([{'error_code': 1}, None])
        robot = motion.Robot(node)
        self.assertFalse(run(robot.forward(100)))
        self.assertEqual(node.calls, [(100, 100), (0, 0)])
        self.assertEqual(robot.last_command, (0, 0))
        self.assertIsNotNone(robot.io_fault)
        self.assertFalse(run(robot.forward(100)))
        self.assertEqual(node.calls[-1], (0, 0))

    def test_stop_retries_errors_and_does_not_claim_failed_stop(self):
        node = Node([{'error_code': 1}, OSError('lost'), None])
        robot = motion.Robot(node)
        run(robot.stop())
        self.assertEqual(node.calls, [(0, 0)] * 3)
        self.assertEqual(robot.last_command, (0, 0))
        node = Node([{'error_code': 1}] * 3)
        robot = motion.Robot(node)
        with self.assertRaisesRegex(RuntimeError, 'PARAGEM NÃO CONFIRMADA'):
            run(robot.stop())
        self.assertIsNone(robot.last_command)
        self.assertTrue(robot.emergency_stopped)

    def test_missing_ack_has_deadline_and_attempts_stop(self):
        clock = [0.0]
        node = Node()
        @types.coroutine
        def no_reply(values):
            node.calls.append(values)
            while True:
                yield
        node.set_variables = no_reply
        robot = motion.Robot(node)
        with patch.object(motion_io, 'monotonic', lambda: clock[0]):
            with self.assertRaisesRegex(RuntimeError, 'PARAGEM NÃO CONFIRMADA'):
                run(robot.forward(100), clock)
        self.assertEqual(len(node.calls), 4)
        self.assertLess(clock[0], 4.5)
        self.assertIsNone(robot.last_command)

    def test_delta_stream_keeps_unchanged_prox_valid_and_stops_on_stream_loss(self):
        clock = [10.0]
        node = Node()
        robot = motion.Robot(node)
        robot.monitoring = robot.sensors_ready = True
        with patch.object(motion, 'monotonic', lambda: clock[0]):
            for _ in range(5):
                robot._variables_received(node, {'prox.horizontal': [0] * 7})
                self.assertTrue(robot.sensors_available())
                clock[0] += 1
            clock[0] += 1.1
            robot._variables_received(node, {'motor.left.speed': [100]})
            self.assertTrue(robot.sensors_available())
            # A wheel delta proves stream activity, not a new proximity sample.
            self.assertEqual(robot.prox_received_at, 14.0)
            for _ in range(10):
                clock[0] += .3
                robot._variables_received(node, {'motor.right.speed': [101]})
                self.assertTrue(robot.sensors_available())
            clock[0] += 2.01
            self.assertFalse(robot.sensors_available())
            self.assertFalse(run(robot.forward(100)))
            self.assertEqual(node.calls, [(0, 0)])
            robot._variables_received(node, {'prox.horizontal': [0] * 7})
            self.assertFalse(run(robot.forward(100)))  # reconnect/restart required

    def test_invalid_proximity_is_not_masked_by_other_variable_messages(self):
        node = Node()
        robot = motion.Robot(node)
        robot.monitoring = robot.sensors_ready = True
        robot._variables_received(node, {'prox.horizontal': [0] * 6})
        robot._variables_received(node, {'motor.left.speed': [100]})
        self.assertFalse(robot.sensors_available())
        self.assertFalse(run(robot.forward(100)))
        self.assertEqual(node.calls, [(0, 0)])

    def test_telemetry_records_measured_values_separately_from_targets(self):
        node = Node()
        robot = motion.Robot(node)
        rows = []
        robot.telemetry = SimpleNamespace(record=rows.append)
        robot.last_command = (100, 100)
        robot._variables_received(node, {'motor.left.speed': [88], 'motor.right.speed': [103]})
        self.assertEqual(rows[-1][2:6], (100, 100, 88, 103))

    def test_shutdown_checks_new_wheel_feedback_and_removes_listener(self):
        for stationary in (True, False):
            with self.subTest(stationary=stationary):
                node = Node()
                robot = motion.Robot(node)
                robot.monitoring = True
                node.listeners.add(robot._variables_received)
                async def sleep(duration, wake):
                    if stationary:
                        robot._variables_received(node, {'motor.left.speed': [0], 'motor.right.speed': [0]})
                node.thymio = SimpleNamespace(sleep=sleep)
                if stationary:
                    run(robot.shutdown())
                else:
                    with self.assertRaisesRegex(RuntimeError, 'rodas paradas não confirmadas'):
                        run(robot.shutdown())
                self.assertFalse(node.listeners)
                self.assertTrue(robot.emergency_stopped)
                self.assertEqual(node.calls[-1], (0, 0))

    def test_game_closes_camera_and_ui_even_if_stop_fails(self):
        closed = []
        async def shutdown():
            raise RuntimeError('stop failed')
        game = SimpleNamespace(robot=SimpleNamespace(shutdown=shutdown),
            camera=SimpleNamespace(close=lambda: closed.append('camera')),
            ui=SimpleNamespace(close=lambda: closed.append('ui')))
        with self.assertRaisesRegex(RuntimeError, 'stop failed'):
            run(ThymioGame.close(game))
        self.assertEqual(closed, ['camera', 'ui'])


if __name__ == '__main__':
    unittest.main()
