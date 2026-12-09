"""QR/state/trace regression checks. No camera, window or robot connection."""
import copy
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import robot as motion
from fog_map import FogMap
from maze import QR_STOP_POSITIONS, QR_HEADINGS, EAST, NORTH, SOUTH
from navigation import Navigation
from thymio_game import ThymioGame


def run(coro):
    try:
        coro.send(None)
    except StopIteration as result:
        return result.value
    raise AssertionError('Unexpected external I/O')


async def noop(*args, **kwargs):
    pass


class TurnRobot:
    def __init__(self, success=True, started=False, retreated=False):
        self.success = success
        self.rotation_started = started
        self.retreated = retreated
        self.options = None
    stop = staticmethod(noop)
    def sensors_available(self): return True
    def needs_turn_retreat(self): return False
    def did_retreat_during_rotation(self): return self.retreated
    def get_motion_result(self): return motion.COMPLETED if self.success else motion.BLOCKED
    async def rotate(self, *args, **kwargs):
        self.options = kwargs
        return self.success


class FlowTests(unittest.TestCase):
    def test_qr13_reveals_entrance_without_confirming_estimated_route(self):
        from fog_map import UNKNOWN, EXPLORED
        from regions import get_region_cells
        fog = FogMap()
        before = copy.deepcopy(fog.known_map)
        self.assertEqual(before[5][19], UNKNOWN)
        fog.process_qr('QR13')
        for (x, y), value in get_region_cells('R9').items():
            self.assertEqual(fog.known_map[y][x], value)
            self.assertNotEqual(fog.known_map[y][x], EXPLORED)
        self.assertNotIn((19, 5), fog.visited_path)
        self.assertEqual(fog.known_map[6][19], before[6][19])
        self.assertEqual(fog.known_map[2][28], before[2][28])

    def test_both_forward_paths_share_ramp_and_reject_speed_chatter(self):
        for segmented in (True, False):
            with self.subTest(segmented=segmented):
                clock, commands = [0.0], []
                node = SimpleNamespace(v=SimpleNamespace(prox=SimpleNamespace(horizontal=[0, 2000, 0, 0, 3499, 0, 0])))
                async def send(payload):
                    pair = (payload['motor.left.target'][0], payload['motor.right.target'][0])
                    commands.append((clock[0], pair))
                async def sleep(dt):
                    clock[0] += dt
                    if clock[0] >= .75:
                        node.v.prox.horizontal[2] = motion.OBSTACLE_THRESHOLD
                    else:
                        node.v.prox.horizontal[4] = (
                            3499 if int(round(clock[0] / .05)) % 2 == 0 else 3501
                        ) if clock[0] < .35 else 0
                node.set_variables = send
                robot = motion.Robot(node)
                client = SimpleNamespace(sleep=sleep)
                with patch.object(motion, 'monotonic', lambda: clock[0]):
                    if segmented:
                        self.assertFalse(run(robot.move_cells(client, 1)))
                    else:
                        self.assertEqual(run(robot.move_until_obstacle(client)), motion.OBSTACLE)
                self.assertEqual(robot.last_motion_result, motion.OBSTACLE)
                self.assertEqual(commands[0][1], (40, 40))
                self.assertTrue(all(left == right for _, (left, right) in commands))
                moving = [(t, pair[0]) for t, pair in commands if pair != (0, 0)]
                self.assertTrue(all(speed <= 50 for t, speed in moving if t < .45))
                self.assertTrue(any(speed > 50 for t, speed in moving if t >= .45))
                self.assertTrue(all(b[1] - a[1] <= motion.ACCELERATION_STEP
                                    for a, b in zip(moving, moving[1:])))
                self.assertLess(commands[-1][0], .81)
                self.assertEqual(robot.last_command, (0, 0))
                self.assertEqual(robot.current_speed, 0)

    def test_post_push_retreat_checks_clearance_with_bounded_pulses(self):
        for scenario, expected, count in (('clear', True, 1), ('improves', True, 3),
                                         ('stuck', False, 11), ('rear', False, 1),
                                         ('missing', False, 1), ('failed', False, 2)):
            with self.subTest(scenario=scenario):
                fog = FogMap()
                fog.has_key = fog.box_moved = True
                nav = Navigation(heading=EAST)
                calls = []
                def values():
                    if scenario == 'missing': return []
                    if scenario == 'rear': return [0, 5110, 4607, 4449, 0, 4500, 0]
                    if scenario == 'clear' or (scenario == 'improves' and len(calls) >= 3):
                        return [0, 4300, 4100, 3900, 0, 0, 0]
                    return [1324, 5110, 4607, 4449, 0, 0, 0]
                async def retreat(*args, **kwargs):
                    calls.append(kwargs['duration'])
                    return not (scenario == 'failed' and len(calls) == 2)
                nav.retreat_from_obstacle = retreat
                result = run(nav.retreat_after_push(None, SimpleNamespace(get_proximity=values),
                                                   fog, duration=.5))
                self.assertEqual(result, expected)
                self.assertEqual(calls, [.5] + [.1] * (count - 1))

    def test_post_push_turn_skips_duplicate_retreat_keeps_rotation_guard(self):
        fog = FogMap()
        fog.has_key = True
        nav = Navigation(heading=EAST)
        fake = TurnRobot()
        fake.needs_turn_retreat = lambda: True
        self.assertTrue(run(nav.execute_turn(None, fake, fog, 'RIGHT',
                                              after_push_retreat=True)))
        self.assertEqual(fake.options['retreat_attempts'], 0)
        self.assertFalse(fake.options['allow_box_contact'])
        for values, expected in (([3375, 3566, 3260, 0, 0, 0, 0], True),
                                 ([0, 0, 3566, 0, 0, 0, 0], True),
                                 ([0, 4500, 0, 0, 0, 0, 0], False)):
            node = SimpleNamespace(v=SimpleNamespace(prox=SimpleNamespace(horizontal=values)),
                                   set_variables=noop)
            robot = motion.Robot(node)
            modes = []
            async def move(*args, **kwargs):
                modes.append(kwargs['mode'])
                return True
            robot.timed_move = move
            self.assertEqual(run(robot.rotate(SimpleNamespace(sleep=noop), 'RIGHT',
                                              retreat_attempts=0)), expected)
            self.assertEqual(modes, ['ROTATE'] if expected else [])

    def test_shifted_mechanism_and_new_exit_marker(self):
        from maze import (BOX, BOX_right, BOX_left, BOX_FINAL, ROBOT_AFTER_PUSH,
                          QR_POSITIONS, SOUTH, validate_map, is_walkable)
        from clues import get_clue
        self.assertTrue(validate_map())
        self.assertEqual(BOX, (16, 2))
        self.assertEqual((BOX_left, BOX_right), ((15, 2), (17, 2)))
        self.assertEqual((BOX_FINAL, ROBOT_AFTER_PUSH), ((19, 2), (18, 2)))
        self.assertEqual(QR_POSITIONS['QR13'], (19, 1))
        self.assertEqual(QR_POSITIONS['QR14'], (14, 4))
        self.assertEqual(QR_POSITIONS['QR17'], (15, 1))
        self.assertEqual(QR_POSITIONS['QR16'], (17, 5))
        self.assertEqual(QR_POSITIONS['QR19'], (16, 5))
        self.assertEqual(QR_HEADINGS['QR19'], SOUTH)
        self.assertTrue(all(is_walkable(15, y) for y in (2, 3, 4)))
        self.assertEqual(get_clue('QR19')['next_qr'], 'QR15')
        fog = FogMap()
        fog.process_qr('QR19')
        self.assertFalse(fog.has_key)

    def test_after_push_requires_qr19_then_targets_qr15(self):
        for marker in ('QR19', 'QR16', None):
            game = self.game()
            game.fog_map.has_key = True
            game.motion_update = lambda: None
            events = []
            game.ui = SimpleNamespace(show_clue=lambda qr: events.append(qr),
                set_expected_qr=lambda _: None, show_event=lambda _: None)
            async def success(*args, **kwargs): return True
            async def advance(): return motion.OBSTACLE
            async def scan(**kwargs):
                self.assertEqual(kwargs['expected'], 'QR19')
                return {'id': marker} if marker else None
            async def localize(qr):
                self.assertEqual(qr, 'QR19')
                game.fog_map.robot_position = QR_STOP_POSITIONS[qr]
                return True
            async def block(message): events.append('blocked')
            game.client = SimpleNamespace(sleep=noop)
            game.navigation.retreat_after_push = success
            game.turn = success
            game.advance_to_obstacle = advance
            game.scan_near_qr = scan
            game.localize_from_qr = localize
            game.block = block
            game.plan_exit_path = lambda: [QR_STOP_POSITIONS['QR19'], (17, 4)]
            game.find_free_direction = success
            game.puzzle.confirm_relocalization = lambda _: True
            game.exploration.on_relocalized = lambda: None
            result = run(game.begin_exit_search())
            self.assertEqual(result, marker == 'QR19')
            if marker == 'QR19':
                self.assertIn('QR19', events)
                self.assertEqual(game.expected_qr, 'QR15')
                self.assertTrue(game.exit_search_started)
            else:
                self.assertEqual(events, ['blocked'])

    def test_near_center_box_does_not_get_extra_turns_in_either_phase(self):
        from puzzle import Puzzle, ALIGN, CHECK_PUSH
        for error in (-.14, .14):
            game = self.game()
            async def scan(**kwargs): return {'id': 'BOX_left', 'error_x': error}
            async def unwanted_turn(*args, **kwargs):
                self.fail('Near-centred box must not receive another turn')
            game.scan_near_qr = scan
            game.robot.rotate = unwanted_turn
            self.assertTrue(run(game.face_box_before_approach()))
            puzzle = Puzzle()
            puzzle.state = ALIGN
            frame_id = [0]
            def read():
                frame_id[0] += 1
                return object(), frame_id[0]
            camera = SimpleNamespace(get_frame_id=lambda: frame_id[0], read_with_id=read,
                detect_qr=lambda *a, **k: {'id': 'BOX_left', 'error_x': error})
            robot = SimpleNamespace(stop=noop, rotate=unwanted_turn,
                sensors_available=lambda: True, has_push_obstacle=lambda: False,
                has_box_contact=lambda: True)
            self.assertTrue(run(puzzle.align_box(SimpleNamespace(sleep=noop), robot, camera)))
            self.assertEqual(puzzle.state, CHECK_PUSH)

    def test_qr7_closer_stop_remains_slow_and_resets(self):
        node = SimpleNamespace(set_variables=noop,
            v=SimpleNamespace(prox=SimpleNamespace(horizontal=[0,3300,3200,0,0,0,0])))
        robot = motion.Robot(node)
        robot.configure_forward_stop(approaching_qr7=True)
        self.assertFalse(robot.has_obstacle())
        self.assertFalse(robot.is_close_to_wall())
        self.assertEqual(robot.calculate_forward_speed(), motion.SLOW_SPEED)
        node.v.prox.horizontal[1] = motion.QR7_STOP_THRESHOLD
        self.assertTrue(robot.is_close_to_wall())
        self.assertEqual(robot.calculate_forward_speed(), 0)
        node.v.prox.horizontal = [4500,3300,0,0,0,0,0]
        self.assertTrue(robot.has_obstacle())
        robot.configure_forward_stop(False)
        self.assertEqual(robot.forward_stop_threshold, motion.OBSTACLE_THRESHOLD)

    def test_qr5_rotation_filters_only_brief_frontal_excess(self):
        cases = [
            ('brief', True, lambda t: 4510 if .05 <= t < .10 else 3300, 2, True),
            ('sustained', True, lambda t: 4510, 2, False),
            ('hard', True, lambda t: 4700, 2, False),
            ('qr5_left_sweep', True, lambda t: 4786, 1, True),
            ('qr5_left_below_limit', True, lambda t: 4999, 1, True),
            ('qr5_left_limit', True, lambda t: 5000, 1, False),
            ('right_front', True, lambda t: 4786, 3, False),
            ('outer', True, lambda t: 4510, 0, False),
            ('rear', True, lambda t: 4510, 5, False),
            ('normal', False, lambda t: 4510, 1, False),
            ('reset', True, lambda t: 4510 if int(round(t / .05)) % 2 else 3300, 2, True),
        ]
        for name, enabled, reading, sensor, expected in cases:
            with self.subTest(name=name):
                clock, commands = [0.0], []
                values = [0] * 7
                values[sensor] = reading(0)
                node = SimpleNamespace(v=SimpleNamespace(prox=SimpleNamespace(horizontal=values)))
                async def send(payload):
                    commands.append((clock[0], payload['motor.left.target'][0]))
                async def sleep(dt):
                    clock[0] += max(dt, 1e-8)
                    node.v.prox.horizontal[sensor] = reading(clock[0])
                node.set_variables = send
                robot = motion.Robot(node)
                with patch.object(motion, 'monotonic', lambda: clock[0]):
                    ok = run(robot.timed_move(SimpleNamespace(sleep=sleep), 70, -70,
                        .3, mode='ROTATE', direction='RIGHT', qr5_rotation_filter=enabled))
                self.assertEqual(ok, expected)
                self.assertEqual(robot.last_command, (0, 0))
                if name == 'sustained':
                    self.assertAlmostEqual(commands[-1][0], .10)
                if name in ('hard', 'outer', 'rear', 'normal'):
                    self.assertFalse(any(speed != 0 for _, speed in commands))

    def test_qr7_turn_never_retreats_and_keeps_obstacle_protection(self):
        robot = TurnRobot()
        robot.needs_turn_retreat = lambda: True
        ok, nav, _ = self.turn('QR7', robot)
        self.assertTrue(ok)
        self.assertTrue(nav.position_valid)
        self.assertEqual(robot.options['retreat_attempts'], 0)
        self.assertEqual(robot.options['pre_turn_retreat'], 0)
        self.assertEqual(robot.options['short_pre_turn_retreat'], 0)
        self.assertFalse(robot.options['allow_box_contact'])

        # A new obstacle during the actual in-place turn still stops motors.
        clock, commands = [0.0], []
        node = SimpleNamespace(v=SimpleNamespace(prox=SimpleNamespace(horizontal=[0]*7)))
        async def send(values):
            commands.append((values['motor.left.target'][0], values['motor.right.target'][0]))
        async def sleep(dt):
            clock[0] += max(dt, 1e-8)
            if commands and commands[-1] != (0, 0):
                node.v.prox.horizontal[1] = motion.ROTATE_THRESHOLD
        node.set_variables = send
        real = motion.Robot(node)
        with patch.object(motion, 'monotonic', lambda: clock[0]):
            self.assertFalse(run(real.rotate(SimpleNamespace(sleep=sleep), 'LEFT',
                                             retreat_attempts=0)))
        self.assertEqual(real.last_motion_result, motion.BLOCKED)
        self.assertFalse(any(left < 0 and right < 0 for left, right in commands))
        self.assertEqual(commands[-1], (0, 0))

    def test_qr5_closer_stop_keeps_slow_speed_and_side_protection(self):
        node = SimpleNamespace(set_variables=noop,
            v=SimpleNamespace(prox=SimpleNamespace(horizontal=[0,3300,3200,0,0,0,0])))
        robot = motion.Robot(node)
        self.assertTrue(robot.is_close_to_wall())
        robot.configure_forward_stop(True)
        self.assertFalse(robot.is_close_to_wall())
        self.assertFalse(robot.has_obstacle())
        self.assertEqual(robot.calculate_forward_speed(), motion.SLOW_SPEED)
        node.v.prox.horizontal[1] = motion.QR5_STOP_THRESHOLD
        self.assertTrue(robot.is_close_to_wall())
        self.assertEqual(robot.calculate_forward_speed(), 0)
        node.v.prox.horizontal = [motion.SIDE_OBSTACLE_THRESHOLD,3300,0,0,0,0,0]
        self.assertTrue(robot.has_obstacle())
        self.assertEqual(robot.calculate_forward_speed(), 0)
        robot.configure_forward_stop(False)
        self.assertEqual(robot.forward_stop_threshold, motion.OBSTACLE_THRESHOLD)

    def test_box_right_left_turn_has_no_retreat(self):
        from maze import BOX_right, WEST
        fog = FogMap()
        fog.robot_position = BOX_right
        fog.last_qr = 'BOX_right'
        nav = Navigation(heading=WEST)
        robot = TurnRobot()
        robot.needs_turn_retreat = lambda: True
        self.assertTrue(run(nav.execute_turn(None, robot, fog, 'LEFT')))
        self.assertEqual(robot.options['retreat_attempts'], 0)
        self.assertEqual(robot.options['pre_turn_retreat'], 0)
        self.assertFalse(robot.options['allow_box_contact'])
        self.assertEqual(robot.options['turn_90_time'], motion.BOX_RIGHT_TURN_90_TIME)

    def test_box_right_calibration_is_scoped_to_confirmed_left_turn(self):
        from maze import BOX_right, WEST
        for heading, direction, last_qr, valid in (
                (WEST, 'RIGHT', 'BOX_right', True),
                (EAST, 'LEFT', 'BOX_right', True),
                (WEST, 'LEFT', 'QR16', True),
                (WEST, 'LEFT', 'BOX_right', False)):
            fog = FogMap()
            fog.robot_position = BOX_right
            fog.last_qr = last_qr
            nav = Navigation(heading=heading)
            nav.position_valid = valid
            robot = TurnRobot()
            run(nav.execute_turn(None, robot, fog, direction))
            self.assertIsNone(robot.options['turn_90_time'])

    def test_in_place_turn_retains_rotation_protection(self):
        for value, expected in ((3700, True), (4500, False)):
            node = SimpleNamespace(set_variables=noop,
                v=SimpleNamespace(prox=SimpleNamespace(horizontal=[0,0,value,0,0,0,0])))
            robot = motion.Robot(node)
            calls = []
            async def move(*args, **kwargs):
                calls.append(kwargs['mode'])
                return True
            robot.timed_move = move
            self.assertEqual(run(robot.rotate(SimpleNamespace(sleep=noop), 'LEFT',
                                              retreat_attempts=0)), expected)
            self.assertEqual(calls, ['ROTATE'] if expected else [])

    def turn(self, qr, robot):
        fog = FogMap()
        fog.robot_position = QR_STOP_POSITIONS[qr]
        nav = Navigation(heading=QR_HEADINGS[qr])
        result = run(nav.execute_turn(None, robot, fog, 'RIGHT' if qr == 'QR5' else 'LEFT'))
        return result, nav, fog

    def test_qr5_no_turn_preserves_heading(self):
        ok, nav, _ = self.turn('QR5', TurnRobot(False, False, True))
        self.assertFalse(ok)
        self.assertTrue(nav.heading_valid)
        self.assertEqual(nav.heading, EAST)

    def test_partial_turn_invalidates_heading(self):
        ok, nav, _ = self.turn('QR5', TurnRobot(False, True, True))
        self.assertFalse(ok)
        self.assertFalse(nav.heading_valid)

    def test_local_turn_settings(self):
        robot = TurnRobot()
        self.turn('QR5', robot)
        self.assertEqual(robot.options['pre_turn_retreat'], 0)
        self.assertEqual(robot.options['retreat_attempts'], 0)
        self.assertEqual(robot.options['short_pre_turn_retreat'], 0)
        self.assertFalse(robot.options['allow_box_contact'])
        self.assertEqual(robot.options['turn_90_time'], motion.QR5_TURN_90_TIME)
        self.assertTrue(robot.options['qr5_rotation_filter'])
        self.turn('QR4', robot)
        self.assertIsNone(robot.options['turn_90_time'])
        self.assertFalse(robot.options['qr5_rotation_filter'])
        self.turn('QR8', robot)
        self.assertEqual(robot.options['turn_90_time'], motion.QR8_TURN_90_TIME)
        self.turn('QR7', robot)
        self.assertEqual(robot.options['turn_90_time'], motion.QR7_TURN_90_TIME)
        self.turn('QR13', robot)
        self.assertEqual(robot.options['retreat_duration'], .1)
        self.assertEqual(robot.options['retreat_attempts'], 1)

    def test_qr4_correction_only_applies_to_north_right_turn(self):
        for heading, direction, expected in (
                (NORTH, 'RIGHT', motion.QR4_TURN_90_TIME),
                (NORTH, 'LEFT', None), (EAST, 'RIGHT', None)):
            fog = FogMap()
            fog.robot_position = QR_STOP_POSITIONS['QR4']
            nav = Navigation(heading=heading)
            robot = TurnRobot()
            run(nav.execute_turn(None, robot, fog, direction))
            self.assertEqual(robot.options['turn_90_time'], expected)

    def test_qr7_correction_only_applies_to_south_left_turn(self):
        for heading, direction in ((SOUTH, 'RIGHT'), (EAST, 'LEFT')):
            fog = FogMap()
            fog.robot_position = QR_STOP_POSITIONS['QR7']
            nav = Navigation(heading=heading)
            robot = TurnRobot()
            run(nav.execute_turn(None, robot, fog, direction))
            self.assertIsNone(robot.options['turn_90_time'])

    def test_qr5_correction_only_applies_to_right_turn(self):
        fog = FogMap()
        fog.robot_position = QR_STOP_POSITIONS['QR5']
        nav = Navigation(heading=EAST)
        robot = TurnRobot()
        run(nav.execute_turn(None, robot, fog, 'LEFT'))
        self.assertIsNone(robot.options['turn_90_time'])

    def test_qr17_right_turn_preserves_push_line(self):
        for direction in ('LEFT', 'RIGHT'):
            fog = FogMap()
            fog.robot_position = QR_STOP_POSITIONS['QR17']
            nav = Navigation(heading=NORTH)
            robot = TurnRobot()
            run(nav.execute_turn(None, robot, fog, direction))
            self.assertEqual(robot.options['short_pre_turn_retreat'], 0)
            self.assertEqual(robot.options['retreat_attempts'],
                             0 if direction == 'RIGHT' else motion.MAX_TURN_RETREATS)
            self.assertEqual(robot.options['pre_turn_retreat'], 0)

    def test_box_contact_requires_confirmed_qr17_right_turn(self):
        for qr, direction, expected in [('QR17', 'RIGHT', True),
                                        ('QR17', 'LEFT', False),
                                        ('QR5', 'RIGHT', False)]:
            fog = FogMap()
            fog.robot_position = QR_STOP_POSITIONS[qr]
            fog.last_qr = qr
            nav = Navigation(heading=QR_HEADINGS[qr])
            robot = TurnRobot()
            run(nav.execute_turn(None, robot, fog, direction))
            self.assertEqual(robot.options['allow_box_contact'], expected)

    def test_qr17_contact_is_bounded_and_passed_to_motion(self):
        readings = [1633, 4638, 4503, 4312, 0, 1253, 0]
        node = SimpleNamespace(set_variables=noop,
            v=SimpleNamespace(prox=SimpleNamespace(horizontal=readings)))
        robot = motion.Robot(node)
        self.assertTrue(robot.has_rotation_obstacle('RIGHT'))
        self.assertFalse(robot.has_rotation_obstacle('RIGHT', allow_box_contact=True))
        calls = []
        async def move(client, left, right, duration, **kwargs):
            calls.append(kwargs)
            return True
        robot.timed_move = move
        self.assertTrue(run(robot.rotate(SimpleNamespace(sleep=noop), 'RIGHT',
                                         allow_box_contact=True, retreat_attempts=0)))
        self.assertEqual(len(calls), 1)
        self.assertEqual(calls[0]['mode'], 'ROTATE')
        self.assertTrue(calls[0]['allow_box_contact'])
        self.assertTrue(calls[0]['qr17_turn_contact'])
        for sensor in (0, 4, 5, 6, 2):
            values = list(readings)
            values[sensor] = (motion.QR17_BOX_CONTACT_THRESHOLD if sensor == 2
                              else motion.ROTATE_THRESHOLD)
            node.v.prox.horizontal = values
            self.assertTrue(robot.has_rotation_obstacle('RIGHT', allow_box_contact=True))

    def test_qr17_turn_contact_tolerance_keeps_other_protection(self):
        for enabled, sensor, reading, expected in (
                (True, 1, 5029, True), (False, 1, 5029, False),
                (True, 1, 5200, False), (True, 2, 5500, False),
                (True, 0, 4500, False), (True, 4, 4500, False),
                (True, 5, 4500, False), (True, 6, 4500, False)):
            with self.subTest(enabled=enabled, sensor=sensor, reading=reading):
                clock = [0.0]
                node = SimpleNamespace(set_variables=noop,
                    v=SimpleNamespace(prox=SimpleNamespace(horizontal=[0]*7)))
                async def sleep(dt):
                    clock[0] += dt
                    node.v.prox.horizontal[sensor] = reading
                robot = motion.Robot(node)
                with patch.object(motion, 'monotonic', lambda: clock[0]):
                    result = run(robot.timed_move(SimpleNamespace(sleep=sleep), 70, -70,
                        .5, mode='ROTATE', direction='RIGHT', allow_box_contact=True,
                        qr17_turn_contact=enabled))
                self.assertEqual(result, expected)
                self.assertEqual(robot.last_command, (0, 0))

    def test_single_retreat_does_not_repeat_or_bypass_clearance(self):
        for blocked in (False, True):
            node = SimpleNamespace(set_variables=noop,
                v=SimpleNamespace(prox=SimpleNamespace(horizontal=[0]*7)))
            robot = motion.Robot(node)
            calls = []
            async def move(client, left, right, duration, **kwargs):
                calls.append((kwargs['mode'], duration))
                if blocked:
                    node.v.prox.horizontal = [0, 4628, 3164, 0, 0, 0, 0]
                return True
            robot.timed_move = move
            ok = run(robot.rotate(SimpleNamespace(sleep=noop), 'RIGHT', short_pre_turn_retreat=.1))
            self.assertEqual(ok, not blocked)
            self.assertEqual(calls, [('REAR', .1)] if blocked else
                             [('REAR', .1), ('ROTATE', motion.TURN_90_TIME)])

    def trace(self):
        fog = FogMap()
        fog.motion_anchor = QR_STOP_POSITIONS['QR14']
        fog.motion_legs = [(NORTH, 4.)]
        return fog

    def test_qr8_to_shifted_qr13_fills_estimated_cells_without_revealing_map(self):
        fog = FogMap()
        fog.motion_anchor = QR_STOP_POSITIONS['QR8']
        fog.motion_legs = [(NORTH, 6.)]
        before = copy.deepcopy(fog.known_map)
        older = [(10, 23), (10, 22)]
        fog.estimated_history = [older]
        fog.motion_history_start = 1
        self.assertIsNone(fog.infer_motion_path(QR_STOP_POSITIONS['QR13']))
        fog.reconcile_motion_trace(QR_STOP_POSITIONS['QR13'])
        self.assertEqual(fog.known_map, before)
        self.assertEqual(fog.estimated_history[0], older)
        path = fog.estimated_history[-1]
        self.assertEqual(path[0], QR_STOP_POSITIONS['QR8'])
        self.assertEqual(path[-1], QR_STOP_POSITIONS['QR13'])
        self.assertTrue(all((21, y) in path for y in range(2, 22)))
        self.assertTrue(all(abs(a[0]-b[0])+abs(a[1]-b[1]) == 1 for a,b in zip(path,path[1:])))

    def test_qr8_shifted_trace_rejects_wall_and_failed_turn(self):
        for reason in ('wall', 'failed_turn'):
            fog = FogMap()
            fog.motion_anchor = QR_STOP_POSITIONS['QR8']
            fog.motion_legs = [(NORTH, 6.)]
            if reason == 'wall':
                fog.known_map[2][20] = 0
            else:
                fog.invalidate_position('TURN_FAILED')
            self.assertIsNone(fog.infer_motion_path(QR_STOP_POSITIONS['QR13'], allow_uncertain=True))

    def test_short_retreat_only_allows_estimated_connection(self):
        fog = self.trace()
        before = copy.deepcopy(fog.known_map)
        fog.invalidate_position('TURN_RETREAT')
        fog.reconcile_motion_trace(QR_STOP_POSITIONS['QR17'])
        self.assertEqual(before, fog.known_map)
        path = fog.estimated_history[-1]
        self.assertEqual(path[0], QR_STOP_POSITIONS['QR14'])
        self.assertEqual(path[-1], QR_STOP_POSITIONS['QR17'])
        self.assertTrue(all(abs(a[0]-b[0])+abs(a[1]-b[1]) == 1 for a,b in zip(path,path[1:])))

    def test_failed_turn_cannot_invent_connection(self):
        fog = self.trace()
        fog.invalidate_position('TURN_RETREAT')
        fog.invalidate_position('TURN_FAILED')
        self.assertIsNone(fog.infer_motion_path(QR_STOP_POSITIONS['QR17'], allow_uncertain=True))

    def test_qr_correction_replaces_stale_estimates(self):
        fog = self.trace()
        older = [(10, 23), (10, 22)]
        fog.estimated_history = [older]
        fog.motion_history_start = 1
        fog.estimated_path = [QR_STOP_POSITIONS['QR14'], (15, 3)]
        fog.invalidate_position('TURN_RETREAT')
        fog.reconcile_motion_trace(QR_STOP_POSITIONS['QR17'])
        self.assertEqual(len(fog.estimated_history), 2)
        self.assertEqual(fog.estimated_history[0], older)

    def game(self):
        node = SimpleNamespace(v=SimpleNamespace(prox=SimpleNamespace(horizontal=[0]*7)))
        node.set_variables = noop
        game = ThymioGame(SimpleNamespace(), node)
        game.render = lambda: None
        game.ui = SimpleNamespace(show_clue=lambda _: None, set_expected_qr=lambda _: None)
        game.cancelled = lambda: False
        return game

    def test_qr4_wall_stop_requires_qr5_without_detour(self):
        for marker in (None, 'QR4', 'QR5'):
            game = self.game()
            game.fog_map.last_qr = 'QR4'
            game.navigation.heading = EAST
            game.navigation.heading_valid = True
            events = []
            async def scan(**kwargs):
                self.assertEqual(kwargs['expected'], 'QR5')
                events.append('scan')
                return {'id': marker} if marker else None
            async def process(detection):
                self.assertEqual(detection['id'], 'QR5')
                events.append('process')
                return True
            async def block(message):
                events.append('blocked')
            game.scan_near_qr = scan
            game.process_exploration_qr = process
            game.block = block
            game.handle_wall_without_qr = lambda: self.fail('Unexpected detour')
            result = run(game.scan_exploration_wall())
            self.assertEqual(result, marker == 'QR5')
            self.assertEqual(events, ['scan', 'process'] if marker == 'QR5'
                             else ['scan', 'scan', 'blocked'])

    def test_qr8_locks_target_without_astar(self):
        game = self.game()
        async def localize(qr):
            game.fog_map.robot_position = QR_STOP_POSITIONS[qr]
            return True
        async def face(direction):
            self.assertEqual(direction, 'NORTH')
            game.navigation.heading = EAST
            self.assertEqual(game.navigation.get_turn_commands(direction), ['LEFT'])
            return True
        game.localize_from_qr = localize
        game.face_direction = face
        game.update_path = lambda: self.fail('QR8 must not select an exploration target')
        self.assertTrue(run(game.process_normal_qr('QR8')))
        self.assertTrue(game.seeking_qr13)
        self.assertEqual(game.expected_qr, 'QR13')
        self.assertFalse(game.puzzle_active)

    def test_qr13_scan_gates_mechanism(self):
        for result in (None, {'id':'QR8'}, {'id':'QR13'}):
            game = self.game()
            game.navigation.heading = NORTH
            game.robot.can_scan_at_wall = lambda: True
            calls = []
            async def scan(**kwargs):
                self.assertEqual(kwargs['expected'], 'QR13')
                return result
            async def start(): calls.append('mechanism')
            async def block(message): calls.append('blocked')
            game.scan_near_qr = scan
            game.start_mechanism = start
            game.block = block
            run(game.seek_qr13_step())
            self.assertEqual(calls, ['mechanism'] if result == {'id':'QR13'} else ['blocked'])

    def test_box_approach_requires_visible_centered_marker(self):
        for detection in (None, {'id': 'QR17'}, {'id': 'BOX_left', 'error_x': float('nan')}):
            game = self.game()
            game.puzzle_active = True
            game.expected_qr = 'BOX_left'
            calls = []
            async def scan(**kwargs): return detection
            async def block(message): calls.append('blocked')
            async def advance(): self.fail('Must not advance without a centered box')
            game.scan_near_qr = scan
            game.block = block
            game.advance_to_obstacle = advance
            run(game.puzzle_step())
            self.assertEqual(calls, ['blocked'])

    def test_box_visual_correction_rechecks_before_approach(self):
        game = self.game()
        detections = iter([{'id': 'BOX_left', 'error_x': .3},
                           {'id': 'BOX_left', 'error_x': 0.0}])
        calls = []
        async def scan(**kwargs):
            calls.append('scan')
            return next(detections)
        async def rotate(client, direction, **kwargs):
            self.assertEqual(direction, 'RIGHT')
            self.assertEqual(kwargs['angle'], 5)
            self.assertEqual(kwargs['retreat_attempts'], 0)
            self.assertTrue(kwargs['allow_box_contact'])
            calls.append('turn')
            return True
        game.scan_near_qr = scan
        game.robot.rotate = rotate
        self.assertTrue(run(game.face_box_before_approach()))
        self.assertEqual(calls, ['scan', 'turn', 'scan'])

    def test_box_micro_turn_with_logged_contact_and_protection(self):
        for direction in ('LEFT', 'RIGHT'):
            for allowed, sensor, expected in ((False, None, False),
                    (True, None, True), (True, 5, False), (True, 2, False)):
                values = [3396, 5116, 4542, 4292, 0, 0, 0]
                if sensor is not None:
                    values[sensor] = (motion.BOX_ALIGN_CONTACT_THRESHOLD
                                      if sensor == 2 else motion.ROTATE_THRESHOLD)
                clock = [0.0]
                async def sleep(dt): clock[0] += max(dt, 1e-8)
                node = SimpleNamespace(set_variables=noop,
                    v=SimpleNamespace(prox=SimpleNamespace(horizontal=values)))
                robot = motion.Robot(node)
                with patch.object(motion, 'monotonic', lambda: clock[0]):
                    result = run(robot.rotate(SimpleNamespace(sleep=sleep), direction,
                        angle=5, retreat_attempts=0, allow_box_contact=allowed))
                self.assertEqual(result, expected)
                self.assertEqual(robot.last_command, (0, 0))

    def test_box_micro_turn_stops_on_new_contact_limit(self):
        for sensor, limit in ((1, 5200), (0, 4500), (6, 4500)):
            clock = [0.0]
            node = SimpleNamespace(set_variables=noop,
                v=SimpleNamespace(prox=SimpleNamespace(horizontal=[3396, 5116, 4542, 4292, 0, 0, 0])))
            async def sleep(dt):
                clock[0] += dt
                if robot.last_command not in (None, (0, 0)):
                    node.v.prox.horizontal[sensor] = limit
            robot = motion.Robot(node)
            with patch.object(motion, 'monotonic', lambda: clock[0]):
                self.assertFalse(run(robot.rotate(SimpleNamespace(sleep=sleep), 'LEFT',
                    angle=5, retreat_attempts=0, allow_box_contact=True)))
            self.assertTrue(robot.rotation_started)
            self.assertEqual(robot.last_command, (0, 0))

    def test_final_box_alignment_uses_limited_contact(self):
        from puzzle import Puzzle, ALIGN, CHECK_PUSH
        puzzle = Puzzle()
        puzzle.state = ALIGN
        detections = iter([{'id': 'BOX_left', 'error_x': -.3},
                           {'id': 'BOX_left', 'error_x': 0},
                           {'id': 'BOX_left', 'error_x': 0}])
        calls = []
        async def rotate(client, direction, **kwargs):
            calls.append(direction)
            self.assertTrue(kwargs['allow_box_contact'])
            self.assertEqual(kwargs['angle'], 5)
            self.assertEqual(kwargs['retreat_attempts'], 0)
            return True
        robot = SimpleNamespace(stop=noop, has_box_contact=lambda: True, rotate=rotate,
                                sensors_available=lambda: True, has_push_obstacle=lambda: False)
        frame_id = [0]
        def read():
            frame_id[0] += 1
            return object(), frame_id[0]
        camera = SimpleNamespace(read_with_id=read, get_frame_id=lambda: frame_id[0],
                                 detect_qr=lambda _, **kwargs: next(detections))
        self.assertTrue(run(puzzle.align_box(SimpleNamespace(sleep=noop), robot, camera)))
        self.assertEqual(calls, ['LEFT'])
        self.assertEqual(puzzle.state, CHECK_PUSH)

    def test_short_retreat_timer_excludes_send_latency(self):
        clock, commands = [0.0], []
        async def send(values):
            commands.append((clock[0], values['motor.left.target'][0]))
            clock[0] += .08
        async def sleep(dt): clock[0] += max(dt, 1e-8)
        node = SimpleNamespace(set_variables=send, v=SimpleNamespace(prox=SimpleNamespace(horizontal=[0]*7)))
        robot = motion.Robot(node)
        with patch.object(motion, 'monotonic', lambda: clock[0]):
            self.assertTrue(run(robot.timed_move(SimpleNamespace(sleep=sleep), -100, -100, .1, mode='REAR')))
        # Stop must be requested .1 s AFTER the .08 s command latency.
        self.assertGreaterEqual(commands[-1][0] - commands[0][0], .18 - 1e-8)

    def test_qr17_through_real_alignment_approach_and_push(self):
        import puzzle as puzzle_module
        game = self.game()
        clock, commands, milestones = [0.0], [], []
        node = game.robot.node
        node.v.prox.horizontal = [1633, 4638, 4503, 4312, 0, 1253, 0]
        async def send(values):
            pair = (values['motor.left.target'][0], values['motor.right.target'][0])
            commands.append(pair)
        async def sleep(dt):
            clock[0] += max(dt, 1e-8)
            if game.robot.last_command == (motion.SLOW_SPEED, motion.SLOW_SPEED):
                node.v.prox.horizontal = [0, 3700, 3600, 3400, 0, 0, 0]
        node.set_variables = send
        game.client = SimpleNamespace(sleep=sleep)
        game.motion_update = lambda: None
        game.ui = SimpleNamespace(show_clue=lambda _: None, set_expected_qr=lambda _: None,
            show_event=lambda _: None, start_push_timer=lambda _: milestones.append('push'),
            update_push_timer=lambda _: None, stop_push_timer=lambda _: None)
        game.puzzle_active = True
        for qr in ('QR13', 'BOX_right', 'QR16', 'QR14'):
            game.fog_map.process_qr(qr)
            game.puzzle.scan(qr)
            game.puzzle.pending_turn = None
        game.puzzle_index = 4
        game.expected_qr = 'QR17'
        scan_count = [0]
        async def scan(**kwargs):
            self.assertEqual(kwargs['expected'], 'BOX_left')
            scan_count[0] += 1
            # First sighting is off-centre; after correction the box is
            # between ordinary wall-stop and actual contact thresholds.
            if scan_count[0] == 2:
                node.v.prox.horizontal = [0, 3400, 3300, 3200, 0, 0, 0]
            return {'id': 'BOX_left', 'error_x': -.2 if scan_count[0] == 1 else 0}
        game.scan_near_qr = scan
        async def forbidden(): self.fail('BOX_left must not use normal advance')
        game.advance_to_obstacle = forbidden
        async def begin_exit():
            self.assertTrue(game.fog_map.has_key)
            self.assertTrue(game.puzzle.has_key)
            self.assertFalse(game.puzzle_active)
            milestones.append('exit_search')
            return True
        game.begin_exit_search = begin_exit
        frame_id = [0]
        def read():
            frame_id[0] += 1
            return object(), frame_id[0]
        game.camera = SimpleNamespace(get_frame_id=lambda: frame_id[0], read_with_id=read,
            detect_qr=lambda _, **kwargs: {'id': 'BOX_left', 'error_x': 0})
        with patch.object(motion, 'monotonic', lambda: clock[0]), \
             patch.object(puzzle_module, 'monotonic', lambda: clock[0]):
            self.assertTrue(run(game.process_puzzle_qr({'id': 'QR17'})))
            self.assertEqual(game.expected_qr, 'BOX_left')
            run(game.puzzle_step())
        self.assertEqual(milestones, ['push', 'exit_search'])
        self.assertIn((motion.SLOW_SPEED, motion.SLOW_SPEED), commands)
        self.assertIn((motion.PUSH_SPEED, motion.PUSH_SPEED), commands)
        self.assertFalse(any(left < 0 and right < 0 for left, right in commands))
        self.assertTrue(game.puzzle.push_completed)
        self.assertEqual(game.robot.last_command, (0, 0))

    def test_box_approach_is_bounded_without_contact(self):
        game = self.game()
        game.puzzle_active = True
        game.expected_qr = 'BOX_left'
        calls = []
        async def face(): return True
        async def approach(*args, **kwargs):
            calls.append(kwargs['duration'])
            return True
        async def block(message): calls.append('blocked')
        game.face_box_before_approach = face
        game.robot.approach_box = approach
        game.block = block
        run(game.puzzle_step())
        self.assertEqual(calls, [motion.BOX_APPROACH_STEP_TIME] * 10 + ['blocked'])

    def test_stale_camera_cannot_confirm_final_alignment(self):
        from puzzle import Puzzle, ALIGN, ERROR
        puzzle = Puzzle()
        puzzle.state = ALIGN
        robot = SimpleNamespace(stop=noop, has_box_contact=lambda: True,
            sensors_available=lambda: True, has_push_obstacle=lambda: False)
        camera = SimpleNamespace(get_frame_id=lambda: 1,
            read_with_id=lambda: (object(), 1),
            detect_qr=lambda *a, **k: self.fail('Stale frame must not count'))
        self.assertFalse(run(puzzle.align_box(SimpleNamespace(sleep=noop), robot, camera)))
        self.assertEqual(puzzle.state, ERROR)

    def test_box_motion_preserves_external_obstacle_and_contact_checks(self):
        for mode, readings, expected in (
            ('BOX_APPROACH', [0,3400,3300,3200,0,0,0], True),
            ('BOX_APPROACH', [4500,3400,3300,3200,0,0,0], False),
            ('PUSH', [0,4944,4114,2513,0,0,0], True),
            ('PUSH', [0,4944,4114,2513,0,4500,0], False),
            ('PUSH', [0,4944,4114,2513,4500,0,0], False),
            ('PUSH', [0,0,0,0,0,0,0], False)):
            node = SimpleNamespace(set_variables=noop,
                v=SimpleNamespace(prox=SimpleNamespace(horizontal=readings)))
            robot = motion.Robot(node)
            clock = [0.0]
            async def sleep(dt): clock[0] += max(dt, 1e-8)
            with patch.object(motion, 'monotonic', lambda: clock[0]):
                result = run(robot.timed_move(SimpleNamespace(sleep=sleep), 50, 50,
                                               .1, mode=mode))
            self.assertEqual(result, expected)
            self.assertEqual(robot.last_command, (0, 0))


if __name__ == '__main__':
    unittest.main()
