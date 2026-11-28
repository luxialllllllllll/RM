from maze import *
from fog_map import FogMap, QR_STOP_POSITIONS
from exploration import Exploration
from navigation import Navigation
from puzzle import Puzzle
from clues import encode,decode
assert (ROWS,COLS)==(28,31)
assert all(is_walkable(*p) for p in [START,EXIT,*QR_STOP_POSITIONS.values()])
for qr in [*QR_POSITIONS,'BOX_left','BOX_right']: assert decode(encode(qr))==qr
f=FogMap(seed=42); e=Exploration(f)
for i in range(3000):
    f.observe_surroundings(1)
    e.check_frontier_reached()
    path=e.plan_next_action()
    if not path: break
    step=e.get_next_step()
    if step is None: break
    assert is_walkable(*step)
    f.update_position(*step)
    for qr,p in QR_STOP_POSITIONS.items():
        if p==step and qr not in f.scanned_qrs: f.process_qr(qr,robot_position=step)
assert EXIT not in f.explored, 'Saída bloqueada foi atravessada'
assert not f.update_position(*EXIT)
assert not f.is_known_walkable(*EXIT)
assert not f.obtain_key()
assert not f.process_qr('QR13',robot_position=QR_STOP_POSITIONS['QR13'])
assert not f.reach_exit()
assert e.planner.find_path(f.robot_position, EXIT) is None
p=Puzzle();p.scan('BOX_right');p.scan('QR17');p.scan('BOX_left');p.state='CHECK_PUSH';assert p.aligned(True);p.state='VERIFY';assert p.verify(True);p.scan('QR13');assert p.has_key
assert Navigation().commands((10,26),(10,27))==['BACKWARD']
f=FogMap();f.enable_physical_mode();f.register_navigation_position((10,26));f.register_navigation_position((11,27));e=Exploration(f);assert e.planner.find_path(START,(11,27)) is None;f.register_safe_turn(START);assert e.planner.find_path(START,(11,27))==[START,(11,27)]
assert Navigation().commands((10,27),(10,26))==['FORWARD']
print('Testes de núcleo concluídos.')

# 验证整个出口宽度、钥匙及 QR15 的顺序
from fog_map import EXIT_GATE
f = FogMap(seed=42)
f.reveal_area(0,0,COLS-1,ROWS-1)
for pos in EXIT_GATE:
    assert not f.is_known_walkable(*pos)
    assert not f.update_position(*pos)
assert f.process_qr('QR15', robot_position=QR_STOP_POSITIONS['QR15'])
assert not f.is_qr_scanned('QR15')
assert f.register_box(BOX)
assert f.update_box_position((19,2))
assert not f.obtain_key()
assert f.process_qr('QR13', robot_position=QR_STOP_POSITIONS['QR13'])
assert f.obtain_key()
assert all(f.is_known_walkable(*pos) for pos in EXIT_GATE)
assert f.update_position(*EXIT)
assert not f.reach_exit()
assert f.process_qr('QR15', robot_position=QR_STOP_POSITIONS['QR15'])
assert not f.reach_exit()
assert f.update_position(*EXIT)
assert f.reach_exit()
from test_simulation import Simulation, SIMULATED_BOX_FINAL
from contextlib import redirect_stdout
from io import StringIO
with redirect_stdout(StringIO()):
    sim = Simulation(headless=True)
    pushes = 0
    for _ in range(3100):
        old_box = sim.fog_map.get_box_position()
        old_robot = sim.fog_map.robot_position
        sim.step()
        f = sim.fog_map
        assert not f.is_exit_locked(*f.robot_position)
        assert f.robot_position != f.get_box_position()
        if old_box != f.get_box_position():
            pushes += 1
            assert old_robot == (old_box[0]-1,old_box[1])
            assert f.robot_position == old_box
            assert f.get_box_position() == (old_box[0]+1,old_box[1])
        if sim.finished: break
    assert pushes == 1
    assert sim.state == 'FINISHED' and f.reach_exit()
    assert f.get_box_position() == SIMULATED_BOX_FINAL
print('Testes de bloqueio da saída e empurrão concluídos.')
