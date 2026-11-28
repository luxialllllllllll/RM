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
assert EXIT in f.explored, 'Saída não explorada'
p=Puzzle();p.scan('BOX_right');p.scan('BOX_left');p.aligned();p.verify(True);p.scan('QR13');assert p.has_key
assert Navigation().commands((10,27),(10,26))==['FORWARD']
print('Testes de núcleo concluídos.')
