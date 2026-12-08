"""Headless display-process smoke check; never connects to a robot."""
import os
os.environ['SDL_VIDEODRIVER'] = 'dummy'
os.environ['SDL_AUDIODRIVER'] = 'dummy'
import pickle
from time import monotonic, sleep
import numpy as np
from fog_map import FogMap
from exploration import Exploration
from puzzle import Puzzle
from ui_process import ProcessGameUI, HEARTBEAT_TIMEOUT
from types import SimpleNamespace
from unittest.mock import patch
from clues import get_clue, get_game_message


def check_clue_popup():
    from ui import GameUI
    # Exercise the actual same-frame QR/reward/state sync without a window.
    ui = GameUI.__new__(GameUI)
    ui.clear_popup()
    ui.last_qr = ui.last_reward = ui.last_state = None
    ui.last_box_moved = ui.last_key_status = False
    ui.last_exit_status = ui.last_finished = False
    fog = SimpleNamespace(last_qr='QR5', last_reward={'name': 'Corredor'})
    with patch('ui.monotonic', return_value=100):
        ui.show_clue('QR5')  # Explicit command received by the display process.
        ui.sync_game_events(fog, 'REPLANNING')
        assert ui.popup_message == get_clue('QR5')['message']
        assert ui.current_message == get_clue('QR5')['message']
        ui.show_event('ALIGNING_BOX')
        assert ui.popup_message == get_clue('QR5')['message']
        ui.show_clue('QR13')
        assert ui.popup_message == get_clue('QR13')['message']
        ui.show_event('BLOCKED')
        assert ui.popup_message == get_game_message('BLOCKED')['message']
        ui.clear_popup()
        ui.show_clue('QR5')
    with patch('ui.monotonic', return_value=ui.popup_until + 1):
        ui.show_event('REPLANNING')
        assert ui.popup_message == get_game_message('REPLANNING')['message']
    print('PASS: QR clue survives region/replanning notices; errors still interrupt', flush=True)


def main():
    check_clue_popup()
    ui = ProcessGameUI()
    try:
        fog = FogMap()
        snapshot = dict(frame=np.zeros((720, 1280, 3), dtype=np.uint8),
                        fog_map=fog, exploration=Exploration(fog), puzzle=Puzzle())
        begin = monotonic()
        for _ in range(20):
            pickle.loads(pickle.dumps(snapshot, protocol=pickle.HIGHEST_PROTOCOL))
        print(f'Snapshot roundtrip average: {(monotonic()-begin)*1000/20:.2f} ms', flush=True)
        ui.show_clue('QR5')
        ui.render(**snapshot)
        sleep(.8)
        assert ui.handle_events(), 'Display failed while rendering the real map snapshot'
        ui.paused.set()
        assert ui.is_paused()
        ui.paused.clear()
        # A dead display must cancel control instead of leaving motors running.
        ui.process.terminate()
        ui.process.join(timeout=2)
        assert not ui.handle_events()
        print('PASS: spawn, render, pause signal, and display failure detection', flush=True)
    finally:
        ui.close()
    assert not ui.process.is_alive()


if __name__ == '__main__':
    main()
