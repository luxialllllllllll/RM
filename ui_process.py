"""Pygame owns a separate process; robot control never waits for a redraw."""
import multiprocessing as mp
import pickle
from queue import Empty, Full
from time import monotonic, sleep
import traceback

FRAME_INTERVAL = 0.1  # At most 10 snapshots/s; stale snapshots are dropped.
HEARTBEAT_TIMEOUT = 3.0
UI_COMMANDS = frozenset({
    'set_expected_qr', 'set_message', 'show_popup', 'show_clue', 'show_event',
    'update_push_timer', 'start_push_timer', 'stop_push_timer',
})


def _display_worker(frames, commands, ready, stopped, paused, heartbeat, steer):
    ui = None
    try:
        from ui import GameUI
        ui = GameUI()
        heartbeat.value = monotonic()
        ready.set()
        snapshot = None
        while not stopped.is_set():
            if not ui.handle_events():
                break
            if ui.is_paused():
                paused.set()
            else:
                paused.clear()
            # 键盘辅助转向：-1 左 / 0 / 1 右
            steer.value = ui.get_steer()
            # Bound command processing so input handling cannot be starved.
            for _ in range(32):
                try:
                    name, args, kwargs = commands.get_nowait()
                except Empty:
                    break
                if name in UI_COMMANDS:
                    getattr(ui, name)(*args, **kwargs)
            try:
                snapshot = pickle.loads(frames.get_nowait())
            except Empty:
                pass
            heartbeat.value = monotonic()
            if snapshot is not None:
                ui.render(**snapshot)
            else:
                sleep(.01)
            heartbeat.value = monotonic()
    except Exception:
        traceback.print_exc()
    finally:
        steer.value = 0
        stopped.set()
        if ui is not None:
            ui.close()


class ProcessGameUI:
    """Small nonblocking proxy for the UI methods used by ThymioGame."""
    def __init__(self):
        ctx = mp.get_context('spawn')
        self.frames = ctx.Queue(maxsize=1)
        self.commands = ctx.Queue(maxsize=64)
        self.ready = ctx.Event()
        self.stopped = ctx.Event()
        self.paused = ctx.Event()
        self.heartbeat = ctx.Value('d', monotonic(), lock=False)
        self.steer = ctx.Value('i', 0, lock=False)
        self.closed = False
        self.last_frame = float('-inf')
        self.process = ctx.Process(target=_display_worker, args=(
            self.frames, self.commands, self.ready, self.stopped,
            self.paused, self.heartbeat, self.steer), name='ThymioDisplay', daemon=True)
        self.process.start()
        # Startup only: motors are stopped while initialize() creates the UI.
        deadline = monotonic() + 15
        while not self.ready.wait(.05):
            if not self.process.is_alive() or monotonic() >= deadline:
                self.close()
                raise RuntimeError('Não foi possível iniciar a interface gráfica.')

    def wants_frame(self):
        return (not self.closed and not self.stopped.is_set()
                and monotonic() - self.last_frame >= FRAME_INTERVAL
                and not self.frames.full())

    def render(self, **snapshot):
        if not self.wants_frame():
            return
        # Freeze mutable map data now; the feeder must not serialize live state.
        payload = pickle.dumps(snapshot, protocol=pickle.HIGHEST_PROTOCOL)
        try:
            self.frames.put_nowait(payload)
            self.last_frame = monotonic()
        except Full:
            pass

    def handle_events(self):
        healthy = (not self.closed and not self.stopped.is_set()
                   and self.process.is_alive()
                   and monotonic() - self.heartbeat.value < HEARTBEAT_TIMEOUT)
        if not healthy:
            self.stopped.set()
        return healthy

    def is_paused(self):
        return self.paused.is_set()

    def get_steer(self):
        # 界面异常或心跳超时时不施加任何手动修正
        if self.closed or self.stopped.is_set() or not self.process.is_alive():
            return 0
        if monotonic() - self.heartbeat.value >= HEARTBEAT_TIMEOUT:
            return 0
        return max(-1, min(1, int(self.steer.value)))

    def __getattr__(self, name):
        if name not in UI_COMMANDS:
            raise AttributeError(name)
        def send(*args, **kwargs):
            if self.closed or self.stopped.is_set():
                return
            try:
                self.commands.put_nowait((name, args, kwargs))
            except Full:
                # Do not silently lose important state or block motor control.
                self.stopped.set()
        return send

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.stopped.set()
        self.process.join(timeout=2)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(timeout=2)
        for queue in (self.frames, self.commands):
            queue.cancel_join_thread()
            queue.close()
