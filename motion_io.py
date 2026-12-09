"""Bounded TDM awaits and non-blocking wheel telemetry (no motor control)."""
import csv
import types
from datetime import datetime
from pathlib import Path
from queue import Queue, Empty, Full
from threading import Thread, Event
from time import monotonic


@types.coroutine
def bounded(awaitable, timeout=1.0):
    # tdmclient uses generator-based coroutines, not an asyncio event loop.
    iterator = awaitable.__await__() if hasattr(awaitable, '__await__') else awaitable
    deadline = monotonic() + timeout
    try:
        while True:
            if monotonic() >= deadline:
                raise TimeoutError('Resposta TDM fora do prazo.')
            try:
                value = iterator.send(None)
            except StopIteration as result:
                return result.value
            yield value
    finally:
        iterator.close()


class WheelLog:
    columns = ('time_monotonic', 'event', 'target_left', 'target_right',
               'actual_left', 'actual_right', 'left_age_s', 'right_age_s',
               'prox_age_s', 'detail', 'stream_age_s')

    def __init__(self):
        folder = Path(__file__).resolve().parent / 'motion_diagnostics'
        folder.mkdir(exist_ok=True)
        self.path = folder / (datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.csv')
        self.queue = Queue(maxsize=4096)
        self.closed = Event()
        self.error = None
        self.dropped = 0
        self.thread = Thread(target=self._write, daemon=True)
        self.thread.start()

    def record(self, row):
        try:
            self.queue.put_nowait(row)
        except Full:
            self.dropped += 1

    def _write(self):
        try:
            with self.path.open('w', newline='', encoding='utf-8-sig') as file:
                writer = csv.writer(file)
                writer.writerow(self.columns)
                while not self.closed.is_set() or not self.queue.empty():
                    try:
                        writer.writerow(self.queue.get(timeout=.1))
                        file.flush()
                    except Empty:
                        pass
        except Exception as exc:
            self.error = str(exc)
            print('Falha no registo das rodas:', exc)

    def close(self):
        self.closed.set()
        self.thread.join(timeout=2)
        if self.dropped:
            print('Amostras de telemetria descartadas:', self.dropped)
