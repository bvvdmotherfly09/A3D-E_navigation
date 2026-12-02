"""Direct serial link to the STM32 lower controller (bench tools only).

``lower_bridge`` owns the UART while the robot is running.  The preflight and
the bench calibration run *instead of* the bridge, so they open the port
themselves; publishing ``/lower/cmd`` would only work in simulation (that topic
is the simulator's transport, not the real one).
"""
from __future__ import annotations

import queue
import threading


class LowerLink:
    def __init__(self, port: str, baud: int = 115200) -> None:
        import serial  # lazy: the sim path does not need pyserial

        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.ser.reset_input_buffer()
        self._q: queue.Queue[str] = queue.Queue()
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._reader, daemon=True)
        self._t.start()

    def _reader(self) -> None:
        while not self._stop.is_set():
            try:
                line = self.ser.readline()
            except Exception:  # noqa: BLE001 - unplugged / driver error
                break
            if line:
                self._q.put(line.decode(errors='ignore').strip())

    def send(self, line: str) -> None:
        self.ser.write((line + '\n').encode('ascii'))
        self.ser.flush()

    def poll(self) -> list[str]:
        out = []
        while True:
            try:
                out.append(self._q.get_nowait())
            except queue.Empty:
                return out

    def close(self) -> None:
        self._stop.set()
        try:
            self.ser.close()
        except Exception:  # noqa: BLE001
            pass
