"""Fan heartbeat from the Pi to the Pico H (GPIO, independent of the UART).

Runs on the Pi.  While the driver is drowsy the output toggles every
HALF_PERIOD seconds.  The Pico switches the fan on only while it sees
this square wave, so a crashed, frozen or stuck-high Pi turns the fan off.

The toggling happens in a background thread so a slow camera or inference
frame does not distort the heartbeat.  The main loop must keep confirming
"drowsy" by calling update(True); if it stops doing so for HOLD seconds
(e.g. the loop is stuck), the heartbeat stops by itself.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Callable

HALF_PERIOD = 0.20   # seconds per level -> rising edge every 0.4 s
HOLD = 0.8           # heartbeat stops if update(True) is not repeated


def gpiozero_output(pin: int):
    try:
        from gpiozero import OutputDevice
    except ImportError as error:
        raise RuntimeError(
            "gpiozero is missing: sudo apt install python3-gpiozero python3-lgpio"
        ) from error

    return OutputDevice(pin, initial_value=False)


class PicoSignal:
    def __init__(self, pin: int, output_factory: Callable = gpiozero_output,
                 clock: Callable[[], float] = time.monotonic,
                 logger: logging.Logger | None = None, start_thread: bool = True):
        self.pin = pin
        self.output = output_factory(pin)
        self.clock = clock
        self.log = logger or logging.getLogger("h2wake.fan")
        self.lock = threading.Lock()
        self.active_until = 0.0
        self.next_toggle: float | None = None
        self.stopped = threading.Event()
        self.thread = None
        if start_thread:
            self.thread = threading.Thread(target=self._run, name="fan-heartbeat", daemon=True)
            self.thread.start()
        self.log.info("Fan heartbeat output on BCM GPIO%d", pin)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def update(self, active: bool) -> None:
        with self.lock:
            if active:
                self.active_until = self.clock() + HOLD
            else:
                self.active_until = 0.0
        if not active:
            self.step()

    def stop(self) -> None:
        self.update(False)

    def step(self) -> None:
        """Advance the heartbeat once (called by the thread every 10 ms)."""
        with self.lock:
            now = self.clock()
            if now < self.active_until:
                if self.next_toggle is None or now >= self.next_toggle:
                    self.output.toggle()
                    self.next_toggle = now + HALF_PERIOD
            elif self.next_toggle is not None or self.output.value:
                self.output.off()
                self.next_toggle = None

    @property
    def beating(self) -> bool:
        return self.next_toggle is not None

    def _run(self) -> None:
        while not self.stopped.wait(0.01):
            try:
                self.step()
            except Exception as error:  # keep the line low if GPIO misbehaves
                self.log.error("Fan heartbeat error: %s", error)
                try:
                    self.output.off()
                except Exception:
                    pass
                time.sleep(0.5)

    def close(self) -> None:
        self.stopped.set()
        if self.thread is not None:
            self.thread.join(timeout=1)
        try:
            with self.lock:
                self.active_until = 0.0
                self.next_toggle = None
                self.output.off()
        finally:
            self.output.close()
