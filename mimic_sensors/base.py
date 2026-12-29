from abc import ABC, abstractmethod
import time

from mimic.bridge import MimicBridge


class SensorBase(ABC):
    """Minimal base class for Mimic sensor emulators."""

    name: str = ""

    def __init__(self, bridge: MimicBridge, rate_hz: float = 10.0):
        if rate_hz <= 0:
            raise ValueError("rate_hz must be positive")
        self.bridge = bridge
        self.rate_hz = float(rate_hz)
        self._running = False

    @abstractmethod
    def setup(self) -> bool:
        """Initialize the hardware bus and seed static registers."""

    @abstractmethod
    def step(self, t: float) -> None:
        """Update simulated sensor output at elapsed time t (seconds)."""

    def stop(self) -> None:
        self._running = False

    def start(self) -> None:
        """Initialize and run the simulation loop until stopped or interrupted."""
        if not self.setup():
            return

        self._running = True
        period = 1.0 / self.rate_hz
        start_time = time.monotonic()
        try:
            while self._running:
                self.step(time.monotonic() - start_time)
                time.sleep(period)
        except KeyboardInterrupt:
            pass
        finally:
            self._running = False
