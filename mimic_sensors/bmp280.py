import logging
import math
from typing import List

from mimic.bridge import I2CSlave, MimicBridge, SPISlave

from .base import SensorBase

logger = logging.getLogger("Mimic")


class BMP280Simulator(SensorBase):
    """Emulates a BMP280 pressure and temperature sensor over SPI or I2C slave."""

    name = "bmp280"

    ID_REG = 0xD0
    CALIB_START_REG = 0x88
    PRESS_MSB_REG = 0xF7
    CHIP_ID = 0x58

    def __init__(
        self,
        bridge: MimicBridge,
        address: int = 0x76,
        protocol: str = "spi",
        instance: int = 1,
        rate_hz: float = 10.0,
    ):
        super().__init__(bridge, rate_hz=rate_hz)
        proto = protocol.lower()
        if proto not in ("spi", "i2c"):
            raise ValueError(f"Unsupported protocol '{protocol}' (use 'spi' or 'i2c')")
        if proto == "spi" and instance != 1:
            raise ValueError("SPI slave emulation is currently supported on SPI1 only")

        self.protocol = proto
        self.address = address
        self.bus = SPISlave(bridge, instance=instance) if proto == "spi" else I2CSlave(bridge, instance=instance)

    def _reg(self, addr: int) -> int:
        """Map register address: 7-bit masked in SPI mode, full 8-bit in I2C mode."""
        return (addr & 0x7F) if self.protocol == "spi" else (addr & 0xFF)

    @staticmethod
    def _to_u16_le(val: int) -> List[int]:
        v = int(val) & 0xFFFF
        return [v & 0xFF, (v >> 8) & 0xFF]

    @staticmethod
    def _to_s16_le(val: int) -> List[int]:
        v = int(val) & 0xFFFF
        return [v & 0xFF, (v >> 8) & 0xFF]

    @classmethod
    def default_calibration_bytes(cls) -> List[int]:
        """Return 24 bytes of typical dig_T1..T3 and dig_P1..P9 calibration coefficients."""
        calib: List[int] = []
        calib.extend(cls._to_u16_le(27500))   # T1
        calib.extend(cls._to_s16_le(26435))   # T2
        calib.extend(cls._to_s16_le(-1000))   # T3
        calib.extend(cls._to_u16_le(36477))   # P1
        calib.extend(cls._to_s16_le(-10685))  # P2
        calib.extend(cls._to_s16_le(3024))    # P3
        calib.extend(cls._to_s16_le(2855))    # P4
        calib.extend(cls._to_s16_le(140))     # P5
        calib.extend(cls._to_s16_le(-7))      # P6
        calib.extend(cls._to_s16_le(15500))   # P7
        calib.extend(cls._to_s16_le(-14600))  # P8
        calib.extend(cls._to_s16_le(6000))    # P9
        return calib

    @staticmethod
    def encode_raw_measurements(press_raw: int, temp_raw: int) -> List[int]:
        """Encode 20-bit raw pressure and temperature values into 6 burst bytes."""
        return [
            (press_raw >> 12) & 0xFF,
            (press_raw >> 4) & 0xFF,
            (press_raw << 4) & 0xFF,
            (temp_raw >> 12) & 0xFF,
            (temp_raw >> 4) & 0xFF,
            (temp_raw << 4) & 0xFF,
        ]

    def setup(self) -> bool:
        logger.info("Starting BMP280 emulator over %s...", self.protocol.upper())
        if self.protocol == "spi":
            if not self.bus.init(speed=1000000, cpol=0, cpha=0):
                logger.error("Failed to initialize SPI slave")
                return False
        else:
            if not self.bus.init(self.address):
                logger.error("Failed to initialize I2C slave")
                return False

        self.bus.set_register(self._reg(self.ID_REG), self.CHIP_ID)
        self.bus.set_registers(self._reg(self.CALIB_START_REG), self.default_calibration_bytes())
        self.bus.set_registers(self._reg(self.PRESS_MSB_REG), self.encode_raw_measurements(415000, 512000))
        return True

    def step(self, t: float) -> None:
        temp_raw = 512000 + int(math.sin(t * 0.5) * 10000)
        press_raw = 415000 + int(math.cos(t * 0.5) * 5000)
        self.bus.set_registers(self._reg(self.PRESS_MSB_REG), self.encode_raw_measurements(press_raw, temp_raw))
