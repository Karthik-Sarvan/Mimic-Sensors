import logging
import math
from typing import List

from mimic.bridge import I2CSlave, MimicBridge

from .base import SensorBase

logger = logging.getLogger("Mimic")


class MPU6050Simulator(SensorBase):
    """Emulates an MPU6050 6-axis accelerometer/gyroscope over I2C slave."""

    name = "mpu6050"

    WHO_AM_I_REG = 0x75
    PWR_MGMT_1_REG = 0x6B
    ACCEL_XOUT_H = 0x3B
    TEMP_OUT_H = 0x41
    GYRO_XOUT_H = 0x43

    def __init__(
        self,
        bridge: MimicBridge,
        address: int = 0x68,
        instance: int = 1,
        rate_hz: float = 10.0,
    ):
        super().__init__(bridge, rate_hz=rate_hz)
        self.i2c = I2CSlave(bridge, instance=instance)
        self.address = address
        self.accel_data: List[int] = [0, 0, 16384]  # ~1g on Z at ±2g default
        self.gyro_data: List[int] = [0, 0, 0]
        self.temp_raw: int = 3650

    @staticmethod
    def _to_16bit_be(values: List[int]) -> List[int]:
        out: List[int] = []
        for value in values:
            v = int(value) & 0xFFFF
            out.append((v >> 8) & 0xFF)
            out.append(v & 0xFF)
        return out

    def encode_measurement_block(self) -> List[int]:
        """Encode ACCEL (6B) + TEMP (2B) + GYRO (6B) = 14 contiguous big-endian bytes."""
        block: List[int] = []
        block.extend(self._to_16bit_be(self.accel_data))
        block.extend([(self.temp_raw >> 8) & 0xFF, self.temp_raw & 0xFF])
        block.extend(self._to_16bit_be(self.gyro_data))
        return block

    def setup(self) -> bool:
        logger.info("Starting MPU6050 emulator at I2C address 0x%02X...", self.address)
        if not self.i2c.init(self.address):
            logger.error("Failed to initialize I2C slave")
            return False

        self.i2c.set_register(self.WHO_AM_I_REG, 0x68)
        self.i2c.set_register(self.PWR_MGMT_1_REG, 0x00)  # Clear sleep bit
        self.i2c.set_registers(self.ACCEL_XOUT_H, self.encode_measurement_block())
        return True

    def step(self, t: float) -> None:
        self.accel_data[0] = int(math.sin(t) * 8192)
        self.accel_data[1] = int(math.cos(t) * 8192)
        self.accel_data[2] = 16384
        self.i2c.set_registers(self.ACCEL_XOUT_H, self.encode_measurement_block())
