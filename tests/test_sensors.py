import time

import pytest

from mimic_sensors import (
    BMP280Simulator,
    GPSSimulator,
    MPU6050Simulator,
    SensorBase,
)


class StubBridge:
    def __init__(self):
        self.commands = []

    def execute(self, cmd: str):
        self.commands.append(cmd)
        return ["OK: stub"]


def test_mpu6050_setup_and_step():
    bridge = StubBridge()
    sim = MPU6050Simulator(bridge, address=0x68, instance=1)
    assert isinstance(sim, SensorBase)
    assert sim.setup()
    assert bridge.commands[0] == "I2C_INIT 1 SLAVE 0x68"
    assert "REG_SET I2C 1 0x75 0x68" in bridge.commands
    assert "REG_SET I2C 1 0x6B 0x00" in bridge.commands
    assert len(sim.encode_measurement_block()) == 14
    sim.step(0.5)
    assert bridge.commands[-1].startswith("REG_DATA I2C 1 0x3B ")


def test_bmp280_spi_masks_register_addresses_to_7bit():
    bridge = StubBridge()
    sim = BMP280Simulator(bridge, protocol="spi", instance=1)
    assert sim.setup()
    assert bridge.commands[0] == "SPI_INIT 1 SLAVE 1000000 0 0"
    assert "REG_SET SPI 1 0x50 0x58" in bridge.commands  # 0xD0 & 0x7F == 0x50
    assert any(c.startswith("REG_DATA SPI 1 0x08 ") for c in bridge.commands)  # 0x88 & 0x7F
    assert any(c.startswith("REG_DATA SPI 1 0x77 ") for c in bridge.commands)  # 0xF7 & 0x7F


def test_bmp280_i2c_uses_full_8bit_addresses():
    bridge = StubBridge()
    sim = BMP280Simulator(bridge, protocol="i2c", address=0x76, instance=1)
    assert sim.setup()
    assert bridge.commands[0] == "I2C_INIT 1 SLAVE 0x76"
    assert "REG_SET I2C 1 0xD0 0x58" in bridge.commands
    assert any(c.startswith("REG_DATA I2C 1 0x88 ") for c in bridge.commands)
    assert any(c.startswith("REG_DATA I2C 1 0xF7 ") for c in bridge.commands)


def test_bmp280_rejects_spi2_slave():
    with pytest.raises(ValueError):
        BMP280Simulator(StubBridge(), protocol="spi", instance=2)


def test_gps_formats_valid_gprmc_with_checksum():
    ts = time.struct_time((2026, 5, 16, 12, 35, 19, 0, 0, 0))
    sentence = GPSSimulator.format_gprmc(12.9716, 77.5946, utc_time=ts)
    assert sentence.startswith("$GPRMC,123519,A,")
    body, checksum_hex = sentence[1:].split("*")
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    assert checksum_hex == f"{calc:02X}"


def test_gps_defaults_to_uart1_and_sends_sentence():
    bridge = StubBridge()
    sim = GPSSimulator(bridge)
    assert sim.instance == 1
    assert sim.setup()
    sim.step(0.0)
    assert bridge.commands[0] == "UART_INIT 1 9600"
    assert bridge.commands[1].startswith('UART_SEND 1 "$GPRMC,')
