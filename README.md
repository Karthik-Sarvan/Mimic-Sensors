# Mimic-Sensors

Sensor emulation modules and hardware drivers for the [Mimic](https://github.com/aegion-dynamic/mimic-docs) ecosystem.

## Included Modules

### Slave Sensor Emulators (inherit from `SensorBase`)

| Module | Class | Protocol | Firmware Pins (BlackPill) |
| :--- | :--- | :--- | :--- |
| `mpu6050.py` | `MPU6050Simulator` | I2C slave (default `0x68`) | `I2C1`: `PB6` (SCL), `PB7` (SDA) |
| `bmp280.py` | `BMP280Simulator` | SPI slave (SPI1) or I2C slave (default `0x76`) | `SPI1`: `PA4-PA7` / `I2C1`: `PB6-PB7` |
| `gps.py` | `GPSSimulator` | UART (`$GPRMC` NMEA, 9600 baud) | `UART1`: `PA9` (TX), `PA10` (RX) |

### Master Hardware Driver

| Module | Class | Purpose |
| :--- | :--- | :--- |
| `DAC8552IDGKR.py` | `DAC8552` (`DAC8552Interface`) | Drives a **physical** TI DAC8552 16-bit DAC as master (via GPIO bit-bang or SPI master) with diagnostic CLI. Does *not* emulate a DAC slave. Note: native firmware `DAC_*` commands are not implemented in `Mimic-Firmware`, so it automatically falls back to GPIO bit-bang or hardware SPI. |

## Installation

Requires Python 3.9+ and [`mimic-bridge`](https://github.com/aegion-dynamic/Mimic-Bridge).

```bash
pip install -e .
```

Installing `mimic-sensors` registers the `mpu6050`, `bmp280`, and `gps` entry points under `mimic.sensors`, so the CLI discovers them automatically:

```bash
mimic simulate mpu6050
mimic simulate bmp280 --protocol spi
mimic simulate bmp280 --protocol i2c
mimic simulate gps --instance 1
```

## Writing a Custom Sensor Emulator

Subclass `SensorBase` and implement `setup()` and `step(t)`:

```python
from mimic.bridge import I2CSlave, MimicBridge
from mimic_sensors import SensorBase

class MySensor(SensorBase):
    name = "my_sensor"

    def __init__(self, bridge: MimicBridge, address: int = 0x40, instance: int = 1):
        super().__init__(bridge, rate_hz=10.0)
        self.i2c = I2CSlave(bridge, instance=instance)
        self.address = address

    def setup(self) -> bool:
        if not self.i2c.init(self.address):
            return False
        return self.i2c.set_register(0x00, 0x42)

    def step(self, t: float) -> None:
        self.i2c.set_register(0x01, int(t) & 0xFF)
```

## Development

```bash
pip install -e ".[dev]"
pytest
```

## License

MIT License — see [LICENSE](LICENSE).
