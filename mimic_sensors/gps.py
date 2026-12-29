import logging
import time
from typing import Optional

from mimic.bridge import MimicBridge, is_ok

from .base import SensorBase

logger = logging.getLogger("Mimic")


class GPSSimulator(SensorBase):
    """Emulates a UART GPS receiver streaming NMEA 0183 $GPRMC sentences."""

    name = "gps"

    def __init__(
        self,
        bridge: MimicBridge,
        instance: int = 1,
        baud: int = 9600,
        lat: float = 12.9716,
        lon: float = 77.5946,
        rate_hz: float = 1.0,
    ):
        super().__init__(bridge, rate_hz=rate_hz)
        if instance not in (1, 6):
            raise ValueError("GPS UART instance must be 1 (PA9/PA10) or 6 (PA11/PA12)")
        self.instance = instance
        self.baud = baud
        self.lat = lat
        self.lon = lon

    @staticmethod
    def format_gprmc(
        lat: float,
        lon: float,
        utc_time: Optional[time.struct_time] = None,
    ) -> str:
        """Build a checksummed NMEA 0183 $GPRMC sentence."""
        ts = utc_time if utc_time is not None else time.gmtime()
        nmea_time = time.strftime("%H%M%S", ts)
        nmea_date = time.strftime("%d%m%y", ts)

        lat_hemi = "N" if lat >= 0 else "S"
        lon_hemi = "E" if lon >= 0 else "W"
        abs_lat = abs(lat)
        abs_lon = abs(lon)

        lat_deg = int(abs_lat)
        lat_min = (abs_lat - lat_deg) * 60.0
        lon_deg = int(abs_lon)
        lon_min = (abs_lon - lon_deg) * 60.0

        body = (
            f"GPRMC,{nmea_time},A,"
            f"{lat_deg:02d}{lat_min:07.4f},{lat_hemi},"
            f"{lon_deg:03d}{lon_min:07.4f},{lon_hemi},"
            f"0.0,0.0,{nmea_date},,,A"
        )
        checksum = 0
        for ch in body:
            checksum ^= ord(ch)
        return f"${body}*{checksum:02X}"

    def setup(self) -> bool:
        logger.info("Starting GPS NMEA stream on UART%d at %d baud...", self.instance, self.baud)
        resp = self.bridge.execute(f"UART_INIT {self.instance} {self.baud}")
        if not is_ok(resp):
            logger.error("Failed to initialize UART%d: %s", self.instance, resp)
            return False
        return True

    def step(self, t: float) -> None:
        self.lat += 0.0001
        self.lon += 0.0001
        sentence = self.format_gprmc(self.lat, self.lon)
        self.bridge.execute(f'UART_SEND {self.instance} "{sentence}\\r\\n"')
        logger.info("GPS sent: %s", sentence)
