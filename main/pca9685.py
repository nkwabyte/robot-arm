"""Minimal PCA9685 16-channel servo driver over I2C (smbus2). Falls back to a logging stub."""
import time

try:
    from smbus2 import SMBus
except ImportError:                                   # pragma: no cover
    SMBus = None

MODE1, PRESCALE, LED0_ON_L = 0x00, 0xFE, 0x06


def angle_to_count(angle, freq_hz=50, min_us=500, max_us=2500):
    """Servo angle 0..180 deg -> PCA9685 12-bit 'off' count."""
    angle = max(0.0, min(180.0, float(angle)))
    pulse_us = min_us + (max_us - min_us) * angle / 180.0
    return int(round(pulse_us * 4096.0 * freq_hz / 1_000_000.0))


class PCA9685:
    def __init__(self, bus=1, address=0x40, freq_hz=50, min_us=500, max_us=2500):
        if SMBus is None:
            raise RuntimeError("smbus2 is not installed (pip install smbus2) or I2C is not enabled")
        self.bus = SMBus(bus)
        self.addr, self.freq, self.min_us, self.max_us = address, freq_hz, min_us, max_us
        self.simulated = False
        self._init()

    def _init(self):
        self.bus.write_byte_data(self.addr, MODE1, 0x10)                     # sleep
        prescale = int(round(25_000_000.0 / (4096 * self.freq)) - 1)
        self.bus.write_byte_data(self.addr, PRESCALE, prescale)
        self.bus.write_byte_data(self.addr, MODE1, 0x20)                     # wake, auto-increment
        time.sleep(0.005)

    def set_pwm(self, channel, on, off):
        base = LED0_ON_L + 4 * channel
        self.bus.write_i2c_block_data(self.addr, base, [on & 0xFF, on >> 8, off & 0xFF, off >> 8])

    def set_angle(self, channel, angle):
        self.set_pwm(channel, 0, angle_to_count(angle, self.freq, self.min_us, self.max_us))

    def release(self, channel):
        """Stop sending pulses (servo goes limp)."""
        self.set_pwm(channel, 0, 0)

    def close(self):
        try:
            self.bus.close()
        except Exception:
            pass


class NullPCA9685:
    """Used in simulation or when the PCA9685 is not present: remembers angles, prints nothing."""

    def __init__(self, *_, **__):
        self.simulated = True
        self.angles = {}

    def set_angle(self, channel, angle):
        self.angles[channel] = angle

    def release(self, channel):
        self.angles.pop(channel, None)

    def close(self):
        pass
