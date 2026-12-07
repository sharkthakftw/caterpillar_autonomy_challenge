"""Minimal PCA9685 driver over I2C (smbus2). No Adafruit/Blinka dependency.

All 16 channels share one PWM frequency; 50 Hz suits both hobby servos and ESCs.
"""

import time

MODE1 = 0x00
MODE2 = 0x01
LED0_ON_L = 0x06
ALL_LED_ON_L = 0xFA
PRESCALE = 0xFE

MODE1_RESTART = 0x80
MODE1_AI = 0x20       # register auto-increment
MODE1_SLEEP = 0x10
MODE1_ALLCALL = 0x01
MODE2_OUTDRV = 0x04   # totem-pole outputs
FULL_OFF_BIT = 0x10   # bit 4 of LEDn_OFF_H


def prescale_for(freq_hz, oscillator_hz=25_000_000.0):
    value = int(round(oscillator_hz / (4096.0 * freq_hz))) - 1
    return max(3, min(255, value))


def actual_frequency(prescale, oscillator_hz=25_000_000.0):
    return oscillator_hz / (4096.0 * (prescale + 1))


def us_to_ticks(pulse_us, freq_hz):
    """Pulse width in microseconds -> 12-bit off tick at the given (actual) frequency."""
    ticks = int(round(pulse_us * freq_hz * 4096.0 / 1_000_000.0))
    return max(0, min(4095, ticks))


class PCA9685:
    def __init__(self, bus=1, address=0x40, oscillator_hz=25_000_000.0):
        from smbus2 import SMBus  # imported here so dry-run works without smbus2

        self.address = address
        self.oscillator_hz = oscillator_hz
        self.bus = SMBus(bus)
        self.freq_hz = None
        self._write(MODE2, MODE2_OUTDRV)
        # wake from power-on sleep + auto-increment (needed for the 4-byte block writes)
        self._write(MODE1, MODE1_ALLCALL | MODE1_AI)
        time.sleep(0.005)
        self.all_off()

    def _write(self, reg, value):
        self.bus.write_byte_data(self.address, reg, value & 0xFF)

    def _read(self, reg):
        return self.bus.read_byte_data(self.address, reg)

    def set_frequency(self, freq_hz):
        prescale = prescale_for(freq_hz, self.oscillator_hz)
        old = self._read(MODE1)
        self._write(MODE1, (old & 0x7F) | MODE1_SLEEP)   # prescale is only writable while asleep
        self._write(PRESCALE, prescale)
        self._write(MODE1, old & ~MODE1_SLEEP & 0x7F)
        time.sleep(0.005)
        self._write(MODE1, (old & ~MODE1_SLEEP & 0xFF) | MODE1_RESTART | MODE1_AI)
        self.freq_hz = actual_frequency(prescale, self.oscillator_hz)
        return self.freq_hz

    def set_ticks(self, channel, off_ticks):
        """Pulse starts at tick 0, ends at off_ticks. off_ticks <= 0 -> output fully off."""
        if not 0 <= channel <= 15:
            raise ValueError(f"channel {channel} out of range 0..15")
        if off_ticks <= 0:
            data = [0, 0, 0, FULL_OFF_BIT]
        else:
            off = min(4095, int(off_ticks))
            data = [0, 0, off & 0xFF, off >> 8]
        self.bus.write_i2c_block_data(self.address, LED0_ON_L + 4 * channel, data)

    def set_pulse_us(self, channel, pulse_us):
        if pulse_us <= 0:
            self.set_ticks(channel, 0)
        else:
            self.set_ticks(channel, us_to_ticks(pulse_us, self.freq_hz))

    def all_off(self):
        self.bus.write_i2c_block_data(self.address, ALL_LED_ON_L, [0, 0, 0, FULL_OFF_BIT])

    def close(self):
        try:
            self.bus.close()
        except Exception:
            pass
