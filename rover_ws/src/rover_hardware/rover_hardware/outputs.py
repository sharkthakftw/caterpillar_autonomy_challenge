"""Pure conversion + validation for the hardware layer (no ROS / I2C imports)."""

import math
from dataclasses import dataclass
from typing import List

WHEELS = ("fl", "fr", "bl", "br")
LEFT_WHEELS = ("fl", "bl")


@dataclass
class EscConfig:
    channels: dict          # wheel -> PCA channel
    invert: dict            # wheel -> bool (motor mounted/wired backwards)
    min_us: float = 1000.0
    center_us: float = 1500.0
    max_us: float = 2000.0

    def validate(self):
        if not (self.min_us < self.center_us < self.max_us):
            raise ValueError("esc needs min_us < center_us < max_us")

    def pulse(self, wheel, requested_us):
        """Validated pulse for one wheel. Bad input -> center (stop)."""
        if requested_us is None or not math.isfinite(requested_us):
            return self.center_us
        p = min(max(requested_us, self.min_us), self.max_us)
        if self.invert[wheel]:
            p = 2.0 * self.center_us - p
            p = min(max(p, self.min_us), self.max_us)
        return p

    def wheel_pulses(self, left_us, right_us):
        return {w: self.pulse(w, left_us if w in LEFT_WHEELS else right_us) for w in WHEELS}


@dataclass
class JointHw:
    name: str
    channel: int
    min_deg: float
    max_deg: float
    range_deg: float = 180.0     # angle the servo covers between pulse_min_us and pulse_max_us
    pulse_min_us: float = 500.0
    pulse_max_us: float = 2500.0
    invert: bool = False

    def validate(self):
        if self.min_deg >= self.max_deg:
            raise ValueError(f"joint '{self.name}': min_deg must be < max_deg")
        if not (0 <= self.min_deg and self.max_deg <= self.range_deg):
            raise ValueError(f"joint '{self.name}': limits must lie within 0..servo_range_deg "
                             f"({self.range_deg})")
        if self.pulse_min_us >= self.pulse_max_us:
            raise ValueError(f"joint '{self.name}': pulse_min_us must be < pulse_max_us")

    def pulse(self, angle_deg):
        """Angle (degrees) -> pulse width, clamped to the joint's limits. None if invalid."""
        if angle_deg is None or not math.isfinite(angle_deg):
            return None
        a = min(max(angle_deg, self.min_deg), self.max_deg)
        frac = a / self.range_deg
        if self.invert:
            frac = 1.0 - frac
        return self.pulse_min_us + frac * (self.pulse_max_us - self.pulse_min_us)


def check_channels(esc: EscConfig, joints: List[JointHw]):
    used = {}
    for wheel, ch in esc.channels.items():
        used.setdefault(ch, []).append(f"esc.{wheel}")
    for j in joints:
        used.setdefault(j.channel, []).append(f"joint.{j.name}")
    for ch, who in used.items():
        if not (isinstance(ch, int) and 0 <= ch <= 15):
            raise ValueError(f"channel {ch} ({', '.join(who)}) must be an integer 0..15")
        if len(who) > 1:
            raise ValueError(f"channel {ch} used more than once: {', '.join(who)}")
