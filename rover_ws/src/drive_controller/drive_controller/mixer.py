"""Pure differential-drive logic (no ROS imports, so it can be unit-tested anywhere)."""

import math
from dataclasses import dataclass


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def mix(linear, angular, turn_gain=1.0):
    """Arcade mix. linear/angular in -1..1 (angular > 0 = turn left, ROS convention).

    Returns (left, right) in -1..1. If a side would exceed 1, both sides are scaled
    down together so the turn ratio is kept.
    """
    left = linear - angular * turn_gain
    right = linear + angular * turn_gain
    biggest = max(1.0, abs(left), abs(right))
    return left / biggest, right / biggest


def ramp(current, target, accel_limit, decel_limit, dt):
    """Move `current` toward `target`, limited in rate.

    accel_limit: max increase of |output| per second (0 = no limit)
    decel_limit: max decrease of |output| per second (0 = no limit)
    Reversing goes through zero using the decel limit first.
    """
    if current * target < 0:  # reversing: first come down to zero
        limit = decel_limit
        target_now = 0.0
    elif abs(target) < abs(current):
        limit = decel_limit
        target_now = target
    else:
        limit = accel_limit
        target_now = target

    if limit <= 0:  # unlimited: jump straight there (via zero for one tick when reversing)
        return target_now
    step = limit * dt
    delta = target_now - current
    if abs(delta) <= step:
        return target_now
    return current + math.copysign(step, delta)


@dataclass
class PwmRange:
    min_us: float = 1000.0
    center_us: float = 1500.0
    max_us: float = 2000.0
    start_offset_us: float = 0.0   # skip the ESC's dead zone around center

    def validate(self):
        if not (self.min_us < self.center_us < self.max_us):
            raise ValueError(
                f"pwm needs min < center < max, got {self.min_us} / {self.center_us} / {self.max_us}")
        span = min(self.center_us - self.min_us, self.max_us - self.center_us)
        if not (0 <= self.start_offset_us < span):
            raise ValueError(f"pwm.start_offset_us must be in [0, {span})")

    def to_us(self, value):
        """-1..1 -> pulse width. 0 -> exactly center."""
        value = clamp(value, -1.0, 1.0)
        if value > 0:
            lo = self.center_us + self.start_offset_us
            return lo + value * (self.max_us - lo)
        if value < 0:
            hi = self.center_us - self.start_offset_us
            return hi + value * (hi - self.min_us)
        return self.center_us


def shape(value, deadband, max_output):
    """Apply deadband (small values -> 0) and the speed cap."""
    if abs(value) < deadband:
        return 0.0
    return clamp(value, -1.0, 1.0) * max_output
