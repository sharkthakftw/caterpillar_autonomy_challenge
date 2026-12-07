"""Pure arm-motion logic (no ROS imports, unit-testable).

- Smoothing curves (linear / cubic / quintic)
- Sequence parsing from flat parameter dicts
- ArmEngine: jog + sequence playback state machine, stepped at a fixed rate
"""

import math
import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional

MODE_IDLE, MODE_JOG, MODE_SEQUENCE, MODE_STOPPED = 0, 1, 2, 3
MODE_NAMES = {MODE_IDLE: "IDLE", MODE_JOG: "JOG", MODE_SEQUENCE: "SEQUENCE", MODE_STOPPED: "STOPPED"}


# ---------------------------------------------------------------- smoothing
def _linear(u):
    return u


def _cubic(u):  # zero velocity at both ends
    return u * u * (3.0 - 2.0 * u)


def _quintic(u):  # zero velocity and acceleration at both ends
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


SMOOTHING = {"linear": _linear, "cubic": _cubic, "quintic": _quintic}


def get_smoothing(name):
    try:
        return SMOOTHING[name.lower()]
    except KeyError:
        raise ValueError(f"smoothing must be one of {sorted(SMOOTHING)}, got {name!r}")


# ---------------------------------------------------------------- sequences
@dataclass
class Step:
    targets: List[Optional[float]]   # per joint; None = not given -> hold where it is
    durations: List[float]           # per joint, seconds
    delay: float = 0.0               # hold time after the move, seconds


_STEP_RE = re.compile(r"^step_(\d+)$")


def parse_sequences(flat: Dict[str, object], joint_names: List[str],
                    min_deg: List[float], max_deg: List[float],
                    default_duration: float):
    """Build {sequence_name: [Step, ...]} from parameters under the `sequences.` prefix.

    `flat` keys look like "dig.step_1.shoulder" -> 70.0. Per step:
        <joint name>:          target angle in degrees (omit -> joint holds)
        duration:              seconds for all joints in this step (default: default_duration)
        <joint name>_duration: per-joint override
        delay:                 seconds to hold after reaching the step
    Steps run in numeric order (step_2 before step_10).
    Returns (sequences, warnings).
    """
    raw: Dict[str, Dict[int, Dict[str, object]]] = {}
    warnings = []
    for key, value in flat.items():
        parts = key.split(".")
        if len(parts) != 3:
            warnings.append(f"ignoring 'sequences.{key}' (expected sequences.<name>.step_<n>.<key>)")
            continue
        seq, step, item = parts
        m = _STEP_RE.match(step)
        if not m:
            warnings.append(f"ignoring 'sequences.{key}': step names must look like step_1, step_2, ...")
            continue
        raw.setdefault(seq, {}).setdefault(int(m.group(1)), {})[item] = value

    index = {n: i for i, n in enumerate(joint_names)}
    sequences: Dict[str, List[Step]] = {}
    for seq, steps in raw.items():
        built = []
        for num in sorted(steps):
            items = steps[num]
            where = f"sequences.{seq}.step_{num}"
            targets: List[Optional[float]] = [None] * len(joint_names)
            base = _number(items.get("duration", default_duration), f"{where}.duration")
            durations = [base] * len(joint_names)
            delay = _number(items.get("delay", 0.0), f"{where}.delay")
            for item, value in items.items():
                if item in ("duration", "delay"):
                    continue
                if item in index:
                    i = index[item]
                    angle = _number(value, f"{where}.{item}")
                    clamped = min(max(angle, min_deg[i]), max_deg[i])
                    if clamped != angle:
                        warnings.append(f"{where}.{item}={angle} outside "
                                        f"[{min_deg[i]}, {max_deg[i]}] - clamped to {clamped}")
                    targets[i] = clamped
                elif item.endswith("_duration") and item[: -len("_duration")] in index:
                    durations[index[item[: -len("_duration")]]] = _number(value, f"{where}.{item}")
                else:
                    warnings.append(f"ignoring unknown key {where}.{item} "
                                    f"(joints are {joint_names})")
            if any(d < 0 for d in durations) or delay < 0:
                raise ValueError(f"{where}: durations and delay must be >= 0")
            built.append(Step(targets, durations, delay))
        sequences[seq] = built
    return sequences, warnings


def _number(value, where):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{where} must be a number, got {value!r}")
    return float(value)


# ---------------------------------------------------------------- engine
@dataclass
class _Playback:
    name: str
    steps: List[Step]
    index: int = 0
    phase: str = "move"            # "move" | "hold"
    t: float = 0.0
    start: List[float] = field(default_factory=list)
    target: List[float] = field(default_factory=list)


class ArmEngine:
    def __init__(self, names, min_deg, max_deg, init_deg, jog_speed_dps, smoothing="quintic"):
        n = len(names)
        for label, arr in (("min_deg", min_deg), ("max_deg", max_deg),
                           ("init_deg", init_deg), ("jog_speed_dps", jog_speed_dps)):
            if len(arr) != n:
                raise ValueError(f"{label} has {len(arr)} values but there are {n} joints")
        for i in range(n):
            if min_deg[i] >= max_deg[i]:
                raise ValueError(f"joint '{names[i]}': min_deg must be < max_deg")
        self.names = list(names)
        self.min = list(min_deg)
        self.max = list(max_deg)
        self.speed = [abs(s) for s in jog_speed_dps]
        self.curve = get_smoothing(smoothing)
        self.pos = [self._clamp(i, a) for i, a in enumerate(init_deg)]
        self.jog = [0.0] * n
        self.mode = MODE_IDLE
        self.play: Optional[_Playback] = None

    def _clamp(self, i, angle):
        return min(max(angle, self.min[i]), self.max[i])

    # ---- commands
    def set_jog(self, velocities):
        """velocities: per joint -1..1. Any non-zero value takes over from a sequence/stop."""
        self.jog = [max(-1.0, min(1.0, v)) for v in velocities]
        moving = any(v != 0.0 for v in self.jog)
        if moving:
            self.play = None
            self.mode = MODE_JOG
        elif self.mode == MODE_JOG:
            self.mode = MODE_IDLE

    def start_sequence(self, name, steps):
        if not steps:
            raise ValueError(f"sequence '{name}' has no steps")
        self.play = _Playback(name=name, steps=steps)
        self._begin_step()
        self.mode = MODE_SEQUENCE

    def stop(self):
        self.play = None
        self.jog = [0.0] * len(self.names)
        self.mode = MODE_STOPPED

    # ---- stepping
    def update(self, dt):
        if self.mode == MODE_JOG:
            for i, v in enumerate(self.jog):
                if v:
                    self.pos[i] = self._clamp(i, self.pos[i] + v * self.speed[i] * dt)
        elif self.mode == MODE_SEQUENCE and self.play:
            self._advance(dt)
        return self.pos

    def _begin_step(self):
        p = self.play
        step = p.steps[p.index]
        p.phase, p.t = "move", 0.0
        p.start = list(self.pos)
        p.target = [p.start[i] if t is None else t for i, t in enumerate(step.targets)]

    def _advance(self, dt):
        p = self.play
        step = p.steps[p.index]
        p.t += dt
        if p.phase == "move":
            done = True
            for i in range(len(self.pos)):
                d = step.durations[i]
                u = 1.0 if d <= 0 else min(p.t / d, 1.0)
                if u < 1.0:
                    done = False
                self.pos[i] = p.start[i] + (p.target[i] - p.start[i]) * self.curve(u)
            if done:
                p.phase, p.t = "hold", 0.0
        if p.phase == "hold" and p.t >= step.delay:
            p.index += 1
            if p.index >= len(p.steps):
                self.play = None
                self.mode = MODE_IDLE
            else:
                self._begin_step()

    # ---- status
    @property
    def sequence_name(self):
        return self.play.name if self.play else ""

    @property
    def step_progress(self):
        return (self.play.index + 1, len(self.play.steps)) if self.play else (0, 0)
