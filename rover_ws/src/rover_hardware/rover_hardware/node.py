"""hardware_interface: the only node that touches the PCA9685.

Subscribes
  /drive/command        rover_interfaces/DriveCommand  (left_us / right_us)
  /arm/joint_commands   sensor_msgs/JointState         (angles in degrees, matched by joint name)
Writes all channels at a fixed rate, re-validating everything against its own limits.

Safety
  - ESCs held at center for esc.arm_time_s after start (ESC arming)
  - no drive command for esc.timeout_s -> ESCs to center
  - a servo channel stays OFF until its first valid command (no jump to a made-up angle)
  - on shutdown: ESCs set to center
NOTE: the PCA9685 keeps outputting its last pulses if this process dies. ESC center is the
last thing written on a clean exit; see README for hardware-level options.
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rover_interfaces.msg import DriveCommand
from sensor_msgs.msg import JointState

from .outputs import WHEELS, EscConfig, JointHw, check_channels
from .params import float_list, param

IN_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                    reliability=ReliabilityPolicy.BEST_EFFORT)
REFRESH_ALL_S = 1.0   # rewrite every channel this often even if unchanged (recovers from glitches)


class DryRunPCA:
    """Stand-in for PCA9685 when dry_run=true: remembers pulses, writes nothing."""

    def __init__(self, logger):
        self.log = logger
        self.freq_hz = None
        self.pulses = {}

    def set_frequency(self, hz):
        self.freq_hz = hz
        return hz

    def set_pulse_us(self, channel, us):
        self.pulses[channel] = us

    def all_off(self):
        self.pulses = {}

    def close(self):
        pass


class HardwareInterface(Node):
    def __init__(self):
        super().__init__("hardware_interface")

        f = lambda name, d: float(param(self, name, d))  # noqa: E731
        self.rate_hz = f("rate_hz", 50.0)
        self.dry_run = bool(param(self, "dry_run", False))
        bus = int(param(self, "i2c_bus", 1))
        address = int(param(self, "i2c_address", 0x40))
        freq = f("pwm_frequency_hz", 50.0)
        osc = f("oscillator_hz", 25_000_000.0)

        # ---- ESCs
        self.esc = EscConfig(
            channels={w: int(param(self, f"esc.{w}_channel", i)) for i, w in enumerate(WHEELS)},
            invert={w: bool(param(self, f"esc.{w}_invert", False)) for w in WHEELS},
            min_us=f("esc.min_us", 1000.0),
            center_us=f("esc.center_us", 1500.0),
            max_us=f("esc.max_us", 2000.0),
        )
        self.esc.validate()
        self.esc_arm_time = f("esc.arm_time_s", 3.0)
        self.esc_timeout = f("esc.timeout_s", 0.3)

        # ---- joints
        n = int(param(self, "joints.num_joints", 2))
        names = [str(s) for s in param(self, "joints.names", ["shoulder", "wrist"])]

        def arr(name, default, cast=float):
            raw = param(self, f"joints.{name}", default)
            values = [cast(v) for v in raw] if cast is not float else float_list(raw, name)
            if len(values) != n:
                raise ValueError(f"joints.{name} needs {n} values, got {len(values)}")
            return values

        if len(names) != n:
            raise ValueError(f"joints.num_joints={n} but joints.names has {len(names)} entries")
        channels = arr("channels", list(range(4, 4 + n)), int)
        mins = arr("min_deg", [0.0] * n)
        maxs = arr("max_deg", [180.0] * n)
        ranges = arr("servo_range_deg", [180.0] * n)
        pmin = arr("pulse_min_us", [500.0] * n)
        pmax = arr("pulse_max_us", [2500.0] * n)
        inv = arr("invert", [False] * n, bool)
        self.joints = [JointHw(names[i], channels[i], mins[i], maxs[i], ranges[i],
                               pmin[i], pmax[i], inv[i]) for i in range(n)]
        for j in self.joints:
            j.validate()
        self.joint_by_name = {j.name: j for j in self.joints}
        self.joint_timeout = f("joints.timeout_s", 0.0)       # 0 = never time out
        self.release_on_timeout = bool(param(self, "joints.release_on_timeout", False))

        check_channels(self.esc, self.joints)

        # ---- device
        if self.dry_run:
            self.pca = DryRunPCA(self.get_logger())
        else:
            from .pca9685 import PCA9685
            self.pca = PCA9685(bus, address, osc)
        actual = self.pca.set_frequency(freq)

        # ---- state
        self.start_time = time.monotonic()
        self.drive_us = None              # (left_us, right_us)
        self.drive_time = 0.0
        self.joint_us = {j.name: None for j in self.joints}   # None = channel off
        self.joint_time = {j.name: 0.0 for j in self.joints}
        self.written = {}                 # channel -> last pulse written
        self.last_refresh = 0.0
        self.i2c_errors = 0
        self.armed_logged = False
        self.drive_timed_out = True

        self.create_subscription(DriveCommand, "/drive/command", self.on_drive, IN_QOS)
        self.create_subscription(JointState, "/arm/joint_commands", self.on_joints, IN_QOS)
        self.create_subscription(JointState, "/camera/joint_commands", self.on_joints, IN_QOS)
        self.create_timer(1.0 / self.rate_hz, self.tick)
        if self.dry_run:
            self.create_timer(1.0, self.log_dry_run)

        log = self.get_logger()
        log.info(f"hardware_interface up{' (DRY RUN - no I2C)' if self.dry_run else ''}: "
                 f"bus {bus} addr 0x{address:02x}, {actual:.2f} Hz, {self.rate_hz:.0f} Hz loop")
        log.info("  ESC " + ", ".join(
            f"{w.upper()}=ch{self.esc.channels[w]}{'(inv)' if self.esc.invert[w] else ''}"
            for w in WHEELS) + f", {self.esc.min_us:.0f}/{self.esc.center_us:.0f}/"
            f"{self.esc.max_us:.0f} us, arming {self.esc_arm_time:.1f}s")
        for j in self.joints:
            log.info(f"  joint {j.name}=ch{j.channel}{'(inv)' if j.invert else ''} "
                     f"[{j.min_deg:.0f}, {j.max_deg:.0f}] deg -> "
                     f"{j.pulse_min_us:.0f}..{j.pulse_max_us:.0f} us over {j.range_deg:.0f} deg")
        self.tick()  # ESCs to center immediately

    # ------------------------------------------------------------ inputs
    def on_drive(self, msg: DriveCommand):
        if math.isfinite(msg.left_us) and math.isfinite(msg.right_us):
            self.drive_us = (msg.left_us, msg.right_us)
            self.drive_time = time.monotonic()

    def on_joints(self, msg: JointState):
        if len(msg.name) != len(msg.position):
            return
        now = time.monotonic()
        for name, angle in zip(msg.name, msg.position):
            j = self.joint_by_name.get(name)
            if j is None:
                self.get_logger().warn(f"no channel configured for joint '{name}'",
                                       throttle_duration_sec=5.0)
                continue
            us = j.pulse(angle)
            if us is not None:
                self.joint_us[name] = us
                self.joint_time[name] = now

    # ------------------------------------------------------------ loop
    def desired(self, now):
        out = {}
        # ESCs
        arming = now - self.start_time < self.esc_arm_time
        stale = now - self.drive_time > self.esc_timeout
        if not arming and not self.armed_logged:
            self.get_logger().info("ESC arming time done - accepting drive commands")
            self.armed_logged = True
        if not arming:
            if stale and not self.drive_timed_out:
                self.get_logger().warn("no /drive/command - ESCs to center")
            self.drive_timed_out = stale
        if arming or stale or self.drive_us is None:
            pulses = {w: self.esc.center_us for w in WHEELS}
        else:
            pulses = self.esc.wheel_pulses(*self.drive_us)
        for w in WHEELS:
            out[self.esc.channels[w]] = pulses[w]
        # servos
        for j in self.joints:
            us = self.joint_us[j.name]
            if (us is not None and self.joint_timeout > 0 and self.release_on_timeout and
                    now - self.joint_time[j.name] > self.joint_timeout):
                us = None
            out[j.channel] = 0.0 if us is None else us   # 0 = channel off
        out[14] = out[15] = 1500.0
        return out

    def tick(self):
        now = time.monotonic()
        refresh = now - self.last_refresh >= REFRESH_ALL_S
        if refresh:
            self.last_refresh = now
        for ch, us in self.desired(now).items():
            if refresh or self.written.get(ch) != us:
                try:
                    self.pca.set_pulse_us(ch, us)
                    self.written[ch] = us
                except OSError as e:
                    self.i2c_errors += 1
                    self.written.pop(ch, None)   # retry next tick
                    self.get_logger().error(f"I2C write failed (ch{ch}): {e} "
                                            f"[{self.i2c_errors} errors]",
                                            throttle_duration_sec=1.0)

    def log_dry_run(self):
        p = self.pca.pulses
        esc = " ".join(f"{w.upper()}:{p.get(self.esc.channels[w], 0):.0f}" for w in WHEELS)
        arm = " ".join(f"{j.name}:{p.get(j.channel, 0):.0f}" for j in self.joints)
        self.get_logger().info(f"[dry] us  {esc} | {arm}")

    def safe_shutdown(self):
        for w in WHEELS:
            try:
                self.pca.set_pulse_us(self.esc.channels[w], self.esc.center_us)
            except Exception:
                pass
        self.pca.close()


def main(args=None):
    rclpy.init(args=args)
    node = HardwareInterface()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.safe_shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
