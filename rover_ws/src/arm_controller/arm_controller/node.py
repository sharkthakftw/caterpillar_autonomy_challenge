"""arm_controller: N-joint, hardware-independent arm controller.

Inputs
  /arm/jog                     rover_interfaces/ArmJog   hold-to-move (re-sent while held)
  ~/run_sequence               rover_interfaces/RunSequence   e.g. "dig", "dump", "neutral"
  ~/move_to                    rover_interfaces/MoveJoints    absolute angles over a duration
  ~/stop                       std_srvs/Trigger               freeze where it is
Outputs (fixed rate)
  /arm/joint_commands          sensor_msgs/JointState    position = commanded angle, DEGREES
  /arm/status                  rover_interfaces/ArmStatus

Joint count, names, limits, init pose, jog speeds and every sequence come from params.
No channel numbers here: rover_hardware maps joint names to PCA9685 channels.
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rover_interfaces.msg import ArmJog, ArmStatus
from rover_interfaces.srv import MoveJoints, RunSequence
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from .engine import MODE_NAMES, ArmEngine, Step, parse_sequences
from .params import float_list, param

IN_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                    reliability=ReliabilityPolicy.BEST_EFFORT)
OUT_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.RELIABLE)


class ArmController(Node):
    def __init__(self):
        # sequences.* keys are free-form, so let the YAML declare them
        super().__init__("arm_controller", automatically_declare_parameters_from_overrides=True)

        n = int(param(self, "num_joints", 2))
        names = [str(s) for s in param(self, "joint_names", ["shoulder", "wrist"])]
        if n < 1 or len(names) != n:
            raise ValueError(f"num_joints={n} but joint_names has {len(names)} entries")
        if len(set(names)) != n:
            raise ValueError(f"joint_names must be unique: {names}")

        def arr(name, default):
            values = float_list(param(self, name, default), name)
            if len(values) != n:
                raise ValueError(f"'{name}' needs {n} values (one per joint), got {len(values)}")
            return values

        min_deg = arr("min_deg", [0.0] * n)
        max_deg = arr("max_deg", [180.0] * n)
        init_deg = arr("init_deg", [90.0] * n)
        jog_speed = arr("jog_speed_dps", [30.0] * n)

        self.rate_hz = float(param(self, "rate_hz", 50.0))
        self.jog_timeout = float(param(self, "jog_timeout_s", 0.3))
        status_rate = float(param(self, "status_rate_hz", 10.0))
        smoothing = str(param(self, "smoothing", "quintic"))
        default_duration = float(param(self, "default_step_duration_s", 2.0))
        startup_sequence = str(param(self, "startup_sequence", ""))

        self.engine = ArmEngine(names, min_deg, max_deg, init_deg, jog_speed, smoothing)
        self.index = {name: i for i, name in enumerate(names)}

        flat = {k: p.value for k, p in self.get_parameters_by_prefix("sequences").items()}
        self.sequences, warnings = parse_sequences(flat, names, min_deg, max_deg, default_duration)
        for w in warnings:
            self.get_logger().warn(w)

        self.jog_cmd = [0.0] * n
        self.jog_time = None

        self.create_subscription(ArmJog, "/arm/jog", self.on_jog, IN_QOS)
        self.joint_pub = self.create_publisher(JointState, "/arm/joint_commands", OUT_QOS)
        self.status_pub = self.create_publisher(ArmStatus, "/arm/status", OUT_QOS)
        self.create_service(RunSequence, "~/run_sequence", self.on_run_sequence)
        self.create_service(MoveJoints, "~/move_to", self.on_move_to)
        self.create_service(Trigger, "~/stop", self.on_stop)

        self.dt = 1.0 / self.rate_hz
        self.create_timer(self.dt, self.tick)
        self.create_timer(1.0 / status_rate, self.publish_status)

        log = self.get_logger()
        log.info(f"arm_controller up: {n} joints at {self.rate_hz:.0f} Hz, smoothing={smoothing}")
        for i, name in enumerate(names):
            log.info(f"  {name}: [{min_deg[i]:.1f}, {max_deg[i]:.1f}] deg, init "
                     f"{self.engine.pos[i]:.1f}, jog {jog_speed[i]:.1f} deg/s")
        for seq, steps in sorted(self.sequences.items()):
            log.info(f"  sequence '{seq}': {len(steps)} step(s)")

        self.publish_joints()  # publish the init pose right away
        if startup_sequence:
            ok, msg = self.start(startup_sequence)
            (log.info if ok else log.error)(f"startup sequence: {msg}")

    # ------------------------------------------------------------ inputs
    def on_jog(self, msg: ArmJog):
        if len(msg.names) != len(msg.velocity):
            self.get_logger().warn("ArmJog names/velocity length mismatch", throttle_duration_sec=2.0)
            return
        cmd = [0.0] * len(self.jog_cmd)
        for name, v in zip(msg.names, msg.velocity):
            i = self.index.get(name)
            if i is None:
                self.get_logger().warn(f"jog for unknown joint '{name}'", throttle_duration_sec=5.0)
                continue
            cmd[i] = v if math.isfinite(v) else 0.0
        self.jog_cmd = cmd
        self.jog_time = self.get_clock().now()

    def start(self, name):
        steps = self.sequences.get(name)
        if steps is None:
            return False, f"unknown sequence '{name}' (have: {sorted(self.sequences)})"
        try:
            self.engine.start_sequence(name, steps)
        except ValueError as e:
            return False, str(e)
        return True, f"sequence '{name}' started ({len(steps)} steps)"

    def on_run_sequence(self, req, res):
        res.success, res.message = self.start(req.name)
        (self.get_logger().info if res.success else self.get_logger().warn)(res.message)
        return res

    def on_move_to(self, req, res):
        if len(req.names) != len(req.angles):
            res.success, res.message = False, "names and angles must have the same length"
            return res
        if not math.isfinite(req.duration) or req.duration < 0:
            res.success, res.message = False, "duration must be >= 0"
            return res
        targets = [None] * len(self.index)
        for name, angle in zip(req.names, req.angles):
            i = self.index.get(name)
            if i is None or not math.isfinite(angle):
                res.success, res.message = False, f"bad joint/angle: {name}={angle}"
                return res
            targets[i] = min(max(angle, self.engine.min[i]), self.engine.max[i])
        self.engine.start_sequence("move_to", [Step(targets, [req.duration] * len(targets), 0.0)])
        res.success, res.message = True, "move started"
        return res

    def on_stop(self, _req, res):
        self.engine.stop()
        self.jog_cmd = [0.0] * len(self.jog_cmd)
        res.success, res.message = True, "arm stopped and holding"
        self.get_logger().warn("STOP")
        return res

    # ------------------------------------------------------------ loop
    def tick(self):
        now = self.get_clock().now()
        if (self.jog_time is not None and
                (now - self.jog_time).nanoseconds * 1e-9 > self.jog_timeout):
            self.jog_cmd = [0.0] * len(self.jog_cmd)
            self.jog_time = None
        self.engine.set_jog(self.jog_cmd)
        self.engine.update(self.dt)
        self.publish_joints(now)

    def publish_joints(self, now=None):
        msg = JointState()
        msg.header.stamp = (now or self.get_clock().now()).to_msg()
        msg.name = self.engine.names
        msg.position = list(self.engine.pos)
        self.joint_pub.publish(msg)

    def publish_status(self):
        msg = ArmStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mode = self.engine.mode
        msg.sequence = self.engine.sequence_name
        msg.step, msg.total_steps = self.engine.step_progress
        msg.names = self.engine.names
        msg.positions = list(self.engine.pos)
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ArmController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


__all__ = ["ArmController", "MODE_NAMES"]

if __name__ == "__main__":
    main()
