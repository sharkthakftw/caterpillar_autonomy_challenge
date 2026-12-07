"""drive_controller: /cmd_vel (Twist) -> differential mix -> ramp -> ESC pulse widths.

Publishes rover_interfaces/DriveCommand on /drive/command at a fixed rate.
Knows nothing about PCA9685 channels or which motor is where (that is rover_hardware's job).
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rover_interfaces.msg import DriveCommand

from .mixer import PwmRange, clamp, mix, ramp, shape
from .params import param

CMD_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.BEST_EFFORT)
OUT_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.RELIABLE)


class DriveController(Node):
    def __init__(self):
        super().__init__("drive_controller")

        def p(name, default):
            return float(param(self, name, default))

        self.rate_hz = p("rate_hz", 50.0)
        self.cmd_timeout = p("cmd_timeout_s", 0.3)
        self.max_linear = p("max_linear", 1.0)
        self.max_angular = p("max_angular", 1.0)
        self.turn_gain = p("turn_gain", 1.0)
        self.max_output = clamp(p("max_output", 1.0), 0.0, 1.0)
        self.deadband = p("deadband", 0.05)
        self.accel_limit = p("accel_limit", 2.0)
        self.decel_limit = p("decel_limit", 5.0)
        self.pwm = PwmRange(
            min_us=p("pwm.min_us", 1000.0),
            center_us=p("pwm.center_us", 1500.0),
            max_us=p("pwm.max_us", 2000.0),
            start_offset_us=p("pwm.start_offset_us", 0.0),
        )
        self.pwm.validate()  # raises (node won't start) on a bad config
        if self.max_linear <= 0 or self.max_angular <= 0:
            raise ValueError("max_linear and max_angular must be > 0")

        self.target = (0.0, 0.0)       # mixed, shaped target (left, right)
        self.output = [0.0, 0.0]       # after ramping
        self.last_cmd_time = None
        self.timed_out = True

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, CMD_QOS)
        self.pub = self.create_publisher(DriveCommand, "/drive/command", OUT_QOS)
        self.dt = 1.0 / self.rate_hz
        self.create_timer(self.dt, self.tick)

        self.get_logger().info(
            f"drive_controller up: {self.rate_hz:.0f} Hz, pwm {self.pwm.min_us:.0f}/"
            f"{self.pwm.center_us:.0f}/{self.pwm.max_us:.0f} us, max_output {self.max_output:.2f}")

    def on_cmd_vel(self, msg: Twist):
        lin = msg.linear.x / self.max_linear
        ang = msg.angular.z / self.max_angular
        if not (math.isfinite(lin) and math.isfinite(ang)):
            self.get_logger().warn("ignoring non-finite /cmd_vel", throttle_duration_sec=2.0)
            return
        left, right = mix(clamp(lin, -1, 1), clamp(ang, -1, 1), self.turn_gain)
        self.target = (shape(left, self.deadband, self.max_output),
                       shape(right, self.deadband, self.max_output))
        self.last_cmd_time = self.get_clock().now()

    def tick(self):
        now = self.get_clock().now()
        stale = (self.last_cmd_time is None or
                 (now - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_timeout)
        if stale and not self.timed_out:
            self.get_logger().warn("no /cmd_vel - stopping")
        elif not stale and self.timed_out:
            self.get_logger().info("/cmd_vel receiving")
        self.timed_out = stale
        target = (0.0, 0.0) if stale else self.target

        for i in range(2):
            self.output[i] = ramp(self.output[i], target[i],
                                  self.accel_limit, self.decel_limit, self.dt)

        msg = DriveCommand()
        msg.header.stamp = now.to_msg()
        msg.left, msg.right = self.output
        msg.left_us = self.pwm.to_us(self.output[0])
        msg.right_us = self.pwm.to_us(self.output[1])
        self.pub.publish(msg)

    def publish_stop(self):
        msg = DriveCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.left_us = msg.right_us = self.pwm.center_us
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DriveController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.publish_stop()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
