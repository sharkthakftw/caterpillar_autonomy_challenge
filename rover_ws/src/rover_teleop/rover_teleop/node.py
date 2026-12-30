"""teleop_bridge: the rover's only network-facing node.

UDP control packets (full operator state, ~50 Hz, see protocol.py)
  -> /cmd_vel (Twist), /arm/jog (ArmJog) at a fixed rate
  -> arm_controller services on edges: tool press -> run_sequence, pause / link loss -> stop
UDP status packets back to the sender at ~10 Hz (no ACKs: nothing ever waits for them).

Safety
  - packets older than the newest applied one are dropped (sequence numbers)
  - link watchdog: no valid packet for link_timeout_s -> zero drive + zero jog (+ arm stop)
  - when the link (re)starts, edges are re-initialised so a stale tool press never fires
"""

import queue
import socket
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rover_interfaces.msg import ArmJog, ArmStatus
from rover_interfaces.srv import RunSequence
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState

from . import protocol as proto
from .params import param

OUT_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.RELIABLE)
IN_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                    reliability=ReliabilityPolicy.BEST_EFFORT)


class TeleopBridge(Node):
    def __init__(self):
        super().__init__("teleop_bridge")

        self.listen_ip = str(param(self, "listen_ip", "0.0.0.0"))
        self.listen_port = int(param(self, "listen_port", 9100))
        self.rate_hz = float(param(self, "rate_hz", 50.0))
        self.link_timeout = float(param(self, "link_timeout_s", 0.25))
        status_rate = float(param(self, "status_rate_hz", 10.0))
        self.max_linear = float(param(self, "max_linear", 1.0))
        self.max_angular = float(param(self, "max_angular", 1.0))
        self.jog_joints = [str(s) for s in param(self, "jog_joints", ["shoulder", "wrist"])]
        if len(self.jog_joints) != 2:
            raise ValueError("jog_joints needs exactly 2 names: [<shoulder joint>, <wrist joint>]")
        self.tool_sequence = {t: str(param(self, f"tool_sequences.{t}", t))
                              for t in proto.TOOL_IDS}
        self.stop_arm_on_link_loss = bool(param(self, "stop_arm_on_link_loss", True))
        arm_ns = str(param(self, "arm_controller_name", "/arm_controller")).rstrip("/")
        dscp = int(param(self, "dscp", 46))

        # ---- shared state (receiver thread writes, timer reads)
        self.lock = threading.Lock()
        self.state = None           # last applied control dict
        self.last_rx = 0.0          # monotonic time of last applied packet
        self.peer = None            # (ip, port) to send status to
        self.last_seq = None
        self.dropped = 0
        self.events = queue.SimpleQueue()

        self.link_up = False
        self.arm_mode = proto.ARM_MODE_UNKNOWN

        # ---- ROS
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", OUT_QOS)
        self.camera_angle = 90.0
        self.camera_pub = self.create_publisher(JointState, "/camera/joint_commands", OUT_QOS)
        self.jog_pub = self.create_publisher(ArmJog, "/arm/jog", OUT_QOS)
        self.create_subscription(ArmStatus, "/arm/status", self.on_arm_status, IN_QOS)
        self.seq_client = self.create_client(RunSequence, f"{arm_ns}/run_sequence")
        self.stop_client = self.create_client(Trigger, f"{arm_ns}/stop")

        # ---- socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if dscp:
            try:
                self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, (dscp & 0x3F) << 2)
            except OSError as e:
                self.get_logger().warn(f"could not set DSCP: {e}")
        self.sock.bind((self.listen_ip, self.listen_port))
        self.sock.settimeout(0.1)
        self.running = True
        self.rx_thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.rx_thread.start()

        self.create_timer(1.0 / self.rate_hz, self.tick)
        self.create_timer(1.0 / status_rate, self.send_status)

        self.get_logger().info(
            f"teleop_bridge listening on udp://{self.listen_ip}:{self.listen_port}, "
            f"watchdog {self.link_timeout * 1000:.0f} ms, jog joints {self.jog_joints}, "
            f"tools {self.tool_sequence}")

    # ------------------------------------------------------------ network thread
    def receive_loop(self):
        while self.running:
            try:
                data, addr = self.sock.recvfrom(64)
            except socket.timeout:
                continue
            except OSError:
                if self.running:
                    time.sleep(0.05)
                continue
            pkt = proto.unpack_control(data)
            if pkt is None:
                continue
            now = time.monotonic()
            with self.lock:
                fresh = (self.state is None or now - self.last_rx > self.link_timeout)
                if not fresh and not proto.seq_newer(pkt["seq"], self.last_seq):
                    self.dropped += 1          # old or duplicate packet: never apply it
                    continue
                prev = self.state
                self.state = pkt
                self.last_seq = pkt["seq"]
                self.last_rx = now
                self.peer = addr
            if fresh:
                self.events.put(("link_up", addr))   # edges re-initialised: no trigger
                continue
            if pkt["tool_seq"] != prev["tool_seq"] and pkt["tool"]:
                self.events.put(("tool", pkt["tool"]))
            if pkt["paused"] and not prev["paused"]:
                self.events.put(("pause", None))

    # ------------------------------------------------------------ fixed-rate loop
    def tick(self):
        now = time.monotonic()
        with self.lock:
            state = self.state
            ok = state is not None and now - self.last_rx <= self.link_timeout

        while True:
            try:
                kind, arg = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "link_up":
                self.get_logger().info(f"link UP from {arg[0]}:{arg[1]}")
            elif kind == "pause":
                self.get_logger().warn("PAUSE - stopping arm")
                self.call_stop()
            elif kind == "tool":
                if state and state["paused"]:
                    self.get_logger().info(f"ignoring '{arg}' while paused")
                else:
                    self.call_sequence(self.tool_sequence.get(arg, arg))

        if self.link_up and not ok:
            self.get_logger().warn("link LOST - stopping drive and arm jog")
            if self.stop_arm_on_link_loss:
                self.call_stop()
        self.link_up = ok

        active = ok and not state["paused"]
        twist = Twist()
        if active and not state["brake"]:
            twist.linear.x = state["drive_x"] * self.max_linear
            twist.angular.z = state["drive_z"] * self.max_angular
        self.cmd_pub.publish(twist)

        jog = ArmJog()
        jog.header.stamp = self.get_clock().now().to_msg()
        jog.names = self.jog_joints
        jog.velocity = [state["shoulder"], state["wrist"]] if active else [0.0, 0.0]
        self.jog_pub.publish(jog)

        # Absolute targets make retransmission idempotent: held keys and repeated
        # packets never produce extra steps. Hold the last position on link loss.
        if active and state["camera"] is not None:
            self.camera_angle = float(state["camera"])
        camera = JointState()
        camera.header.stamp = self.get_clock().now().to_msg()
        camera.name = ["camera"]
        camera.position = [self.camera_angle]
        self.camera_pub.publish(camera)

    # ------------------------------------------------------------ arm services (async)
    def call_sequence(self, name):
        if not self.seq_client.service_is_ready():
            self.get_logger().error("arm_controller run_sequence service not available")
            return
        req = RunSequence.Request()
        req.name = name
        fut = self.seq_client.call_async(req)
        fut.add_done_callback(lambda f: self._log_result(f"run_sequence({name})", f))

    def call_stop(self):
        if not self.stop_client.service_is_ready():
            self.get_logger().error("arm_controller stop service not available")
            return
        fut = self.stop_client.call_async(Trigger.Request())
        fut.add_done_callback(lambda f: self._log_result("stop", f))

    def _log_result(self, what, fut):
        try:
            res = fut.result()
            (self.get_logger().info if res.success else self.get_logger().warn)(
                f"{what}: {res.message}")
        except Exception as e:
            self.get_logger().error(f"{what} failed: {e}")

    # ------------------------------------------------------------ status back to laptop
    def on_arm_status(self, msg: ArmStatus):
        self.arm_mode = msg.mode

    def send_status(self):
        with self.lock:
            peer, seq, state = self.peer, self.last_seq, self.state
            age = time.monotonic() - self.last_rx
        if state is None or peer is None or age > self.link_timeout:
            return
        data = proto.pack_status(seq, state["paused"],
                                 self.arm_mode == ArmStatus.MODE_SEQUENCE, self.arm_mode,
                                 age * 1000.0)
        try:
            self.sock.sendto(data, peer)
        except OSError:
            pass

    def close(self):
        self.running = False
        try:
            self.cmd_pub.publish(Twist())
        except Exception:
            pass
        self.sock.close()


def main(args=None):
    rclpy.init(args=args)
    node = TeleopBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
