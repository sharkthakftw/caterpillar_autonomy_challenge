"""Control-panel backend (runs on the laptop).

    browser --WebSocket (localhost, never leaves the laptop)--> backend --UDP--> rover

- Every UDP packet carries the FULL operator state (see protocol.py). Lost packets don't
  matter: the next one, a few ms later, is complete again. No ACKs, no retransmission.
- Packets go out at a fixed rate (--rate) AND immediately whenever the state changes,
  so a key press reaches the rover without waiting for the next tick.
- If the browser goes quiet for --ws-timeout seconds (tab closed / frozen), motion is
  zeroed (brake on) but packets keep flowing so the rover stays stopped and linked.
- Rover status packets come back on the same socket; the round-trip time and link state
  are forwarded to the browser for the status dot.

Run:  python backend.py --rover-ip 192.168.0.102
"""

import argparse
import asyncio
import collections
import json
import logging
import socket
import threading
import time

import websockets

import protocol as proto

log = logging.getLogger("backend")


class Bridge:
    def __init__(self, rover_ip, rover_port, rate_hz, ws_timeout, link_timeout, dscp):
        self.rover = (rover_ip, rover_port)
        self.period = 1.0 / rate_hz
        self.ws_timeout = ws_timeout
        self.link_timeout = link_timeout

        self.lock = threading.Lock()
        self.state = dict(drive_x=0.0, drive_z=0.0, shoulder=0.0, wrist=0.0,
                          brake=True, paused=False, tool_id=0, tool_seq=0, camera=255)
        self.state_time = 0.0          # last browser message (monotonic)
        self.browser_was_live = False
        # start from the ms clock so a restarted backend is always "newer" to the rover
        self.seq = int(time.time() * 1000) & 0xFFFFFFFF
        self.sent_times = collections.OrderedDict()   # seq -> monotonic send time

        self.status = None             # last decoded rover status
        self.status_time = 0.0
        self.rtt_ms = None

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", 0))
        if dscp:
            try:
                self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, (dscp & 0x3F) << 2)
            except OSError:
                pass  # Windows ignores IP_TOS unless a QoS policy allows it
        self.sock.settimeout(0.2)
        self.running = True

    # ------------------------------------------------------------ browser input
    def update_from_browser(self, msg):
        def num(v):
            try:
                v = float(v)
            except (TypeError, ValueError):
                return 0.0
            return max(-1.0, min(1.0, v)) if v == v else 0.0

        drive = msg.get("drive") or {}
        arm = msg.get("arm") or {}
        tool = msg.get("tool") or {}
        with self.lock:
            self.state.update(
                drive_x=num(drive.get("x")) * 100,
                drive_z=num(drive.get("z")) * 100,
                shoulder=num(arm.get("shoulder")) * 100,
                wrist=num(arm.get("wrist")) * 100,
                brake=bool(msg.get("brake")),
                paused=bool(msg.get("paused")),
                camera=msg.get("camera") if msg.get("camera") in (0, 45, 90, 135, 180) else 255,
                tool_id=proto.TOOL_IDS.get(tool.get("name"), 0),
                tool_seq=int(tool.get("seq") or 0) & 0xFF,
            )
            self.state_time = time.monotonic()
        self.send()  # change goes out right now

    # ------------------------------------------------------------ UDP out
    def send(self):
        now = time.monotonic()
        with self.lock:
            s = dict(self.state)
            live = now - self.state_time <= self.ws_timeout
            if not live:
                s.update(drive_x=0, drive_z=0, shoulder=0, wrist=0, brake=True, camera=255)
            if live != self.browser_was_live:
                log.info("browser %s", "connected - forwarding input" if live
                         else "quiet - motion zeroed")
                self.browser_was_live = live
            self.seq = (self.seq + 1) & 0xFFFFFFFF
            seq = self.seq
            self.sent_times[seq] = now
            while len(self.sent_times) > 500:
                self.sent_times.popitem(last=False)
        data = proto.pack_control(seq, s["drive_x"], s["drive_z"], s["shoulder"], s["wrist"],
                                  s["brake"], s["paused"], s["tool_id"], s["tool_seq"], s["camera"])
        try:
            self.sock.sendto(data, self.rover)
        except OSError as e:
            log.debug("send failed: %s", e)

    def sender_loop(self):
        """Fixed-rate sender in its own thread (time.sleep is far more precise than
        asyncio timers on Windows)."""
        next_t = time.monotonic()
        while self.running:
            self.send()
            next_t += self.period
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.monotonic()   # fell behind: don't burst

    # ------------------------------------------------------------ UDP in
    def receiver_loop(self):
        while self.running:
            try:
                data, addr = self.sock.recvfrom(64)
            except socket.timeout:
                continue
            except (ConnectionResetError, OSError):
                # Windows reports ICMP "port unreachable" (rover not running) this way
                time.sleep(0.05)
                continue
            st = proto.unpack_status(data)
            if st is None or addr[0] != self.rover[0]:
                continue
            now = time.monotonic()
            with self.lock:
                sent = self.sent_times.get(st["last_seq"])
                if sent is not None:
                    self.rtt_ms = max(0.0, (now - sent) * 1000.0 - st["hold_ms"])
                was_up = self.status is not None and now - self.status_time <= self.link_timeout
                self.status = st
                self.status_time = now
            if not was_up:
                log.info("rover link UP")

    # ------------------------------------------------------------ status for the UI
    def status_message(self):
        now = time.monotonic()
        with self.lock:
            st = self.status
            age = now - self.status_time if st else None
            up = st is not None and age <= self.link_timeout
            return {
                "type": "status",
                "rover": {
                    "link": up,
                    "age_ms": None if age is None else round(age * 1000),
                    "rtt_ms": round(self.rtt_ms, 1) if up and self.rtt_ms is not None else None,
                    "paused": bool(st and st["paused"]),
                    "arm_busy": bool(st and st["arm_busy"]),
                    "arm_mode": st["arm_mode"] if st else None,
                },
            }


async def main_async(args):
    bridge = Bridge(args.rover_ip, args.rover_port, args.rate, args.ws_timeout,
                    args.link_timeout, args.dscp)
    threading.Thread(target=bridge.sender_loop, daemon=True).start()
    threading.Thread(target=bridge.receiver_loop, daemon=True).start()
    clients = set()

    async def handler(ws):
        clients.add(ws)
        log.info("browser socket opened (%d open)", len(clients))
        try:
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                except ValueError:
                    continue
                if isinstance(msg, dict) and msg.get("type") == "state":
                    bridge.update_from_browser(msg)
        except websockets.ConnectionClosed:
            pass
        finally:
            clients.discard(ws)
            log.info("browser socket closed (%d open)", len(clients))

    async def status_task():
        rover_was_up = False
        while True:
            msg = bridge.status_message()
            up = msg["rover"]["link"]
            if rover_was_up and not up:
                log.warning("rover link LOST")
            rover_was_up = up
            if clients:
                data = json.dumps(msg)
                await asyncio.gather(*(c.send(data) for c in list(clients)),
                                     return_exceptions=True)
            await asyncio.sleep(0.1)

    async with websockets.serve(handler, args.ws_host, args.ws_port, max_size=4096):
        log.info("WebSocket ws://%s:%d  ->  UDP %s:%d at %.0f Hz",
                 args.ws_host, args.ws_port, args.rover_ip, args.rover_port, args.rate)
        await status_task()


def main():
    ap = argparse.ArgumentParser(description="Rover control-panel backend (WebSocket -> UDP)")
    ap.add_argument("--rover-ip", required=True, help="rover IP address")
    ap.add_argument("--rover-port", type=int, default=9100)
    ap.add_argument("--ws-host", default="127.0.0.1", help="keep on localhost")
    ap.add_argument("--ws-port", type=int, default=8765)
    ap.add_argument("--rate", type=float, default=50.0, help="UDP packets per second")
    ap.add_argument("--ws-timeout", type=float, default=0.5,
                    help="browser silent this long -> motion zeroed")
    ap.add_argument("--link-timeout", type=float, default=0.5,
                    help="no rover status this long -> link shown as down")
    ap.add_argument("--dscp", type=int, default=46, help="DSCP priority (0 = off)")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s", datefmt="%H:%M:%S")
    try:
        asyncio.run(main_async(args))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
