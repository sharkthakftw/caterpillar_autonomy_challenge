"""Wire format between the laptop backend and the rover (UDP, little-endian).

KEEP IN SYNC: identical copy in rover_ws/src/rover_teleop/rover_teleop/protocol.py

Control packet  laptop -> rover   (sent at a fixed rate, every packet is the FULL state)
    magic     2s   b"RC"
    version   B    2
    seq       I    increases by 1 per packet (wraps at 2^32)
    drive_x   b    -100..100   forward(+) / back(-)
    drive_z   b    -100..100   turn left(+) / right(-)
    shoulder  b    -100..100   up(+) / down(-)
    wrist     b    -100..100   up(+) / down(-)
    buttons   B    bit0 brake (held), bit1 paused (latched)
    tool_id   B    0 none, 1 dig, 2 dump, 3 neutral
    tool_seq  B    increments on every tool button press (rover acts when it changes)
    camera    B    target degrees: 0, 45, 90, 135, 180; 255 = hold
    = 15 bytes

Status packet  rover -> laptop  (sent at ~10 Hz to the address control packets come from)
    magic     2s   b"RS"
    version   B    2
    last_seq  I    newest control seq applied (lets the laptop measure round-trip time)
    flags     B    bit0 paused, bit1 arm sequence running
    arm_mode  B    rover_interfaces/ArmStatus mode (255 = unknown)
    hold_ms   H    ms between receiving last_seq and sending this status
                   (laptop RTT = now - send_time(last_seq) - hold_ms)
    = 11 bytes
"""

import struct

VERSION = 2

CONTROL_MAGIC = b"RC"
CONTROL_FMT = "<2sBIbbbbBBBB"
CONTROL_SIZE = struct.calcsize(CONTROL_FMT)

STATUS_MAGIC = b"RS"
STATUS_FMT = "<2sBIBBH"
STATUS_SIZE = struct.calcsize(STATUS_FMT)

BTN_BRAKE = 0x01
BTN_PAUSED = 0x02

ST_PAUSED = 0x01
ST_ARM_BUSY = 0x02

TOOLS = {0: "", 1: "dig", 2: "dump", 3: "neutral"}
TOOL_IDS = {name: i for i, name in TOOLS.items() if name}

ARM_MODE_UNKNOWN = 255


def _i8(v):
    return max(-100, min(100, int(round(v))))


def pack_control(seq, drive_x, drive_z, shoulder, wrist, brake, paused, tool_id, tool_seq, camera=255):
    buttons = (BTN_BRAKE if brake else 0) | (BTN_PAUSED if paused else 0)
    return struct.pack(CONTROL_FMT, CONTROL_MAGIC, VERSION, seq & 0xFFFFFFFF,
                       _i8(drive_x), _i8(drive_z), _i8(shoulder), _i8(wrist),
                       buttons, tool_id & 0xFF, tool_seq & 0xFF, int(camera) if camera in (0, 45, 90, 135, 180) else 255)


def unpack_control(data):
    """Returns a dict, or None if the packet is not a valid control packet."""
    if len(data) != CONTROL_SIZE:
        return None
    magic, ver, seq, dx, dz, sh, wr, buttons, tool_id, tool_seq, camera = struct.unpack(CONTROL_FMT, data)
    if magic != CONTROL_MAGIC or ver != VERSION:
        return None
    return {
        "seq": seq,
        "drive_x": max(-100, min(100, dx)) / 100.0,
        "drive_z": max(-100, min(100, dz)) / 100.0,
        "shoulder": max(-100, min(100, sh)) / 100.0,
        "wrist": max(-100, min(100, wr)) / 100.0,
        "brake": bool(buttons & BTN_BRAKE),
        "paused": bool(buttons & BTN_PAUSED),
        "tool": TOOLS.get(tool_id, ""),
        "tool_seq": tool_seq,
        "camera": camera if camera in (0, 45, 90, 135, 180) else None,
    }


def pack_status(last_seq, paused, arm_busy, arm_mode, hold_ms=0):
    flags = (ST_PAUSED if paused else 0) | (ST_ARM_BUSY if arm_busy else 0)
    return struct.pack(STATUS_FMT, STATUS_MAGIC, VERSION, last_seq & 0xFFFFFFFF, flags,
                       arm_mode & 0xFF, max(0, min(65535, int(hold_ms))))


def unpack_status(data):
    if len(data) != STATUS_SIZE:
        return None
    magic, ver, last_seq, flags, arm_mode, hold_ms = struct.unpack(STATUS_FMT, data)
    if magic != STATUS_MAGIC or ver != VERSION:
        return None
    return {"last_seq": last_seq, "paused": bool(flags & ST_PAUSED),
            "arm_busy": bool(flags & ST_ARM_BUSY), "arm_mode": arm_mode, "hold_ms": hold_ms}


def seq_newer(seq, last):
    """True if seq is after last, allowing for 32-bit wrap-around."""
    diff = (seq - last) & 0xFFFFFFFF
    return 0 < diff < 0x80000000
