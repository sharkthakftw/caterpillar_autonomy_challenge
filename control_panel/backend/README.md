# Control-panel backend (laptop)

Bridges the web page to the rover:

```
browser ──WebSocket ws://localhost:8765──► backend.py ──UDP :9100──► rover (teleop_bridge)
        ◄──────── status (link, RTT) ─────            ◄── status ───
```

The WebSocket never leaves the laptop, so there's no TCP over the radio. Only the UDP leg crosses
WiFi, and every packet carries the full control state, so a lost one doesn't matter.

## Setup (once)

```
pip install -r requirements.txt
```

## Run

```
python backend.py --rover-ip 192.168.0.102
```

Then open `frontend/index.html`. The dot in the top-right corner shows:

- grey: backend not running
- red: backend running, but no reply from the rover (rover stack down, wrong IP, firewall)
- green: linked, with the round-trip time and the arm's state

Options: `--rover-port 9100`, `--ws-port 8765`, `--rate 50` (packets/s), `--ws-timeout 0.5`
(browser silent for this long → motion zeroed), `-v` for debug logs.

## Behaviour

- Sends at a fixed 50 Hz **and** immediately on every key change.
- If the page closes or freezes, motion is zeroed within 0.5 s, but packets keep flowing, so the
  rover stays stopped rather than losing its link.
- If the backend itself stops, the rover's watchdog stops everything within 250 ms.

`protocol.py` must stay identical to `rover_ws/src/rover_teleop/rover_teleop/protocol.py`.
