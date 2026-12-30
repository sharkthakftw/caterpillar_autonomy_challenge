# rover_ws: rover control stack (ROS 2, Python)

```
laptop backend ──UDP 9100──► teleop_bridge ──/cmd_vel──► drive_controller ──/drive/command──┐
 (full state, 50 Hz,           │  watchdog,                (mixer, ramp, ESC µs)          │
  no ACKs)                     │  seq check                                               ▼
                               ├──/arm/jog──────────────► arm_controller ──/arm/joint_commands──► hardware_interface ──I2C──► PCA9685
                               └──services (on edges)──►  (n joints, jog,                         (channels, limits,
                                   run_sequence / stop      sequences)                             arming, timeouts)
```

| Package | Node | Job |
|---|---|---|
| `rover_interfaces` | – | messages/services: `DriveCommand`, `ArmJog`, `ArmStatus`, `RunSequence`, `MoveJoints` |
| `rover_teleop` | `teleop_bridge` | the only network-facing node. UDP → topics, link watchdog, status back to laptop |
| `drive_controller` | `drive_controller` | `/cmd_vel` → differential mix → accel/decel ramp → left/right ESC µs |
| `arm_controller` | `arm_controller` | n-joint arm: jog (hold-to-move) + smooth sequences from YAML |
| `rover_hardware` | `hardware_interface` | the only node touching the PCA9685: channels, re-validation, ESC arming, timeouts |
| `rover_bringup` | – | `rover.launch.py` + the four YAML files you edit |

`drive_controller` and `arm_controller` know nothing about channels. Only `hardware_interface.yaml` does.

## 1. Install (on the Radxa)

ROS 2 Humble or Jazzy must already be installed. Then:

```bash
sudo apt install python3-smbus2 i2c-tools        # or: pip install smbus2
sudo usermod -aG i2c $USER                       # log out/in afterwards
i2cdetect -y 1                                   # PCA9685 should show at 40 (try other buses: i2cdetect -l)
```

## 2. Build

```bash
cd ~ && unzip rover_ws.zip                       # gives ~/rover_ws/src/...
cd ~/rover_ws
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install
source install/setup.bash                        # add to ~/.bashrc
```

`--symlink-install` means YAML edits under `src/rover_bringup/config/` apply on the next launch with no rebuild.

## 3. Run

Lift the wheels off the ground for the first runs, and set `max_output` low in `drive_controller.yaml`.

```bash
ros2 launch rover_bringup rover.launch.py dry_run:=true   # no I2C: logs pulse widths once a second
ros2 launch rover_bringup rover.launch.py                 # real hardware
```

On the laptop, run `backend.py --rover-ip <RADXA_IP>` and open the control panel. The status dot goes green and shows the round-trip time.

## 4. Configure (`src/rover_bringup/config/`)

| File | What's in it |
|---|---|
| `teleop.yaml` | UDP port, watchdog time, which joints the arrow keys jog, button → sequence names |
| `drive_controller.yaml` | ESC min/center/max µs, speed cap, deadband, accel/decel ramps, turn gain |
| `arm_controller.yaml` | `num_joints`, names, limits, init pose, jog speed, **sequences** |
| `hardware_interface.yaml` | I2C bus/address, FL/FR/BL/BR channels + invert, joint channels, servo pulse range, hard limits |

Sequences (in `arm_controller.yaml`):

```yaml
sequences:
  dig:
    step_1:
      shoulder: 70.0        # joint left out of a step = holds where it is
      wrist: 0.0
      duration: 2.0         # optional <joint>_duration overrides per joint
      delay: 1.0            # hold after arriving
```

Add a joint: bump `num_joints`, add its name and an entry in every per-joint list, in **both**
`arm_controller.yaml` and `hardware_interface.yaml` (plus its channel). The nodes refuse to start
if list lengths don't match, channels collide, or limits are invalid.

## 5. Handy commands

```bash
ros2 topic echo /arm/status
ros2 topic echo /drive/command
ros2 service call /arm_controller/run_sequence rover_interfaces/srv/RunSequence "{name: dig}"
ros2 service call /arm_controller/move_to rover_interfaces/srv/MoveJoints "{names: [shoulder], angles: [120.0], duration: 2.0}"
ros2 service call /arm_controller/stop std_srvs/srv/Trigger
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"   # drive without the laptop
```

## 6. Safety notes

- **Watchdogs at three layers:** teleop (no UDP for 250 ms → zero drive/jog, arm stop), drive_controller
  (no `/cmd_vel` for 300 ms → stop), and hardware_interface (no `/drive/command` for 300 ms → ESCs to center).
- ESCs are held at center for `esc.arm_time_s` after start so they arm.
- A servo channel stays **off** until the arm controller sends its first angle (no jump to a made-up pose).
  Hobby servos have no position feedback, so the very first command still moves the arm at the
  servo's own speed. That's why `init_deg` should be a safe pose close to where the arm rests.
- **The PCA9685 keeps outputting its last pulses if the process is killed hard** (`kill -9`, crash,
  power loss of the SBC only). A clean Ctrl+C sets ESCs to center first. For a hardware-level guarantee,
  wire the PCA9685 **OE** pin to a GPIO (or an e-stop) so outputs can be cut independently.
- Many car ESCs need a "brake, then reverse" double-tap to reverse. Set them to a direct
  forward/reverse (crawler) mode, or the drive will hesitate when reversing.

## Notes

- `rover_hardware` is named that way because `hardware_interface` is already a ros2_control package.
- This `arm_controller` (Python) replaces the old Airawat C++ one. Don't put both in the same workspace.
- `protocol.py` in `rover_teleop` must stay identical to the laptop's `backend/protocol.py`.

### Camera pan (PCA9685 channel 2)

The camera starts centered at servo angle 90°. Press **Q / Cam Left** or
**E / Cam Right** once per 45° step; **C / Center** returns to center.
The five servo targets are 0°, 45°, 90°, 135°, 180° (−90° to +90° relative
to center). Holding a key does not repeat steps. The display shows the commanded
target, not measured position. Pause blocks camera inputs; link loss holds position.
A page reload sends a center target when the backend connects; left/right controls are immediately available.

Camera commands use `/camera/joint_commands` independently of arm sequences.
The third entry in each `joints` array in `hardware_interface.yaml` configures
the camera; set the third `invert` entry to `true` if left/right is reversed by
the mounting. Pulse endpoints default to 500–2500 µs for 0–180°; adjust them
to the servo's supported range.

This uses UDP protocol version 2: deploy both the laptop backend/frontend and
rover changes together. Rebuild the rover workspace with `colcon build --symlink-install`,
source `install/setup.bash`, and restart the rover launch and laptop backend.
