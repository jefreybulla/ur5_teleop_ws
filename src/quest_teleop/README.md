# quest_teleop — Meta Quest 3 controller → ROS 2 → UR5

Streams the 6-DoF pose (position + orientation) and buttons of a Meta Quest 3
Touch controller into ROS 2, and teleoperates the UR5 with our own
resolved-rates IK from `ur5_kinematics`.

**No Unity, no APK.** The Quest side is a WebXR page served by the bridge
node and opened in the Quest Browser. The same page runs on a desktop with
Meta's **Immersive Web Emulator**, so everything can be tested without the
headset.

```
Quest 3 Browser (WebXR page) --WebSocket JSON @72 Hz--> quest_bridge --> /quest/right/pose, /joy, TF
                                                                          |
                                         quest_teleop (clutch + resolved rates) --> /joint_states (sim)
                                                                                 --> forward_position_controller (robot)
```

## Topics

| Topic | Type | Notes |
|---|---|---|
| `/quest/<hand>/pose` | `geometry_msgs/PoseStamped` | grip pose, frame `quest_world` |
| `/quest/<hand>/twist` | `geometry_msgs/TwistStamped` | if the runtime reports velocities |
| `/quest/<hand>/joy` | `sensor_msgs/Joy` | axes `[thumb_x, thumb_y, trigger, squeeze]`, buttons `[trigger, squeeze, thumbstick, A/X, B/Y]` |
| `/quest/head/pose` | `geometry_msgs/PoseStamped` | headset pose |
| `/quest/rtt_ms` | `std_msgs/Float32` | page ↔ bridge round-trip time |
| `/quest_teleop/goal_pose` | `geometry_msgs/PoseStamped` | IK goal, frame `base_link` |
| `/quest_teleop/metrics` | `std_msgs/Float64MultiArray` | `[pos error m, rot error rad, manipulability]` |
| TF | | `quest_world → quest_right_grip`, `quest_world → quest_head` |

`quest_world` follows REP-103: x forward (the direction the headset faced when
the session started), y left, z up, origin on the floor (`local-floor`).
WebXR's own axes (x right, y up, z back) are converted in `frames.py`.

## Build

Dependencies: ROS 2 Jazzy, `python3-aiohttp` (`rosdep install --from-paths src --ignore-src -y`,
or `sudo apt install python3-aiohttp`).

**Using a Python venv instead of apt** (what we did in the lab): create one shared venv that
can still see ROS, install aiohttp there, and run colcon *through the venv's Python*.
Plain `colcon` has a `/usr/bin/python3` shebang, so it ignores an active venv; both the test
runner and the generated node scripts would then miss aiohttp.

```bash
# once
/usr/bin/python3 -m venv --system-site-packages ~/.venvs/ros2-jazzy
~/.venvs/ros2-jazzy/bin/pip install aiohttp

# every new terminal (order matters)
source /opt/ros/jazzy/setup.bash                 # usually already in ~/.bashrc
source ~/.venvs/ros2-jazzy/bin/activate
cd ~/Workspaces/ur5_teleop_ws                    # workspace root
python3 -m colcon build --symlink-install        # NOT plain `colcon build`
source install/setup.bash
ros2 pkg executables quest_teleop                # fake_quest, pose_server, quest_bridge, quest_teleop
```

With apt-installed aiohttp the usual `colcon build --symlink-install` is enough.
Do not use a venv that was created without `--system-site-packages` (it cannot import `rclpy`).

## 1. Test with no headset at all (fake_quest)

```bash
# Terminal 1: UR5 in RViz + bridge + teleop
ros2 launch quest_teleop quest_teleop_sim.launch.py
# Terminal 2: synthetic controller (circle, squeeze held, released 1 s every 6 s)
ros2 run quest_teleop fake_quest
```

The UR5 in RViz follows the synthetic controller: the tool traces a 10 cm circle and pauses
for about 1 s every 6 s while the squeeze is released. The bridge log reports
`72.0 Hz from Quest, 0 seq gaps, bad msgs total 0` and the teleop node logs
`Clutch released` / `Clutch engaged`. Optional: in RViz add a **Pose** display on
`/quest_teleop/goal_pose` (Add > By topic) and a **TF** display to see the target.

Quick numeric check (second terminal, env sourced): `ros2 topic hz /quest/right/pose` is about
72 Hz, `/joint_states` is published by `quest_teleop` at 50 Hz, and `/quest_teleop/metrics`
(`[pos error m, rot error rad, manipulability]`) shows a position error of about 0.006-0.007 m
while the clutch is held.

## 2. Test the real page with the emulator (no headset)

Tested with **Immersive Web Emulator v2.0** (Meta) in Chrome. Stop `fake_quest` first; the
emulator takes its place.

1. Install **Immersive Web Emulator** from the Chrome Web Store and pin it to the toolbar.
2. `ros2 launch quest_teleop quest_teleop_sim.launch.py`
3. Open `http://localhost:8080/`. Click the extension button so its popup says
   **"Emulating WebXR on this site"** (v2 enables emulation per site). In DevTools (F12) >
   **WebXR** tab set **Device = MetaQuest3**, **Input Mode = Controller**, then reload the page.
   The page's WebXR line must read `immersive-ar: yes, immersive-vr: yes`; the
   **Start VR** button is greyed out until then.
   (The popup's "AI Agent / MCP" section is optional and not needed.)
4. Click **Start VR**. A floating overlay shows **Controller [L]** and **Controller [R]** panels.
5. On **Controller [R]** set **Grip = 1.00** and click the **pin** icon next to it to latch it
   (the page turns **green**: clutch engaged). Squeezing alone does not move the arm.
6. Change the right controller's **Pos** X / Y / Z, or drag the 3D gizmo. The arm in RViz follows
   the *relative* motion. To clutch (reposition without moving the arm), set Grip back to 0 (or
   unpin it), move the controller, then latch the grip again.
7. Check: `ros2 topic hz /quest/right/pose` (about 60-72 Hz) and `ros2 topic echo /quest/right/pose --field pose.position`.

Axes: controller -Z (forward) becomes ROS +x, controller +X (right) becomes ROS -y, +Y is up.
`http://localhost` counts as a secure context, so no certificate is needed here.

Emulator quirks worth knowing (all checked against the topics):
- The **Rot** fields are in **radians** (use 0.52 for about 30 degrees, 1.57 for 90). Rot X / Y / Z rotate about
  the WebXR axes: right (pitch), up (yaw), back (roll).
- **Pos** is relative to the headset, so Pos (0, 0, 0) shows up on `/quest/right/pose` at about
  (-0.05, 0, 1.58) m (head height plus the grip offset). Only differences matter for teleop.
- Rotating a controller also moves its grip point by a few cm (the grip is about 5 cm from the rotation pivot).
  A real wrist does the same.
- Tested with `scale`, `operator_yaw_deg`, `hand:=left`, AR mode, the workspace limits (reach 0.80 m from the
  shoulder, floor 0.05 m, 0.15 m cylinder around the base axis) and the stale-data failsafe (clutch opens about
  0.25 s after the data stops).

## 3. Real Quest 3 in the lab

WebXR only runs on `https://` or `localhost`. Two options:

**A. USB + adb reverse (recommended; works on locked-down university Wi-Fi)**
Requires Developer Mode on the headset (Meta Horizon app) and `adb`.

```bash
adb devices                      # accept the USB-debugging prompt in the headset
adb reverse tcp:8080 tcp:8080
ros2 launch quest_teleop quest_teleop_sim.launch.py
```
In the Quest Browser open `http://localhost:8080/` → **Start AR (passthrough)**.

*Windows laptop with ROS in WSL 2:*

1. **Two shells.** The headset's USB belongs to Windows: run `adb devices` and
   `adb reverse tcp:8080 tcp:8080` in **PowerShell**, and `ros2 launch` in **WSL**.
2. **Mirrored networking required.** `adb reverse` forwards the Quest's `localhost:8080` to
   *Windows* `localhost:8080`, which reaches the bridge in WSL (it listens on `0.0.0.0`) only with
   `networkingMode=mirrored` in `.wslconfig`. This is already part of
   [UR5-Laptop-Setup_Windows_OS.md](../../UR5-Laptop-Setup_Windows_OS.md).
3. **Check from Windows before putting the headset on.** Open `http://localhost:8080/` in a Windows
   browser: **WebSocket connected** means the WSL → Windows link works.
   `immersive-ar: no, immersive-vr: no` is expected on a desktop; it turns to `yes` only in the Quest Browser.
4. **The forward is lost** when the cable is unplugged or the headset sleeps. Check with
   `adb reverse --list` (should show `tcp:8080 tcp:8080`) and re-run `adb reverse` if it is empty.

**B. Wi-Fi + self-signed HTTPS** (laptop and Quest on the same network, client-to-client allowed)

```bash
openssl req -x509 -newkey rsa:2048 -nodes -days 365 \
  -keyout ~/quest_key.pem -out ~/quest_cert.pem -subj "/CN=ur5-teleop"
ros2 launch quest_teleop quest_teleop_sim.launch.py port:=8443 \
  certfile:=$HOME/quest_cert.pem keyfile:=$HOME/quest_key.pem
```
In the Quest Browser open `https://<laptop-ip>:8443/`, accept the certificate warning.

**In the headset:** hold **squeeze** on the controller the node uses (`hand:=right` by default)
to move the arm (view tints green for either controller; add `?hand=left` / `?hand=right` to the page URL
to tint for one hand only). Start the session with the squeeze released: the arm is live as soon as it is held.
Release to freeze and re-grip to reposition your hand
(clutching). A red tint means the WebSocket dropped and the robot will not move.
By default (`operator_yaw_deg:=0`) controller +x/+y/+z move the tool along UR `base` +x/+y/+z,
where controller +x is the direction the headset faced when the session started. Start the session
facing `base` +x, or if "forward" feels rotated, relaunch with `operator_yaw_deg:=90` (or 180, -90).
`operator_yaw_deg:=180` reproduces the old `base_link`-aligned mapping.

### Orientation lock (position-only teleop)

Press **A** (right hand) / **X** (left hand) to toggle the orientation lock. When it switches on, the
node captures the current tool orientation `R_d = R(q)` and holds it: the controller only drives the
tool *position*, and rotating your hand does nothing. The resolved-rates step is unchanged; it simply
receives `R_d` as the goal orientation every tick, so its orientation feedback pulls any drift back to
the captured orientation. Design notes: [ur5_orientation_lock.md](../ur5_kinematics/ur5_kinematics/ur5_orientation_lock.md).

- The lock survives clutch release / re-grip until you press A/X again (unlike
  `enable_orientation:=false`, which re-captures the orientation at every grip).
- Toggling while the squeeze is held re-anchors the relative mapping at the last goal, so the target
  does not jump; after unlocking, controller rotations apply relative to the locked orientation.
- **Mode label in the headset.** A label floats just above your line of sight:
  blue **STANDARD** (position + orientation), amber **ORIENTATION LOCKED** with a padlock
  (translation only), purple **POSITION LOCKED** with a padlock (rotation only, see below), or grey
  **NO TELEOP** while no teleop node is running. A green rim means
  the clutch is engaged. The 2D page shows the same in its *Teleop mode* row. The bridge reads
  `/quest_teleop/mode` and pushes the mode to the page; the bridge log prints
  `[page] mode label ready` when a session starts (or `mode label disabled: ...` if the headset
  browser cannot draw it, in which case streaming carries on without the label).
- Without the headset (e.g. with `fake_quest`):
  `ros2 topic pub --once /quest_teleop/set_orientation_lock std_msgs/msg/Bool "{data: true}"`
- State (latched): `ros2 topic echo /quest_teleop/orientation_lock_state`
- `/quest_teleop/metrics` = `[pos err m, orient err rad, manipulability, orientation lock on (1/0),
  tool-z pointing err rad, position lock on (1/0)]`
- Launch args: `orientation_lock_button:=3` (Joy index, `-1` disables the button),
  `orientation_lock_on_start:=true` to start locked.

### Position lock (mode 3, orientation-only teleop)

Press **B** (right hand) / **Y** (left hand) to toggle the position lock. When it switches on, the
node captures the current tool position `p_d = p(q)` and holds it: the controller only drives the
tool *orientation*, so the tool rotates in place about the flange, and moving your hand does nothing.
As with the orientation lock, the resolved-rates step is unchanged; it receives `p_d` as the goal
position every tick and its position feedback pulls any drift back. Design notes:
[ur5_position_lock.md](../ur5_kinematics/ur5_kinematics/ur5_position_lock.md).

- The two locks are mutually exclusive: B/Y while orientation-locked switches straight to the
  position lock, and A/X while position-locked switches to the orientation lock.
- The lock survives clutch release / re-grip; toggling while the squeeze is held re-anchors at the
  last goal (no jump); after unlocking, controller translations apply relative to the locked position.
- Needs `enable_orientation:=true`; otherwise the controller drives nothing in this mode.
- Without the headset:
  `ros2 topic pub --once /quest_teleop/set_position_lock std_msgs/msg/Bool "{data: true}"`
- State (latched): `ros2 topic echo /quest_teleop/position_lock_state`, or the mode name
  (`standard | orientation_lock | position_lock`) on `ros2 topic echo /quest_teleop/mode`.
- Launch args: `position_lock_button:=4` (Joy index, `-1` disables the button),
  `position_lock_on_start:=true` to start locked.

## 4. Real UR5 (after the sim test works)

Tested on the lab's CB3 UR5 from the Windows laptop (ROS 2 in WSL 2). The one-time network,
firewall, pendant and calibration setup is in
[UR5-Laptop-Setup_Windows_OS.md](../../UR5-Laptop-Setup_Windows_OS.md). In hardware mode the
teleop node reads the driver's `/joint_states` and streams absolute joint positions to
`/forward_position_controller/commands`.

Start every WSL terminal in the workspace root with the environment sourced (as in **Build**).
Do **not** run `quest_teleop_sim.launch.py` or `joint_state_idle` at the same time: they publish
their own `/joint_states`.

**1. Connect to UR5 via Ethernet clable and start the UR driver (WSL terminal A)**

```bash
ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur5 \
  robot_ip:=192.168.1.11 \
  reverse_ip:=192.168.1.10 \
  kinematics_params_file:="$(realpath ./ur5_calibration.yaml)" \
  launch_rviz:=true
```

**2. Press Play** on the pendant's External Control program (`external_control_test.urp`).
Terminal A prints `Robot connected to reverse interface. Ready to receive control commands.`

**3. Connect the Quest (PowerShell)**: USB cable, then

```powershell
adb devices
adb reverse tcp:8080 tcp:8080
```

**4. Run the bridge (WSL terminal B)**

```bash
ros2 launch quest_teleop quest_bridge.launch.py
```

In the Quest Browser open `http://localhost:8080/`. Do not start the session yet.

**5. Switch to the position controller (WSL terminal C)**

```bash
ros2 control switch_controllers --deactivate scaled_joint_trajectory_controller \
  --activate forward_position_controller
```

If the `ros2` CLI hangs (it can under WSL mirrored networking), use this script instead.
It only switches when the trajectory controller is active and the position controller is
inactive, and prints the final states:

```bash
python3 - <<'PY'
import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController

rclpy.init()
node = rclpy.create_node("select_ur5_position_controller")
old = "scaled_joint_trajectory_controller"
new = "forward_position_controller"

def call(service, name, request):
    client = node.create_client(service, "/controller_manager/" + name)
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError(f"Service unavailable: {name}")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=8)
    if not future.done():
        raise RuntimeError(f"No reply from {name}. Check states before retrying.")
    return future.result()

def states():
    reply = call(ListControllers, "list_controllers", ListControllers.Request())
    return {c.name: c.state for c in reply.controller}

try:
    current = states()
    if current.get(new) == "inactive" and current.get(old) == "active":
        request = SwitchController.Request()
        request.deactivate_controllers = [old]
        request.activate_controllers = [new]
        request.strictness = SwitchController.Request.STRICT
        request.timeout.sec = 5
        print("Switch accepted:", call(SwitchController, "switch_controller", request).ok)
        current = states()
    for name in (old, new):
        print(name, current.get(name, "not loaded"))
    if current.get(new) != "active":
        print("Check the pendant program and driver log. Active controllers:",
              [name for name, state in current.items() if state == "active"])
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
```

Expected: `scaled_joint_trajectory_controller inactive`, `forward_position_controller active`.

**6. Run the teleop (WSL terminal C)**

```bash
ros2 run quest_teleop quest_teleop --ros-args -p mode:=hardware \
  -p scale:=0.3 -p v_max:=0.05 -p w_max:=0.3 -p max_joint_speed:=0.3 \
  -p enable_orientation:=false -p z_min:=0.20
```

These are the conservative first-run values: position only, 5 cm/s, the tool flange kept
20 cm above the base plane (the clamp applies to the flange, not the gripper tip). Raise them
step by step once the arm behaves, for example `enable_orientation:=true`, then
`scale:=0.5 v_max:=0.10 max_joint_speed:=0.5`.
To test the orientation lock, use this instead (see *Orientation lock* in section 3):

```bash
ros2 run quest_teleop quest_teleop --ros-args -p mode:=hardware \
  -p scale:=0.3 -p v_max:=0.05 -p w_max:=0.3 -p max_joint_speed:=0.3 \
  -p z_min:=0.20 -p enable_orientation:=true -p orientation_lock_on_start:=true
```

It starts locked, so the first grip only translates the tool while its orientation is held.
Press **A/X** to unlock: controller rotation then applies, relative to the locked orientation
(no jump). Press A/X again to re-lock at the current orientation. Keep
`enable_orientation:=true` here: with `false` the unlocked mode is position-only too, so
toggling the lock shows almost no difference.

To test the position lock (mode 3), swap the last parameter for `-p position_lock_on_start:=true`.
The first grip then only rotates the tool in place while its flange position is held; keep
`w_max` low, because large rotations about the flange swing the wrist joints a long way. Press
**B/Y** to unlock (translation resumes from the locked position, no jump).

In the headset press **Start AR (passthrough)** with the squeeze released, standing facing UR
`base` +x (see section 3). Hold squeeze to move the arm, release to freeze it.

**7. Stop and hand back to the trajectory controller**

Release the squeeze and stop the teleop node (Ctrl+C in terminal C). Then switch back:

```bash
ros2 control switch_controllers --deactivate forward_position_controller \
  --activate scaled_joint_trajectory_controller
```

(or run the script above with `old` and `new` swapped). Then stop the pendant program.
Switch back before using `joint_goal_smoke_test` or any other trajectory command.
After a protective stop or e-stop: stop the teleop node *before* clearing the stop and pressing
Play again, then restart it so it starts from the measured pose.

Safety built in: squeeze is a dead-man switch; stale Quest data (>0.25 s)
opens the clutch; tool goal clamped to a workspace shell; Cartesian speed
capped by `v_max`/`w_max`; per-joint step capped by `max_joint_speed`.
The pendant speed slider does not limit this controller, so these parameters are the
speed limits. Keep a hand (or a second person's) on the teach-pendant e-stop.

## Tests

```bash
# headless pytest (with the ros2-jazzy venv active; keep the PYTHONPATH from sourcing ROS)
PYTHONPATH=src/quest_teleop:src/ur5_kinematics python3 -m pytest src/quest_teleop/test -v

# full colcon run incl. flake8 / pep257 lint (use the venv's Python, see Build)
python3 -m colcon test --packages-select quest_teleop ur5_kinematics
colcon test-result --verbose
```

39 tests: frame conversion, clutch mapping, workspace clamping, a closed-loop
resolved-rates tracking test, parser tolerance for null/NaN values, an end-to-end
WebSocket test with `fake_quest`, and orientation-lock tests (capture/hold, button edge,
error metrics, closed-loop position tracking with the orientation held, disturbance
rejection, persistence across re-grips and no-jump re-anchoring), the same set for the position
lock plus the mode-switching rule, and the mode label feed
(server pushes the mode to the page while poses keep flowing). `colcon test` on both packages reports 17 tests
(14 here + 3 flake8/pep257/copyright tests of `ur5_kinematics`, of which copyright is skipped).

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `ModuleNotFoundError: No module named 'aiohttp'` in `colcon test` or `ros2 run` | colcon ran with the system Python. Use the venv and `python3 -m colcon build/test`, or install `python3-aiohttp`. |
| Page says `immersive-vr: no`, **Start VR** greyed out | Emulator not enabled for the site. Enable it from the toolbar popup, set the device in DevTools > WebXR, reload. The page re-checks for a few seconds after load. |
| Page streams, but no `/quest/*` topics and the bridge says `No controller data` | Check the bridge log for `rejected pose frame #N: ...`. The node log is also in `~/.ros/log/python3_<pid>_*.log`. (Fixed: the emulator sends null/NaN for some button/axis values.) |
| Grip is 1.00 and the page is green, but the arm does not move | The arm follows controller *motion* while the clutch is engaged. Change the controller `Pos` (or drag the gizmo) with the grip latched. |
| RViz crashes with `/snap/core20/.../libpthread.so.0: undefined symbol __libc_pthread_init` | Snap library conflict when launched from a snap-based shell (e.g. the VS Code terminal). Launch from a normal terminal. |
| `colcon test` for `ur5_kinematics` fails on flake8 / pep257 | Fixed in this branch (style-only commit). |

## Notes

- Speed limits can be set at launch (defaults shown): `ros2 launch quest_teleop quest_teleop_sim.launch.py v_max:=0.25 w_max:=1.0 max_joint_speed:=1.0`. With the defaults the tool orientation lags fast wrist motions (1 rad/s cap); raise `w_max` / `max_joint_speed` in simulation first, and keep them low on the real robot.

- All nodes share one home pose, `HOME_Q` in `ur5_kinematics/home_pose.py`:
  `[0, -90, 90, -90, -90, 0]` deg. It keeps `q5` away from 0, the wrist singularity
  (manipulability ≈ 0; see `test_home_pose_singularity_check`), and the arm does not
  jump when teleop takes over from the idle node.
- Rough reference from the literature: Quest2ROS (Unity app) reports ~82 ms
  Quest→ROS latency at ~72 Hz on a Quest 2.
