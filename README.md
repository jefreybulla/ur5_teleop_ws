# ur5-teleop

Teleoperation for UR5 robotic arm.

## Build workspace

From the workspace root (`ur5_teleop_ws`), source ROS 2 Jazzy, install dependencies, then build:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Run forward kinematics demo:

```bash
ros2 run ur5_kinematics forward_kinematics_demo
```

## Online resolved-rates demo in RViz 2

This implementation uses our own FK and IK algorithm. 

Tested using two terminals: RViz stays open, restart motion by re-running servo.

**Terminal 1** — robot model and RViz (`launch_servo` defaults to `false`). A small **idle** node publishes `HOME_Q` on `/joint_states` so the arm displays in RViz before you start motion:

```bash
ros2 launch ur5_kinematics resolved_rates_demo.launch.py
```

**Terminal 2** — resolved-rates servo. This stops the idle publisher and takes over `/joint_states`:

```bash
ros2 run ur5_kinematics resolved_rates_demo
```

Stop terminal 2 with Ctrl+C and run the same command again to replay without closing RViz.

One-terminal all-in-one (optional):

```bash
ros2 launch ur5_kinematics resolved_rates_demo.launch.py launch_servo:=true
```

To test your own end effector goal:

```bash
ros2 run ur5_kinematics resolved_rates_demo --ros-args \
  -p use_goal_position_param:=true \
  -p goal_position:="[-0.447, -0.191, 0.629]"
```

In RViz, add displays if needed:

- **Path** — topic `/resolved_rates/tool_path`
- **Marker** — topic `/resolved_rates/goal_marker` (green sphere at the IK goal)

<img width="492" height="486" alt="Screenshot 2026-11-14 000921" src="https://github.com/user-attachments/assets/71f88512-1936-4ece-b001-24e67e83facd" />


## Command Joints via UI in Rviz

```bash
ros2 launch ur_description view_ur.launch.py ur_type:=ur5
```

While visualization is open in another terminal window, run the following to obtain the forward kinematics from TF:

```bash
ros2 run tf2_ros tf2_echo base tool0
```

## Meta Quest 3 teleoperation (`quest_teleop`)

WebXR page + ROS 2 bridge that streams the Quest 3 controller 6-DoF pose, and a clutched
teleop node that drives the UR5 with our resolved-rates IK. Testable without the headset
(`fake_quest` or Meta's Immersive Web Emulator). See [`src/quest_teleop/README.md`](src/quest_teleop/README.md).

```bash
ros2 launch quest_teleop quest_teleop_sim.launch.py   # RViz + bridge + teleop
ros2 run quest_teleop fake_quest                      # synthetic controller, no headset
```

## Connect computer to UR5

Follow these [steps](/UR5-Laptop-Setup_Windows_OS.md) to connect a Windows machine using ROS 2 vis WSL

## Troubleshooting
Synthom:
- Rviz does not render arm
- Command such as `ros2 node list` hang. 
the issue may be that the networking configuration needed (e.g networkingMode=mirrored) to connect to real UR5 is causing node communication issues. In this case
- After Rviz launch as usual
- In another temrminal `run ros2 node list --no-daemon`
You may need to use `--no-deamon` argument for other ROS2 commands.  See [this](./WSL-ROS2-Discovery-Fix.md) for possible permanent fix