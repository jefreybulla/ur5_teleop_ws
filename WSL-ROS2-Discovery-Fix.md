# Fix: RViz shows no arm under WSL mirrored networking

**Status:** proposed, not yet applied or tested. The diagnosis below is confirmed; the fix is the next thing to try.

## Symptom

```bash
ros2 launch ur5_kinematics resolved_rates_demo.launch.py
```

RViz opens, but the arm is not drawn and the Displays panel shows:

```
Global Status: Warn
Fixed Frame: No tf data. Actual error: Frame [base_link] does not exist
```

Related symptoms on the same machine:

- In a second terminal, `ros2 node list` and `ros2 daemon stop` print nothing and never return.
- `ros2 node list --no-daemon` returns, but sometimes omits nodes that are running (for example `ur5_joint_state_idle`).

## Diagnosis

The launch file and the `ur5_kinematics` code are not at fault. All three launched processes start and stay running (`robot_state_publisher`, `joint_state_idle`, `rviz2`). The problem is that these ROS nodes, all on the same laptop, do not reliably discover each other. RViz never connects to `robot_state_publisher`, so it never receives TF and cannot place `base_link`.

Confirmed with this sequence:

1. Launch as usual. The arm is missing.
2. In another terminal, run `ros2 node list --no-daemon` once or twice.
3. The arm appears in RViz.

Starting a new node (which is what `--no-daemon` does) makes every node exchange discovery messages again, which unsticks the connection between RViz and `robot_state_publisher`.

## Root cause

The laptop runs Ubuntu in WSL 2 with `networkingMode=mirrored` in the Windows `.wslconfig`. Mirrored mode is required for the UR5 connection (see [UR5-Laptop-Setup_Windows_OS.md](UR5-Laptop-Setup_Windows_OS.md)), but it adds unusual network interfaces inside WSL, such as an extra `10.255.255.254` address on loopback and a `loopback0` interface.

ROS 2 Jazzy's default communication layer, Fast DDS, advertises every interface address to the other nodes. Some of these addresses do not work under mirrored mode, so discovery between local nodes succeeds only some of the time.

The same networking mode explains the `ros2 daemon` hang. In mirrored mode a TCP connection to an unused localhost port times out instead of being refused. The `ros2` command line tool checks for its daemon on `127.0.0.1:11511`, expects a quick refusal when no daemon is running, and instead waits forever.

## Proposed fix

Restrict Fast DDS to shared memory and the `127.0.0.1` loopback address, so it ignores the interfaces that mirrored mode adds.

### 1. Create the Fast DDS profile

Save as `~/fastdds_localhost.xml`:

```xml
<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>udp_lo</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList>
    </transport_descriptor>
    <transport_descriptor>
      <transport_id>shm</transport_id>
      <type>SHM</type>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="localhost_only" is_default_profile="true">
    <rtps>
      <userTransports>
        <transport_id>udp_lo</transport_id>
        <transport_id>shm</transport_id>
      </userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
```

### 2. Point ROS at it

In `~/.bashrc`, after `source /opt/ros/jazzy/setup.bash`:

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds_localhost.xml
```

The `ROS_AUTOMATIC_DISCOVERY_RANGE` line is already present. Only the second line is new.

### 3. Verify

Open a **new** terminal so `.bashrc` is re-read, then:

```bash
source ~/robotics-ros/ur5_teleop_ws/install/setup.bash
ros2 launch ur5_kinematics resolved_rates_demo.launch.py
```

The fix works if the arm appears in RViz **without** running any other ROS command alongside it. To double-check, in a second new terminal:

```bash
ros2 node list --no-daemon                    # robot_state_publisher, rviz, ur5_joint_state_idle
ros2 topic echo /tf_static --once --no-daemon # base_link transforms
```

Every terminal that runs ROS nodes must use the same settings. Putting them in `.bashrc` takes care of that.

## Effect on the real UR5

None. `ur_robot_driver` talks to the robot over ordinary TCP connections, not ROS/DDS discovery:

- The laptop connects to the robot at `192.168.1.11:30004` for joint feedback.
- The robot connects back to the laptop on ports `50001` to `50004` for External Control.

The Meta Quest connects through a WebSocket, which is also unaffected. Nothing in the UR5 setup changes: `networkingMode=mirrored`, the Hyper-V firewall rule, `robot_ip`, `reverse_ip`, and the calibration file all stay as they are.

**Limitation:** ROS nodes on a different computer (for example, a second PC on the lab network subscribing to these topics) will not be able to discover this laptop's nodes. If that is ever needed, comment out both `export` lines above.

## Working with the ros2 daemon hang

This fix targets discovery between nodes. It may not stop the `ros2` command line tool from hanging. Until that is confirmed, add `--no-daemon` to inspection commands:

```bash
ros2 node list --no-daemon
ros2 topic list --no-daemon
ros2 topic echo <topic> --no-daemon
```

`ros2 launch`, `ros2 run`, and the nodes themselves do not use the daemon.

## Undo

1. Remove the `FASTRTPS_DEFAULT_PROFILES_FILE` line (and, if desired, the `ROS_AUTOMATIC_DISCOVERY_RANGE` line) from `~/.bashrc`.
2. Delete `~/fastdds_localhost.xml`.
3. Open a new terminal.

## Fallback if the fix does not work

Switch ROS from Fast DDS to Cyclone DDS, which is generally more tolerant of unusual network setups:

```bash
sudo apt install ros-jazzy-rmw-cyclonedds-cpp
```

Then in `~/.bashrc`:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

Every node, including `ur_robot_driver`, must run with the same `RMW_IMPLEMENTATION`.
