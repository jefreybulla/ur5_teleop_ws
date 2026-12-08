"""First real-robot smoke test: send one small joint move to the UR5 and back.

Uses the driver's default scaled_joint_trajectory_controller (FollowJointTrajectory
action), which interpolates smoothly and obeys the pendant speed slider.

Default: rotate wrist_3 by +0.2 rad over 5 s, then return to the start pose.

    ros2 run ur5_kinematics joint_goal_smoke_test
    ros2 run ur5_kinematics joint_goal_smoke_test --ros-args -p joint:=shoulder_pan_joint -p delta:=0.1
    ros2 run ur5_kinematics joint_goal_smoke_test --ros-args -p go_home:=true -p duration:=10.0
"""

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from ur5_kinematics.home_pose import HOME_Q

JOINT_NAMES = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint',
]


def _duration(seconds):
    return Duration(sec=int(seconds), nanosec=int((seconds % 1.0) * 1e9))


class JointGoalSmokeTest(Node):
    def __init__(self):
        super().__init__('joint_goal_smoke_test')
        self.declare_parameter('joint', 'wrist_3_joint')
        self.declare_parameter('delta', 0.2)          # rad
        self.declare_parameter('duration', 5.0)       # s per leg
        self.declare_parameter('return_to_start', True)
        self.declare_parameter('go_home', False)      # target HOME_Q instead of a delta
        self.declare_parameter('max_joint_change', 0.5)  # rad, safety guard
        self.declare_parameter(
            'action', '/scaled_joint_trajectory_controller/follow_joint_trajectory')

        self.q_meas = None
        self.create_subscription(
            JointState, '/joint_states', self._on_joint_state, qos_profile_sensor_data)
        self.client = ActionClient(
            self, FollowJointTrajectory, self.get_parameter('action').value)

    def _on_joint_state(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES):
            self.q_meas = [pos[n] for n in JOINT_NAMES]

    def wait_for_joint_state(self, timeout=5.0):
        end = self.get_clock().now().nanoseconds + timeout * 1e9
        while self.q_meas is None and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.q_meas

    def build_goal(self, q_start):
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        if p('go_home'):
            q_target = list(HOME_Q)
        else:
            joint = p('joint')
            if joint not in JOINT_NAMES:
                raise ValueError(f'Unknown joint {joint!r}; use one of {JOINT_NAMES}')
            q_target = list(q_start)
            q_target[JOINT_NAMES.index(joint)] += p('delta')

        biggest = max(abs(t - s) for t, s in zip(q_target, q_start))
        if biggest > p('max_joint_change'):
            raise ValueError(
                f'Largest joint change {biggest:.3f} rad exceeds max_joint_change '
                f'{p("max_joint_change"):.3f} rad. Raise the guard deliberately if intended.')

        T = p('duration')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES
        points = [(q_target, T)]
        if p('return_to_start'):
            points.append((list(q_start), 2 * T))
        for q, t in points:
            pt = JointTrajectoryPoint()
            pt.positions = q
            pt.velocities = [0.0] * 6
            pt.time_from_start = _duration(t)
            goal.trajectory.points.append(pt)
        return goal, q_target


def main(args=None):
    rclpy.init(args=args)
    node = JointGoalSmokeTest()
    log = node.get_logger()
    goal_handle = None
    try:
        q_start = node.wait_for_joint_state()
        if q_start is None:
            log.error('No /joint_states received. Is ur_robot_driver running?')
            return
        log.info('Start  [rad]: ' + ', '.join(f'{v:+.3f}' for v in q_start))

        goal, q_target = node.build_goal(q_start)
        log.info('Target [rad]: ' + ', '.join(f'{v:+.3f}' for v in q_target))

        if not node.client.wait_for_server(timeout_sec=5.0):
            log.error('Trajectory action server not available. Is '
                      'scaled_joint_trajectory_controller active?')
            return

        send = node.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send)
        goal_handle = send.result()
        if not goal_handle.accepted:
            log.error('Goal rejected. Is the External Control program playing on the pendant?')
            return
        log.info('Goal accepted, moving... (Ctrl+C cancels)')

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future)
        res = result_future.result()
        code = res.result.error_code
        if res.status == GoalStatus.STATUS_SUCCEEDED and code == 0:
            log.info('SUCCESS: trajectory executed.')
        else:
            log.error(f'Finished with status {res.status}, error_code {code}: '
                      f'{res.result.error_string}')
        if node.q_meas is not None:
            log.info('Final  [rad]: ' + ', '.join(f'{v:+.3f}' for v in node.q_meas))
    except ValueError as e:
        log.error(str(e))
    except KeyboardInterrupt:
        if goal_handle is not None and goal_handle.accepted:
            log.warn('Cancelling goal...')
            rclpy.spin_until_future_complete(
                node, goal_handle.cancel_goal_async(), timeout_sec=2.0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
