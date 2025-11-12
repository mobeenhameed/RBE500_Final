import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory

import math


class OMXBridge(Node):
    """Subscribe to `/joint_angles` (Float64MultiArray) produced by your IK node
    and forward the values as a FollowJointTrajectory goal to a configurable
    FollowJointTrajectory action server (typical for joint trajectory controllers).

    Configuration (ROS params):
    - joint_names: list of joint names on the OpenManipulator X controller (order must
      match the IK output ordering)
    - action_name: name of the FollowJointTrajectory action server
    - time_from_start: float (seconds) for the single-point trajectory execution
    - angles_in_degrees: bool, set to True if the IK node outputs degrees (converts to radians)
    """

    def __init__(self):
        super().__init__('omx_bridge')

        # parameters - user should set appropriate joint names for the manipulator
        self.declare_parameter('joint_names', ['joint1', 'joint2', 'joint3', 'joint4'])
        self.declare_parameter('action_name', '/arm_controller/follow_joint_trajectory')
        self.declare_parameter('time_from_start', 2.0)
        self.declare_parameter('angles_in_degrees', False)

        self.joint_names = self.get_parameter('joint_names').get_parameter_value().string_array_value
        self.action_name = self.get_parameter('action_name').get_parameter_value().string_value
        self.time_from_start = float(self.get_parameter('time_from_start').get_parameter_value().double_value)
        self.angles_in_degrees = bool(self.get_parameter('angles_in_degrees').get_parameter_value().bool_value)

        # action client
        self._action_client = ActionClient(self, FollowJointTrajectory, self.action_name)

        # subscription to IK output
        self._sub = self.create_subscription(
            Float64MultiArray,
            '/joint_angles',
            self.joint_angles_cb,
            10,
        )

        self.get_logger().info(f'OMX bridge started. Waiting for action server: {self.action_name}')
        # don't block construction waiting on server; wait later when sending goals

    def joint_angles_cb(self, msg: Float64MultiArray):
        # convert to list
        angles = list(msg.data)

        if len(angles) != len(self.joint_names):
            self.get_logger().error(
                f'Received {len(angles)} angles but expected {len(self.joint_names)} joint names.\n'
                f'joint_names={self.joint_names}'
            )
            return

        # convert degrees->radians if requested
        if self.angles_in_degrees:
            angles = [math.radians(a) for a in angles]

        self.get_logger().info(f'Received angles -> sending trajectory goal: {angles}')

        # build JointTrajectory
        traj = JointTrajectory()
        traj.joint_names = list(self.joint_names)

        pt = JointTrajectoryPoint()
        pt.positions = angles
        pt.time_from_start.sec = int(self.time_from_start)
        pt.time_from_start.nanosec = int((self.time_from_start - int(self.time_from_start)) * 1e9)

        traj.points = [pt]

        # build goal
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = traj

        # ensure action server available
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(f'Action server {self.action_name} not available')
            return

        send_goal_future = self._action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Goal rejected by action server')
            return

        self.get_logger().info('Goal accepted, waiting for result...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._get_result_callback)

    def _get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f'Action finished: {result.error_code}')


def main(args=None):
    rclpy.init(args=args)
    node = OMXBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
