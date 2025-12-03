import rclpy
from rclpy.node import Node
from open_manipulator_msgs.srv import SetJointPosition
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Pose
import sys
import time



class BasicRobotControl(Node):
    def __init__(self):
        super().__init__('basic_robot_control')
        self.client = self.create_client(SetJointPosition, 'goal_joint_space_path')
        # Publisher for end-effector pose (one-time publishes)
        self.ee_pub = self.create_publisher(Pose, '/ee_pose', 1)

        self.inv_sub = self.create_subscription(Float64MultiArray, 
                                                '/joint_angles',
                                                self.joint_angles_callback,
                                                1)
        self.service_ready = False
        self.future = None

    def wait_for_service(self):
        """Wait for the service to become available."""
        while not self.client.wait_for_service(timeout_sec=1.0):
            if not rclpy.ok():
                self.get_logger().error('Interrupted while waiting for the service. Exiting.')
                return False
            self.get_logger().info('Service not available, waiting again...')
        self.service_ready = True
        return True

    def send_request(self):
        request = SetJointPosition.Request()
        request.planning_group = ''
        request.joint_position.joint_name = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper']
        request.joint_position.position = [0.0, 0.0, 0.0, 0.0, 0.0]
        request.path_time = 5.0

        self.future = self.client.call_async(request)

    def joint_angles_callback(self, msg):
        self.get_logger().info('Received joint angles: %s' % str(msg.data))
        request = SetJointPosition.Request()
        request.planning_group = ''
        request.joint_position.joint_name = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper']
        
        # Convert msg.data (4 joint angles) to list and add gripper command
        joint_angles = list(msg.data)
        gripper_value = -0.01  # Negative value closes the gripper
        request.joint_position.position = joint_angles + [gripper_value]
        
        request.path_time = 5.0
        self.future = self.client.call_async(request)

    def publish_pose(self, pose):
        """Publish a single end-effector pose as Pose to /ee_pose.

        pose: iterable of numeric values (e.g. [x, y, z])
        """
        msg = Pose()
        msg.position.x = float(pose[0])
        msg.position.y = float(pose[1])
        msg.position.z = float(pose[2])
        self.ee_pub.publish(msg)
        self.get_logger().info('Published /ee_pose: x=%.3f, y=%.3f, z=%.3f' % (pose[0], pose[1], pose[2]))

    def publish_ee_sequence(self, target_pose, above_offset=0.5, publish_above_first=True, delay_s=1.0):
        """Compute an intermediate pose directly above `target_pose` and publish both poses one at a time.

        - target_pose: [x, y, z, ...]
        - above_offset: amount to add to the z coordinate to compute the intermediate position
        - publish_above_first: if True publish the intermediate (above) pose first, then the target
        - delay_s: seconds to wait between the two publishes (simple one-time sequence)
        """
        if not hasattr(target_pose, '__getitem__') or len(target_pose) < 3:
            self.get_logger().error('Invalid target_pose provided to publish_ee_sequence: %s' % str(target_pose))
            return

        x, y, z = target_pose[0], target_pose[1], target_pose[2]
        above_pose = [x, y, z + above_offset]

        if publish_above_first:
            self.publish_pose(above_pose)
            time.sleep(delay_s)
            self.publish_pose(target_pose)
        else:
            self.publish_pose(target_pose)
            time.sleep(delay_s)
            self.publish_pose(above_pose)

def main(args=None):
    rclpy.init(args=args)

    basic_robot_control = BasicRobotControl()
    
    # Example one-time target pose (x, y, z). Adjust as needed or get from arguments.
    # target_pose = [250.4, 0.0, 200.0]

    # Publish an intermediate pose directly above the target, then the target pose.
    # basic_robot_control.publish_ee_sequence(target_pose, above_offset=0.1, publish_above_first=True, delay_s=1.0)

    # Keep spinning to process joint angle callbacks and command the robot
    while rclpy.ok():
        rclpy.spin_once(basic_robot_control)

    basic_robot_control.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
