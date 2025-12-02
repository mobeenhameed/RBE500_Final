import rclpy
from rclpy.node import Node
from rclpy.timer import Timer
from geometry_msgs.msg import Pose
import time

# Define the offset distance in MILLIMETERS
ABOVE_OFFSET_MM = 40.0 

class PoseSequenceController(Node):
    """
    Subscribes to /goal_pose (expected in MM), calculates an "above" pose 
    (in MM), publishes the sequence entirely in MILLIMETERS.
    """
    def __init__(self):
        super().__init__('pose_sequence_controller')
        
        # Publisher for the desired end-effector pose (MM assumed)
        self.ee_pub = self.create_publisher(Pose, '/ee_pose', 1)

        # Subscriber for the incoming goal pose (MM assumed)
        self.goal_sub = self.create_subscription(
            Pose,
            '/goal_pose',
            self.goal_pose_callback,
            10
        )
        
        self.current_goal_pose_mm = None # Stores the original pose in MM
        self.publish_timer = None

        self.get_logger().info('Ready to receive and publish poses on /goal_pose and /ee_pose (all in MM).')

    def goal_pose_callback(self, msg_mm: Pose):
        """
        Receives the initial goal pose in millimeters and starts the sequence.
        """
        # Store the received pose directly (since it's already in MM)
        self.current_goal_pose_mm = msg_mm
        
        x = msg_mm.position.x
        y = msg_mm.position.y
        z = msg_mm.position.z

        self.get_logger().info(f'Received Goal Pose (MM): x={x:.1f}, y={y:.1f}, z={z:.1f}')
        
        # 1. Calculate the "Above" Pose entirely in MILLIMETERS
        above_pose_mm = Pose()
        above_pose_mm.position.x = x
        above_pose_mm.position.y = y
        # Add the 40mm offset directly to the Z coordinate
        above_pose_mm.position.z = z + ABOVE_OFFSET_MM
        above_pose_mm.orientation = msg_mm.orientation

        # 2. Publish the "Above" Pose (in MM) immediately
        self.ee_pub.publish(above_pose_mm)
        self.get_logger().warn(f'Published "Above" Pose (MM): Z={above_pose_mm.position.z:.1f}. Waiting 7 seconds...')

        # 3. Stop any existing timer and start a new one for the delay
        if self.publish_timer:
            self.publish_timer.cancel()
            
        # 4. Create a one-shot timer that executes the sequence_step method after 7 seconds
        # Using a timer ensures the node remains responsive during the wait.
        self.publish_timer = self.create_timer(7.0, self.sequence_step)


    def sequence_step(self):
        """
        Executed by the timer after the 7-second delay.
        """
        if self.current_goal_pose_mm is None:
            self.get_logger().error('Timer triggered but no goal pose was saved.')
            return

        # 5. Publish the initial Goal Pose (in MM)
        self.ee_pub.publish(self.current_goal_pose_mm)
        self.get_logger().info(f'Published Initial Goal Pose (MM): Z={self.current_goal_pose_mm.position.z:.1f}. Sequence complete.')
        
        # 6. Stop the timer
        self.publish_timer.cancel()
        self.publish_timer = None


def main(args=None):
    rclpy.init(args=args)

    pose_sequence_controller = PoseSequenceController()

    try:
        rclpy.spin(pose_sequence_controller)
    except KeyboardInterrupt:
        pass
        
    pose_sequence_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()