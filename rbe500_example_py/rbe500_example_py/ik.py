import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Pose

# from open_manipulator_msgs.srv import SetJointPosition

from math import cos, sin, sqrt, atan2, atan, radians, degrees




class IKNode(Node):
    def __init__(self):
        super().__init__('ik_node')

        self.inv_pub = self.create_publisher(Float64MultiArray, '/joint_angles', 1)

        # subscriber
        self.inv_sub = self.create_subscription(
            Pose,
            '/ee_pose',
            self.inv_kinematics_callback,
            1,
        )
        
        self.get_logger().info(f'IK node started. Subscribing: {"/ee_pose"}')

    def quaternion_to_euler(self, q):
        """Convert quaternion (x, y, z, w) to Euler angles (roll, pitch, yaw) in radians."""
        x, y, z, w = q
        
        # Roll (rotation around X-axis)
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = atan2(sinr_cosp, cosr_cosp)
        
        # Pitch (rotation around Y-axis)
        sinp = 2 * (w * y - z * x)
        if abs(sinp) >= 1:
            pitch = (3.14159265359 / 2) if sinp >= 0 else -(3.14159265359 / 2)
        else:
            pitch = atan2(sinp, sqrt(1 - sinp * sinp))
        
        # Yaw (rotation around Z-axis)
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = atan2(siny_cosp, cosy_cosp)
        
        return roll, pitch, yaw

    def inv_kinematics_callback(self, msg: Pose):
        self.get_logger().info(f'Received ee pose: {msg}')
        x, y, z = msg.position.x, msg.position.y, msg.position.z
        q = (msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
        roll, pitch, yaw = self.quaternion_to_euler(q)
        alpha = roll  # End-effector angle is rotation around X-axis (roll)

        L1 = 96.326
        L2 = sqrt(24**2 + 128**2)
        L3 = 124
        L4 = 133.4

        theta1 = atan(24/128)

        r = sqrt(x**2 + y**2)

        q1 = atan2(sqrt(1-(x/r)**2), x/r) # atan2(sin(q1), cos(q1)) to get correct quadrant

        p3x = r - cos(alpha) * L4

        p3y = z - sin(alpha) * L4 - L1

        d = sqrt(p3x**2 + p3y**2)

        phi = atan2(p3y, p3x)

        cos_beta = (L2**2 + d**2 - L3**2) / (2 * L2 * d)
        beta = atan2(sqrt(1 - cos_beta**2), cos_beta)

        q2 = radians(90) - theta1 - beta - phi

        cos_theta3 = (L2**2 + L3**2 - d**2) / (2 * L2 * L3)

        theta3 = atan2(sqrt(1 - cos_theta3**2), cos_theta3)

        # q3 is zero when link 3 is horizontal
        # (offset is handled by FK's DH table: theta_3 = q3 + theta1)
        q3 = phi + beta - radians(90) + theta1

        # q4 is the end effector angle (zero when horizontal)
        q4 = alpha

        self.get_logger().info(f'Calculated joint angles: q1={q1}, q2={q2}, q3={q3}, q4={q4}')

        angles = Float64MultiArray()
        angles.data = [q1, q2, q3, q4]

        self.inv_pub.publish(angles)
        

def main(args=None):
    rclpy.init(args=args)
    node = IKNode()



    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

