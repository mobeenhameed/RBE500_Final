import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose

from math import cos, sin, sqrt, atan2, atan, radians, degrees




class FKNode(Node):
    def __init__(self):
        super().__init__('fk_node')

        self.fk_pub = self.create_publisher(Pose, '/fk_ee_pose', 1)

        # subscriber
        self.fk_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.forward_kinematics_callback,
            1,
        )
        
        self.get_logger().info(f'FK node started. Subscribing: {"/joint_states"}')

    def forward_kinematics_callback(self, msg: JointState):
        self.get_logger().info(f'Received joint angles: {msg.position}')
        
        # Extract joint angles
        q1, q2, q3, q4 = msg.position[0], msg.position[1], msg.position[2], msg.position[3]
        
        # Robot link lengths (same as IK)
        L1 = 96.326
        L2 = sqrt(24**2 + 128**2)
        L3 = 124
        L4 = 133.4
        
        theta1 = atan(24/128)
        
        # TODO: Implement forward kinematics calculation here
        # Calculate end-effector position (x, y, z) and orientation (alpha)
        # from joint angles (q1, q2, q3, q4)
        
        x, y, z, alpha = self.calculate_forward_kinematics(q1, q2, q3, q4, L1, L2, L3, L4, theta1)
        
        self.get_logger().info(f'Calculated EE pose: x={x}, y={y}, z={z}, alpha={alpha}')

        # Create and publish Pose message
        ee_pose = Pose()
        ee_pose.position.x = x
        ee_pose.position.y = y
        ee_pose.position.z = z
        ee_pose.orientation.x = alpha  # Using orientation.x for the alpha angle (matching IK convention)
        ee_pose.orientation.y = 0.0
        ee_pose.orientation.z = 0.0
        ee_pose.orientation.w = 1.0

        self.fk_pub.publish(ee_pose)
        
    
    def calculate_forward_kinematics(self, q1, q2, q3, q4, L1, L2, L3, L4, theta1):
        """
        Calculate forward kinematics for the robot arm using DH parameters.
        
        DH Table:
        Frame | θ°           | d (mm)  | a (mm)   | α°
        F1-2  | θ₁           | 96.326  | 0        | -90
        F2-3  | θ₂-79.380°   | 0       | 130.231  | 0
        F3-4  | θ₃+79.380°   | 0       | 124      | 0
        F4-5  | θ₄           | 0       | 133.4    | 90
        
        Args:
            q1, q2, q3, q4: Joint angles (radians)
            L1, L2, L3, L4: Link lengths (mm)
            theta1: Link 2 offset angle (radians)
        
        Returns:
            x, y, z, alpha: End-effector position and orientation
        """
        import numpy as np
        
        # DH parameters from the table
        # Note: 79.380° = 1.38543 radians
        offset_angle = radians(79.380)
        
        # Joint angles with offsets from DH table
        theta_1 = q1
        theta_2 = q2 - offset_angle
        theta_3 = q3 + offset_angle
        theta_4 = q4
        
        # DH parameters: [theta, d, a, alpha]
        dh_params = [
            [theta_1, 96.326, 0, radians(-90)],      # F1-2
            [theta_2, 0, 130.231, 0],                # F2-3
            [theta_3, 0, 124, 0],                    # F3-4
            [theta_4, 0, 133.4, radians(90)]         # F4-5
        ]
        
        # Create transformation matrix using DH parameters
        def dh_transform(theta, d, a, alpha):
            """Create DH transformation matrix"""
            return np.array([
                [cos(theta), -sin(theta)*cos(alpha),  sin(theta)*sin(alpha), a*cos(theta)],
                [sin(theta),  cos(theta)*cos(alpha), -cos(theta)*sin(alpha), a*sin(theta)],
                [0,           sin(alpha),             cos(alpha),            d           ],
                [0,           0,                      0,                     1           ]
            ])
        
        # Calculate transformation matrices
        T_1_2 = dh_transform(*dh_params[0])
        T_2_3 = dh_transform(*dh_params[1])
        T_3_4 = dh_transform(*dh_params[2])
        T_4_5 = dh_transform(*dh_params[3])
        
        # Calculate overall transformation from base to end-effector
        T_0_5 = T_1_2 @ T_2_3 @ T_3_4 @ T_4_5
        
        # Extract position (x, y, z) from transformation matrix
        x = T_0_5[0, 3]
        y = T_0_5[1, 3]
        z = T_0_5[2, 3]
        
        # Extract orientation (pitch angle alpha)
        # The pitch angle is the angle of the end-effector relative to horizontal
        # From the rotation matrix, we can extract it using atan2
        # alpha = atan2(-R[2,0], sqrt(R[0,0]^2 + R[1,0]^2))
        # or more simply for this planar case: alpha = atan2(R[2,0], R[0,0])
        alpha = atan2(-T_0_5[2, 0], sqrt(T_0_5[0, 0]**2 + T_0_5[1, 0]**2))
        
        return x, y, z, alpha


def main(args=None):
    rclpy.init(args=args)
    node = FKNode()



    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

