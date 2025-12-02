import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from velocity_kinematics_interfaces.srv import JointVelocities, EndEffectorVelocity

import sys
import numpy as np

from math import cos, sin, radians


class VelKinematicsSrv(Node):
    def __init__(self):
        super().__init__('vel_kinematics_srv')
        self.joint_angles_received = False

        self.joint_vel_service = self.create_service(
            JointVelocities, 
            "joint_velocity_service", 
            self.joint_vel_callback)
        
        self.end_effector_vel_service = self.create_service(
            EndEffectorVelocity, 
            "end_effector_velocity_service", 
            self.end_effector_vel_callback)

        # subscriber to record joint angles
        self.joint_angles_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_angles_callback,
            1,
        )



    def joint_vel_callback(self, request, response):

        # read in joint velocities 
        q1_dot = request.q1_dot
        q2_dot = request.q2_dot
        q3_dot = request.q3_dot
        q4_dot = request.q4_dot

        q_dot  = np.array([[q1_dot], 
                           [q2_dot], 
                           [q3_dot],
                           [q4_dot]])

        # make sure joint angles have been received before calculating
        if not self.joint_angles_received:
            response.success = False
            response.message = "Joint angles not yet received from subscriber"
            self.get_logger().warn('Service called before joint angles initialized')
            return response

        #6x4 jacobian to resolve twist of end effector
        J = self.makeJacobian()
        
        # use jacobian to get twist from joint velocities 
        # 6x1 = 6x4 @ 4x1
        twist = (J@q_dot).flatten()

        response.twist.linear.x = float(twist[0])
        response.twist.linear.y = float(twist[1])
        response.twist.linear.z = float(twist[2])
        response.twist.angular.x = float(twist[3])
        response.twist.angular.y = float(twist[4])
        response.twist.angular.z = float(twist[5])
        self.get_logger().info('Joint velocities \n %s \n correspond to end effector twist \n %s' %(np.array2string(q_dot), np.array2string(twist)))

        return response
    
    def end_effector_vel_callback(self, request, response):
       # read in linear and angular components of end effector twist
        v1, v2, v3 = request.twist.linear.x, request.twist.linear.y, request.twist.linear.z 
        w1, w2, w3 = request.twist.angular.x, request.twist.angular.y, request.twist.angular.z
        
        # 6x1 twist vector
        twist = np.array([[v1],
                          [v2],
                          [v3],
                          [w1],
                          [w2],
                          [w3]])

        # make sure joint angles have been received before calculating
        if not self.joint_angles_received:
            response.success = False
            response.message = "Joint angles not yet received from subscriber"
            self.get_logger().warn('Service called before joint angles initialized')
            return response
        
        # 6x4 jacobian for relating twist to joint velocities
        J = self.makeJacobian()
        
        # use a pseudo-inverse of jacobian to get joint velocities from twist
        # pinv is necessary because the jacobian is not square
        # 4x1 = 4x6 @ 6x1
        q_dot = (np.linalg.pinv(J)@twist).flatten()

        response.q1_dot = float(q_dot[0])
        response.q2_dot = float(q_dot[1])
        response.q3_dot = float(q_dot[2])
        response.q4_dot = float(q_dot[3])

        self.get_logger().info('End effector twist \n %s \n corresponds to joint velocities\n %s' %(np.array2string(twist), np.array2string(q_dot)))

        return response

    def joint_angles_callback(self, msg: JointState):
        q1, q2, q3, q4 = msg.position[0], msg.position[1], msg.position[2], msg.position[3]

        self.q1 = q1
        self.q2 = q2
        self.q3 = q3
        self.q4 = q4

        self.joint_angles_received = True
    
    # Create transformation matrix using DH parameters
    def dh_transform(self,theta, d, a, alpha):
        """Create DH transformation matrix"""
        return np.array([
            [cos(theta), -sin(theta)*cos(alpha),  sin(theta)*sin(alpha), a*cos(theta)],
            [sin(theta),  cos(theta)*cos(alpha), -cos(theta)*sin(alpha), a*sin(theta)],
            [0,           sin(alpha),             cos(alpha),            d           ],
            [0,           0,                      0,                     1           ]
        ])
    
    def makeJacobian(self):
        
         # DH parameters: [theta, d, a, alpha]
        dh_params = [
            [self.q1, 96.326, 0, radians(-90)],      # F1-2
            [self.q2, 0, 130.231, 0],                # F2-3
            [self.q3, 0, 124, 0],                    # F3-4
            [self.q4, 0, 133.4, radians(90)]         # F4-5
        ]    

        A1 = self.dh_transform(*dh_params[0])
        A2 = self.dh_transform(*dh_params[1])
        A3 = self.dh_transform(*dh_params[2])
        A4 = self.dh_transform(*dh_params[3])

        T01 = A1
        T02 = A1@A2
        T03 = A1@A2@A3
        T04 = A1@A2@A3@A4

        # z-axes of each joint in base frame, corresponds to first three rows of column 3 of T0_i
        z0 = np.array([0,0,1])
        z1 = T01[0:3,2]
        z2 = T02[0:3,2]
        z3 = T03[0:3,2]

        #origins of each joint, corresponds to first three rows of column 4 of T0_i
        o0 = np.array([0,0,0])
        o1 = T01[0:3,3]
        o2 = T02[0:3,3]
        o3 = T03[0:3,3]
        o4 = T04[0:3,3]
        
        
        #J = [[z0 X (o4-o0), z1 X (o4-o1), z2 X (o4-o2), z3 X (o4-03)]
        #    [   z0       ,      z1     ,     z2       ,    z3      ]]
        jv1 = np.cross(z0,(o4-o0))
        jv2 = np.cross(z1,(o4-o1))
        jv3 = np.cross(z2,(o4-o2))
        jv4 = np.cross(z3,(o4-o3))


        jLinear = np.vstack([jv1,jv2,jv3,jv4]).T
        jAngular = np.vstack([z0,z1,z2,z3]).T
        
        J = np.vstack([jLinear,jAngular])
        return J
    

def main(args=None):
    rclpy.init(args=args)
    node = VelKinematicsSrv()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()