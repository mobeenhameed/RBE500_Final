import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
from open_manipulator_msgs.srv import SetJointPosition
from velocity_kinematics_interfaces.srv import JointVelocities


import time
import numpy as np

class IncrementalJointController(Node):

    def __init__(self):
        super().__init__('incremental_joint_controller_node')
        # Initializations of the parameters
        self.dt = 0.1
        self.control_duration = 2
        self.steps_left = 0
        self.q_ref = np.zeros(4)
        self.desired_twist = np.zeros(6)
        self.joint_angles_received = False
        self.running = False
        
        #subscriptions to the publishers
        self.create_subscription(JointState, '/joint_states', self.joint_angles_callback,1)
        self.create_subscription(Twist, '/desired_twist', self.desired_twist_callback, 1)
        
        # velocity client from the velocity kinematics part
        self.vel_client = self.create_client(JointVelocities,'joint_velocity_service')

        while not self.vel_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for joint_velocity_service...")
            
        # robot's client for sending joint values to the robot
        self.joint_cmd_client = self.create_client(SetJointPosition,'goal_joint_space_path')

        while not self.joint_cmd_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for goal_joint_space_path...")
            
        #self.timer = self.create_timer(self.dt, self.control_loop)

        
    def joint_angles_callback(self, msg: JointState):
        if len(msg.position) >= 4:
            self.current_q = np.array(msg.position[:4], dtype=float)
                
        if not self.joint_angles_received: #If the joint angles are given for the first time, we need to flip the flag
            # initialize q_ref to current q on first reception
            self.q_ref = self.current_q.copy()
            self.joint_angles_received = True

    def desired_twist_callback(self, msg: Twist):
        # external twist override if published
        if self.running == False:
            self.desired_twist[0] = msg.linear.x
            self.desired_twist[1] = msg.linear.y
            self.desired_twist[2] = msg.linear.z
            self.desired_twist[3] = msg.angular.x
            self.desired_twist[4] = msg.angular.y
            self.desired_twist[5] = msg.angular.z

            self.control_loop()
        else:
            print("Robot is running a control loop! " , self.steps_left * self.dt, " seconds left on running")

    def control_loop(self):
        if not self.joint_angles_received:
            # wait until initial joint angles have arrived
            return
        # Build request to convert twist -> q_dot using
        req = JointVelocities.Request()
        req.twist.linear.x = float(self.desired_twist[0])
        req.twist.linear.y = float(self.desired_twist[1])
        req.twist.linear.z = float(self.desired_twist[2])
        req.twist.angular.x = float(self.desired_twist[3])
        req.twist.angular.y = float(self.desired_twist[4])
        req.twist.angular.z = float(self.desired_twist[5])    
        future = self.vel_client.call_async(req)
        future.add_done_callback(self.velocity_control)

    def velocity_control(self, future):
        try:
            res = future.result()
            if self.running == False: # If there is no running control loop set the steps nuber and flip the flag
                self.running = True
                self.steps_left = int(self.control_duration / self.dt)
        except Exception as e:
            self.get_logger().error('Velocity service call failed: %s' % str(e))
            return
        while self.running:
            qdot = np.array([res.q1_dot, res.q2_dot, res.q3_dot, res.q4_dot], dtype=float)

            # q_ref <- q_ref + qdot * dt
            self.q_ref = self.q_ref + qdot * self.dt
            
            req = SetJointPosition.Request()
            req.planning_group = ''
            req.joint_position.joint_name = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper']

            gripper_val = -0.01
            req.joint_position.position = [float(x) for x in self.q_ref.tolist()] + [gripper_val]

            req.path_time = self.dt
            
            self.joint_cmd_client.call_async(req)
            self.steps_left -= 1
            time.sleep(self.dt*0.9) # not dt directly because ot the latency between the communication blocks, if we give dt directly movement would be jittery due to waiting times
            if self.steps_left == 0:
                self.running = False
            	

def main(args=None):
    rclpy.init(args=args)
    node = IncrementalJointController()

    while rclpy.ok():
        rclpy.spin_once(node)
        
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
        
        
        
