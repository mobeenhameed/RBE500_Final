import rclpy
from rclpy.node import Node
from pd_control_msgs.srv import SetPositionReference
from std_msgs.msg import Float64
from dynamixel_sdk_custom_interfaces.srv import GetPosition
from dynamixel_sdk import *


class CurrentController(Node):
    def __init__(self):
        super().__init__('current_controller')

        self.kp = 5.0
        self.kd = 0.5
        
        # Storage for setpoints and current state
        self.position_reference = 0.0
        self.current_positions = 0.0
        self.prev_error = 0.0
        self.prev_time = None

        self.portHandler = PortHandler('/dev/ttyUSB0')
        self.packetHandler = PacketHandler(2.0)

        motor_id = 14  # motor ID at position 4 is 14

        if self.portHandler.openPort():
            self.get_logger().info("Connected to device on /dev/ttyUSB0")
            self.portHandler.setBaudRate(1000000)
            model_number, dxl_comm_result, dxl_error = self.packetHandler.ping(
                self.portHandler, motor_id)
            
            if dxl_comm_result == COMM_SUCCESS:
                self.get_logger().info(f"Found Dynamixel ID: {motor_id}, Model: {model_number}")

                self.packetHandler.write1ByteTxRx(
                    self.portHandler, motor_id, 64, 1)  # Torque Enable
                
                # Verify operating mode
                operating_mode, _, _ = self.packetHandler.read1ByteTxRx(
                    self.portHandler, motor_id, 11)
                
                self.get_logger().info(f"Operating Mode: {operating_mode}")
                
                if operating_mode not in [0]: # 0 is current control mode
                    self.get_logger().warning("Motor not in current control mode!")
            
            else:
                self.get_logger().error(f"Cannot communicate with motor ID {motor_id}")
                return

        self.joint_pos_srv = self.create_service(
            SetPositionReference,
            'position_reference_service',
            self.position_reference_callback
        )

        # Not sure exactly how we're going to receive joint states but this is placeholder
        self.joint_state_sub = self.create_subscription(
            Float64,
            'joint_states',
            self.joint_state_callback,
            10
        )

        self.control_pub = self.create_publisher(
            Float64,
            'joint_current',
            10
        )

        self.create_timer(0.01, self.control_loop)  # 100 Hz control loop


    def position_reference_callback(self, request, response):
        self.position_reference = request.position
        response.is_planned = True
        return response
    
    def joint_state_callback(self, msg):
        self.current_position = msg.position  # Get 4th joint position, might have to make this pull from joint array depending on how we pull values.

    def control_loop(self):
        current_time = self.get_clock().now().nanoseconds / 1e9
        
        error = self.position_reference - self.current_position
        
        # P term
        p_term = self.kp * error
        
        # D term
        if self.prev_time is not None:
            dt = current_time - self.prev_time
            if dt > 0:
                d_term = self.kd * (error - self.prev_error) / dt
            else:
                d_term = 0.0
        else:
            d_term = 0.0
        
        # Total output from control loop
        control_output = p_term + d_term
        
        # Publish control output, change structure to reflect actual interfacing
        msg = Float64()
        msg.data = control_output
        self.control_pub.publish(msg)
        
        # Store for next iteration
        self.prev_error = error
        self.prev_time = current_time

def main(args=None):
    rclpy.init(args=args)
    node = CurrentController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()