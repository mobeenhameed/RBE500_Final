import rclpy
from rclpy.node import Node
from pd_control_msgs.srv import SetPositionReference
from std_msgs.msg import Float64
from dynamixel_sdk_custom_interfaces.srv import GetPosition
from dynamixel_sdk import *


class CurrentController(Node):
    def __init__(self):
        super().__init__('current_controller')

        # PD control gains
        self.kp = 2.0
        self.kd = 0.2
        
        # Storage for setpoints and current state
        self.position_reference = 0.0
        self.current_position = 0.0
        self.prev_error = 0.0
        self.prev_time = None

        # set flag to check if a reference has been received
        self.reference_received = False

        # add Dynamixel SDK port and packet handlers
        self.portHandler = PortHandler('/dev/ttyUSB0')
        self.packetHandler = PacketHandler(2.0)

        self.motor_id = 14  # motor ID at position 4 is 14

        # create publishers for data recording
        self.positionPublisher = self.create_publisher(Float64, "/joint_position", 10)
        self.referencePublisher = self.create_publisher(Float64, "/reference_position", 10)

        # open port using Dynamixel SDK
        if self.portHandler.openPort():
            self.get_logger().info("Connected to device on /dev/ttyUSB0")
            self.portHandler.setBaudRate(1000000)
            model_number, dxl_comm_result, dxl_error = self.packetHandler.ping(
                self.portHandler, self.motor_id)
            
            # check if communication was successful
            if dxl_comm_result == COMM_SUCCESS:
                self.get_logger().info(f"Found Dynamixel ID: {self.motor_id}, Model: {model_number}")

                # enable motor torque
                self.packetHandler.write1ByteTxRx(
                    self.portHandler, self.motor_id, 64, 1)  
                
                # Verify operating mode was set correctly using dynamixel wizard
                operating_mode, _, _ = self.packetHandler.read1ByteTxRx(
                    self.portHandler, self.motor_id, 11)
                
                self.get_logger().info(f"Operating Mode: {operating_mode}")
                
                if operating_mode not in [0]: # 0 is current control mode
                    self.get_logger().warning("Motor not in current control mode!")
            
            else:
                self.get_logger().error(f"Cannot communicate with motor ID {self.motor_id}")
                return

        # create service to set position reference
        self.joint_pos_srv = self.create_service(
            SetPositionReference,
            'position_reference_service',
            self.position_reference_callback
        )

        self.create_timer(0.01, self.control_loop)  # 100 Hz control loop


    def position_reference_callback(self, request, response):
        """
        Callback to receive service call to set position reference.
        """
        self.position_reference = request.position
        response.is_planned = True

        # set flag to indicate a reference has been received
        self.reference_received = True

        #send reference to recorder
        self.referencePublisher.publish(Float64(data=self.position_reference))
        return response

    def control_loop(self):
        """
        Main control loop to read position, compute control, and send current command.
        """
        # set dynamixel addresses
        present_position_address = 132
        goal_current_address = 102

        # read current posistion and convert to degrees
        self.current_position, dxl_comm_result, dxl_error = self.packetHandler.read4ByteTxRx(self.portHandler, self.motor_id, present_position_address)
        self.current_position = self.current_position / 4096.0 * 360.0  # Convert to degrees

        # get current time for derivative calculation
        current_time = self.get_clock().now().nanoseconds / 1e9
        
        # compute error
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
        control_output = max(min(control_output, 1193), -1193)  # Clamp to valid current range based on Dynamixel specs (1 unit = 2.69 mA)

        # only send command if a reference has been received
        if self.reference_received:
            # Publish control output to motor using sdk
            self.packetHandler.write2ByteTxRx(
                self.portHandler, self.motor_id, goal_current_address, int(control_output))
        
        # Store for next iteration
        self.prev_error = error
        self.prev_time = current_time

        # Publish current position for recording
        self.positionPublisher.publish(Float64(data=self.current_position))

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