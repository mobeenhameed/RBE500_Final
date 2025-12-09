import rclpy
from rclpy.node import Node
from pd_control_msgs.srv import SetPositionReference


class CurrentController(Node):
    def __init__(self):
        super().__init__('current_controller')
        
        self.joint_pos_srv = self.create_service(
            SetPositionReference,
            'position_reference_service',
            self.position_reference_callback
        )

    def position_reference_callback(self, request, response):
        self.position_reference = request.position
        response.is_planned = True
        return response
    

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