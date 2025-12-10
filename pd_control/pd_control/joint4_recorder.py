#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
import csv

class Joint4Recorder(Node):
    def __init__(self, out_csv='joint4_log.csv'):
        super().__init__('joint4_recorder')
        self.out_csv = out_csv

        self.reference_position = 0.0

        # open CSV and write header
        self.csv_file = open(self.out_csv, 'w', newline='')
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(['t_seconds', 'joint4_position','reference_position'])

        self.start_time = self.get_clock().now().nanoseconds / 1e9

        # subscribe to the joint-4 position topic
        self.create_subscription(Float64,'/joint_position', self.joint_callback, 10)
        self.create_subscription(Float64,'/reference_position', self.reference_callback, 10)

        self.get_logger().info('Joint 4 Recorder started, logging to %s' % self.out_csv)

    def joint_callback(self, msg):
        """Callback for receiving joint 4 position."""
        t = (self.get_clock().now().nanoseconds / 1e9) - self.start_time
        q4 = msg.data
	
        self.writer.writerow([t, q4, self.reference_position])
        self.csv_file.flush()  # ensure the data is always written

    def reference_callback(self, msg):
        self.reference_position = msg.data


    def destroy_node(self):
        try:
            self.csv_file.close()
        except:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Joint4Recorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

