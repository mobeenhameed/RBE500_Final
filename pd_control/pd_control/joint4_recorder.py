#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import csv

class Joint4Recorder(Node):
    def __init__(self, out_csv='joint4_log.csv'):
        super().__init__('joint4_recorder')
        self.out_csv = out_csv

        # open CSV and write header
        self.csv_file = open(self.out_csv, 'w', newline='')
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(['t_seconds', 'joint4_position'])

        self.start_time = self.get_clock().now().nanoseconds / 1e9

        # subscribe to the joint-4 position topic
        self.create_subscriptionself.create_subscription(JointState,'/joint_states', self.joint_callback, 10)

        self.get_logger().info('Joint 4 Recorder started, logging to %s' % self.out_csv)

    def joint_callback(self, msg):
        """Callback for receiving joint 4 position."""
        t = (self.get_clock().now().nanoseconds / 1e9) - self.start_time
	q1, q2, q3, q4 = msg.position[0], msg.position[1], msg.position[2], msg.position[3]
	
        self.writer.writerow([t, q4])
        self.csv_file.flush()  # ensure the data is always written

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

