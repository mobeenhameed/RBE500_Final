#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
import csv
import os
from time import time

class EEPoseRecorder(Node):
    def __init__(self, out_csv='ee_pose_log.csv'):
        super().__init__('ee_pose_recorder')
        self.out_csv = out_csv
        # open CSV and write header
        self.csv_file = open(self.out_csv, 'w', newline='')
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(['t_seconds', 'x', 'y', 'z'])
        self.start_time = self.get_clock().now().nanoseconds / 1e9

        self.create_subscription(Pose, '/fk_ee_pose', self.pose_cb, 10)
        self.get_logger().info('EE Pose Recorder started, logging to %s' % self.out_csv)

    def pose_cb(self, msg: Pose): # callback for whenever it gets the pose data from the forward kinematics
        t = (self.get_clock().now().nanoseconds / 1e9) - self.start_time
        x = float(msg.position.x)
        y = float(msg.position.y)
        z = float(msg.position.z)
        self.writer.writerow([t, x, y, z])
        # flush to ensure data is written frequently
        self.csv_file.flush()

    def destroy_node(self):
        try:
            self.csv_file.close()
        except:
            pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = EEPoseRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
