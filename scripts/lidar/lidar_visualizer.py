#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

class LidarVisualizer(Node):
    def __init__(self):
        super().__init__('lidar_visualizer')
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.count = 0
        self.get_logger().info('雷达可视化启动，每5帧保存一张图到 /tmp/lidar_scan.png')
    
    def scan_callback(self, msg):
        n = len(msg.ranges)
        angles = []
        ranges = []
        
        for i in range(n):
            angle = msg.angle_min + i * msg.angle_increment
            r = msg.ranges[i]
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                angles.append(angle)
                ranges.append(r)
        
        if not ranges:
            return
        
        fig = plt.figure(figsize=(8, 8))
        ax = fig.add_subplot(111, projection='polar')
        scatter = ax.scatter(angles, ranges, c=ranges, cmap='jet', s=3, vmin=0, vmax=4)
        ax.set_ylim(0, 4)
        ax.set_title('LiDAR Point Cloud - %d points' % len(ranges), fontsize=14)
        plt.colorbar(scatter, ax=ax, label='Distance (m)', shrink=0.8)
        plt.savefig('/tmp/lidar_scan.png', dpi=150, bbox_inches='tight')
        plt.close(fig)
        
        self.count += 1
        if self.count % 5 == 0:
            self.get_logger().info('已保存第 %d 帧到 /tmp/lidar_scan.png' % self.count)

def main():
    rclpy.init()
    node = LidarVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('停止')
    node.destroy_node()

if __name__ == '__main__':
    main()