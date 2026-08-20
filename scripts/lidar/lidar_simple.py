#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math

class LidarSimple(Node):
    def __init__(self):
        super().__init__('lidar_simple')
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.get_logger().info('雷达监控启动 - 站在小车前方挡住雷达')
    
    def scan_callback(self, msg):
        ranges = msg.ranges
        n = len(ranges)
        check_angles = [0, 30, 60, 90, 120, 150, 180, 210, 240, 270, 300, 330]
        results = []
        for deg in check_angles:
            idx = int((math.radians(deg) - msg.angle_min) / msg.angle_increment) % n
            r = ranges[idx]
            results.append(f'{deg:3d}:{r:.2f}' if math.isfinite(r) else f'{deg:3d}:---')
        valid = [r for r in ranges if math.isfinite(r)]
        if valid:
            min_d = min(valid)
            min_i = ranges.index(min_d)
            min_a = math.degrees(msg.angle_min + min_i * msg.angle_increment)
            results.append(f'>>最近:{min_a:.0f}={min_d:.2f}m')
        print(' | '.join(results))

def main():
    rclpy.init()
    node = LidarSimple()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

if __name__ == '__main__':
    main()

