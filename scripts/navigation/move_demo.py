#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time
import math

class MoveDemo(Node):
    def __init__(self):
        super().__init__('move_demo')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # ========== 参数配置 ==========
        self.linear_speed = 0.1        # 直线速度
        self.rotate_speed = 0.5        # 转向角速度
        self.stop_duration = 0.3       # 停顿缓冲
        
        # 模式选择：square / circle / figure8 / straight
        self.mode = 'square'
        
        self.sequence = self.build_sequence()
        self.step_index = 0
        self.step_start_time = time.time()
        self.timer = self.create_timer(0.05, self.timer_callback)
        self.get_logger().info(f'模式: {self.mode}')
    
    def build_sequence(self):
        seq = []
        if self.mode == 'square':
            side_time = 1.0 / self.linear_speed  # 1米所需时间
            turn_time = (math.pi / 2) / self.rotate_speed  # 90°所需时间
            for i in range(4):
                seq.append((self.linear_speed, 0.0, side_time, f'边{i+1}'))
                seq.append((0.0, 0.0, self.stop_duration, '停'))
                seq.append((0.0, -self.rotate_speed, turn_time, f'右转'))
                seq.append((0.0, 0.0, self.stop_duration, '停'))
            seq.append((0.0, 0.0, 1.0, '完成'))
        
        elif self.mode == 'circle':
            circle_time = 2 * math.pi / self.rotate_speed
            seq.append((self.linear_speed, self.rotate_speed, circle_time, '画圆'))
            seq.append((0.0, 0.0, 1.0, '完成'))
        
        elif self.mode == 'figure8':
            circle_time = 2 * math.pi / self.rotate_speed
            seq.append((self.linear_speed, self.rotate_speed, circle_time, '8字-上'))
            seq.append((self.linear_speed, -self.rotate_speed, circle_time, '8字-下'))
            seq.append((0.0, 0.0, 1.0, '完成'))
        
        else:  # straight
            seq.append((self.linear_speed, 0.0, 30.0, '前进'))
            seq.append((0.0, 0.0, self.stop_duration, '停'))
            seq.append((0.0, self.rotate_speed, 12.56, '转圈'))
            seq.append((0.0, 0.0, 1.0, '完成'))
        
        return seq
    
    def timer_callback(self):
        if self.step_index >= len(self.sequence):
            self.shutdown(); return
        linear, angular, duration, desc = self.sequence[self.step_index]
        elapsed = time.time() - self.step_start_time
        if elapsed < duration:
            msg = Twist(); msg.linear.x = linear; msg.angular.z = angular
            self.pub.publish(msg)
            self.get_logger().info(f'[{desc}] {elapsed:.1f}s')
        else:
            self.step_index += 1
            self.step_start_time = time.time()
            if self.step_index >= len(self.sequence): self.shutdown()
    
    def shutdown(self):
        self.get_logger().info('演示结束')
        for _ in range(10): self.pub.publish(Twist()); time.sleep(0.05)
        self.timer.cancel(); rclpy.shutdown()

def main():
    rclpy.init(); node = MoveDemo()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.pub.publish(Twist()); node.destroy_node()

if __name__ == '__main__':
    main()