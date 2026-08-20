#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time

class MoveSequence(Node):
    def __init__(self):
        super().__init__('move_sequence')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.05, self.timer_callback)
        self.start_time = time.time()
        
        # ========== 可调参数 ==========
        self.forward_speed = 0.1     # 前进速度 m/s
        self.forward_duration = 30.0  # 前进时间 秒
        self.stop_duration = 0.5       # 停止缓冲
        self.rotate_speed = 0.5        # 转向角速度 rad/s
        self.rotate_duration = 12.56    # 转向时间 秒 (约180度)
        # ==============================
        
        self.get_logger().info('运动序列启动')
    
    def timer_callback(self):
        elapsed = time.time() - self.start_time
        msg = Twist()
        
        if elapsed < self.forward_duration:
            msg.linear.x = self.forward_speed
            self.get_logger().info(f'[前进] {elapsed:.1f}s')
        elif elapsed < self.forward_duration + self.stop_duration:
            pass  # 停止
        elif elapsed < self.forward_duration + self.stop_duration + self.rotate_duration:
            msg.angular.z = self.rotate_speed
            self.get_logger().info(f'[转向] {elapsed-self.forward_duration-self.stop_duration:.1f}s')
        else:
            self.pub.publish(msg)
            self.get_logger().info('完成！停止')
            self.timer.cancel()
            for _ in range(5):
                self.pub.publish(msg)
                time.sleep(0.1)
            rclpy.shutdown()
            return
        
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = MoveSequence()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()

if __name__ == '__main__':
    main()