#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math
import time

class ObstacleAvoidance(Node):
    def __init__(self):
        super().__init__('obstacle_avoidance')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        
        # ========== 参数配置 ==========
        self.safe_distance = 0.50       # 安全距离（米）
        self.front_angle = 60           # 前方检测范围 ±60°
        self.front_offset = 90          # 雷达正前方偏移角度
        self.linear_speed = 0.08        # 前进速度
        self.rotate_speed = 0.5         # 转向角速度
        self.avoid_rotate_time = 2.0    # 每次避障转向时间
        self.confirm_time = 1.0         # 避障后确认安全的时间
        
        # 状态机
        self.state = 'FORWARD'          # FORWARD / AVOIDING / CONFIRM
        self.state_start_time = time.time()
        self.avoid_direction = 1        # 1=右转, -1=左转
        
        # 多帧滤波
        self.obstacle_frames = 0
        self.min_obstacle_frames = 3    # 连续3帧检测到障碍才触发
        
        self.latest_scan = None
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info('避障节点启动 [改进版]')
    
    def scan_callback(self, msg):
        self.latest_scan = msg
    
    def get_direction_distance(self, center_angle_deg, half_angle_deg):
        """获取指定方向的最近距离"""
        if self.latest_scan is None:
            return float('inf')
        
        ranges = self.latest_scan.ranges
        angle_min = self.latest_scan.angle_min
        angle_inc = self.latest_scan.angle_increment
        offset_rad = math.radians(self.front_offset + center_angle_deg)
        limit_rad = math.radians(half_angle_deg)
        
        dists = []
        for i, r in enumerate(ranges):
            angle = angle_min + i * angle_inc
            rel = math.atan2(math.sin(angle - offset_rad), 
                           math.cos(angle - offset_rad))
            if abs(rel) <= limit_rad and math.isfinite(r):
                dists.append(r)
        
        return min(dists) if dists else float('inf')
    
    def choose_direction(self):
        """选择更空的一侧转向"""
        left_dist = self.get_direction_distance(60, 30)   # 左前方
        right_dist = self.get_direction_distance(-60, 30) # 右前方
        
        if left_dist >= right_dist:
            return -1  # 左转（左边更空）
        else:
            return 1   # 右转（右边更空）
    
    def timer_callback(self):
        if self.latest_scan is None:
            return
        
        front_dist = self.get_direction_distance(0, self.front_angle)
        msg = Twist()
        now = time.time()
        elapsed = now - self.state_start_time
        
        # ===== 状态：前进 =====
        if self.state == 'FORWARD':
            # 多帧滤波：连续检测到障碍才触发
            if front_dist < self.safe_distance:
                self.obstacle_frames += 1
            else:
                self.obstacle_frames = max(0, self.obstacle_frames - 1)
            
            if self.obstacle_frames >= self.min_obstacle_frames:
                self.state = 'AVOIDING'
                self.state_start_time = now
                self.avoid_direction = self.choose_direction()
                self.get_logger().warn(
                    f'前方障碍 {front_dist:.2f}m，'
                    f'{"右转" if self.avoid_direction > 0 else "左转"}避障！')
            else:
                msg.linear.x = self.linear_speed
                self.get_logger().info(f'[前进] 前方: {front_dist:.2f}m')
        
        # ===== 状态：避障转向 =====
        elif self.state == 'AVOIDING':
            msg.angular.z = self.avoid_direction * self.rotate_speed
            
            if elapsed >= self.avoid_rotate_time:
                self.state = 'CONFIRM'
                self.state_start_time = now
                self.get_logger().info('转向结束，确认前方安全...')
            else:
                self.get_logger().info(
                    f'[避障转向] {elapsed:.1f}s / {self.avoid_rotate_time:.1f}s')
        
        # ===== 状态：确认安全 =====
        elif self.state == 'CONFIRM':
            if front_dist > self.safe_distance:
                # 前方安全了，继续前进
                self.state = 'FORWARD'
                self.state_start_time = now
                self.obstacle_frames = 0
                self.get_logger().info('前方安全，继续前进！')
            elif elapsed >= self.confirm_time:
                # 确认时间到了还不安全，继续转
                self.state = 'AVOIDING'
                self.state_start_time = now
                self.get_logger().warn('前方仍有障碍，继续转向！')
            else:
                # 暂停等待确认
                self.get_logger().info(
                    f'[确认] 前方: {front_dist:.2f}m, 等待 {elapsed:.1f}s')
        
        self.cmd_pub.publish(msg)

def main():
    rclpy.init()
    node = ObstacleAvoidance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # 停止
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()