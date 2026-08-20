#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, Bool
import serial
import threading
import struct
import math
import time

class ChassisDriver(Node):
    def __init__(self):
        super().__init__('chassis_driver')

        # 参数
        self.declare_parameter('port', '/dev/wheeltec_chassis')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('watchdog_timeout', 0.5)
        self.declare_parameter('send_rate', 50)
        self.declare_parameter('reconnect_interval', 2.0)

        self.port = self.get_parameter('port').value
        self.baud = self.get_parameter('baud').value
        self.watchdog_timeout = self.get_parameter('watchdog_timeout').value
        self.send_rate = self.get_parameter('send_rate').value
        self.reconnect_interval = self.get_parameter('reconnect_interval').value

        # 状态
        self.current_cmd = Twist()
        self.last_cmd_time = time.time()
        self.stopped = False
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.last_odom_time = time.time()

        # 连接状态
        self.connected = False
        self.ser = None
        self.last_reconnect_time = 0.0

        # 首次连接
        self.connect_serial()

        # 订阅 /cmd_vel
        qos = QoSProfile(depth=10)
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, qos
        )

        # 发布者
        self.odom_pub = self.create_publisher(Odometry, '/odom', qos)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', qos)
        self.voltage_pub = self.create_publisher(Float32, '/battery_voltage', qos)
        self.estop_pub = self.create_publisher(Bool, '/emergency_stop', qos)

        # 接收线程
        self.recv_thread = threading.Thread(target=self.recv_loop)
        self.recv_thread.daemon = True
        self.recv_thread.start()

        # 发送定时器
        self.send_timer = self.create_timer(1.0 / self.send_rate, self.send_loop)

        self.get_logger().info('底盘驱动节点启动完成')

    def connect_serial(self):
        """打开或重新打开串口"""
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass

        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.01)
            self.connected = True
            self.get_logger().info(
                '串口已连接: {} @ {}'.format(self.port, self.baud)
            )
            return True
        except Exception as e:
            self.connected = False
            self.get_logger().warn(
                '串口连接失败: {}，将在 {:.0f}s 后重试'.format(
                    str(e), self.reconnect_interval)
            )
            return False

    def try_reconnect(self):
        """尝试重连（带间隔限制，避免频繁重试）"""
        now = time.time()
        if now - self.last_reconnect_time < self.reconnect_interval:
            return False
        self.last_reconnect_time = now

        was_connected = self.connected
        if self.connect_serial():
            if was_connected:
                self.get_logger().info('串口重连成功！')
            return True
        return False

    def cmd_vel_callback(self, msg):
        self.current_cmd = msg
        self.last_cmd_time = time.time()
        self.stopped = False

    def send_speed(self, vx, vy, vz):
        if not self.connected or self.ser is None:
            return

        vx_mm = int(max(-32767, min(32767, vx * 1000)))
        vy_mm = int(max(-32767, min(32767, vy * 1000)))
        vz_mm = int(max(-32767, min(32767, vz * 1000)))

        frame = bytearray(9)
        frame[0] = 0x7B
        frame[1] = 0x00
        frame[2] = 0x00
        frame[3] = (vx_mm >> 8) & 0xFF
        frame[4] = vx_mm & 0xFF
        frame[5] = (vy_mm >> 8) & 0xFF
        frame[6] = vy_mm & 0xFF
        frame[7] = (vz_mm >> 8) & 0xFF
        frame[8] = vz_mm & 0xFF

        bcc = 0
        for b in frame:
            bcc ^= b
        frame.append(bcc)
        frame.append(0x7D)

        try:
            self.ser.write(bytes(frame))
        except Exception as e:
            self.get_logger().error('发送失败: {}'.format(str(e)))
            self.connected = False

    def send_loop(self):
        # 未连接时尝试重连
        if not self.connected:
            self.try_reconnect()
            return

        now = time.time()

        if now - self.last_cmd_time > self.watchdog_timeout:
            if not self.stopped:
                self.send_speed(0, 0, 0)
                self.stopped = True
                self.get_logger().warn(
                    '指令超时 ({}s)，自动停车'.format(self.watchdog_timeout)
                )
            return

        self.send_speed(
            self.current_cmd.linear.x,
            self.current_cmd.linear.y,
            self.current_cmd.angular.z
        )

    def recv_loop(self):
        buffer = bytearray()

        while rclpy.ok():
            if not self.connected:
                self.try_reconnect()
                if not self.connected:
                    time.sleep(0.5)
                    continue
                buffer = bytearray()

            try:
                data = self.ser.read(24)
                if not data:
                    continue
                buffer.extend(data)

                while len(buffer) >= 24:
                    if buffer[0] == 0x7B and buffer[23] == 0x7D:
                        bcc = 0
                        for b in buffer[:22]:
                            bcc ^= b
                        if bcc == buffer[22]:
                            self.parse_feedback(bytes(buffer[:24]))
                            buffer = buffer[24:]
                        else:
                            buffer = buffer[1:]
                    else:
                        buffer = buffer[1:]
            except Exception as e:
                self.get_logger().error('接收错误: {}'.format(str(e)))
                self.connected = False
                time.sleep(0.5)

    def parse_feedback(self, data):
        now = self.get_clock().now().to_msg()

        flag_stop = data[1]
        vel_x = struct.unpack('>h', bytes(data[2:4]))[0] / 1000.0
        vel_y = struct.unpack('>h', bytes(data[4:6]))[0] / 1000.0
        vel_z = struct.unpack('>h', bytes(data[6:8]))[0] / 1000.0

        acc_x = struct.unpack('>h', bytes(data[8:10]))[0]
        acc_y = struct.unpack('>h', bytes(data[10:12]))[0]
        acc_z = struct.unpack('>h', bytes(data[12:14]))[0]

        gyro_x = struct.unpack('>h', bytes(data[14:16]))[0]
        gyro_y = struct.unpack('>h', bytes(data[16:18]))[0]
        gyro_z = struct.unpack('>h', bytes(data[18:20]))[0]

        voltage = struct.unpack('>h', bytes(data[20:22]))[0] / 1000.0

        # 电池电压
        v_msg = Float32()
        v_msg.data = voltage
        self.voltage_pub.publish(v_msg)

        # 急停状态
        e_msg = Bool()
        e_msg.data = (flag_stop != 0)
        self.estop_pub.publish(e_msg)

        # IMU
        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = 'imu_link'
        imu.angular_velocity.x = gyro_x / 32768.0 * 250.0 * math.pi / 180.0
        imu.angular_velocity.y = gyro_y / 32768.0 * 250.0 * math.pi / 180.0
        imu.angular_velocity.z = gyro_z / 32768.0 * 250.0 * math.pi / 180.0
        imu.linear_acceleration.x = acc_x / 32768.0 * 2.0 * 9.81
        imu.linear_acceleration.y = acc_y / 32768.0 * 2.0 * 9.81
        imu.linear_acceleration.z = acc_z / 32768.0 * 2.0 * 9.81
        self.imu_pub.publish(imu)

        # 里程计积分
        dt = time.time() - self.last_odom_time
        self.last_odom_time = time.time()

        self.odom_yaw += vel_z * dt
        self.odom_x += (
            vel_x * math.cos(self.odom_yaw)
            - vel_y * math.sin(self.odom_yaw)
        ) * dt
        self.odom_y += (
            vel_x * math.sin(self.odom_yaw)
            + vel_y * math.cos(self.odom_yaw)
        ) * dt

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.odom_x
        odom.pose.pose.position.y = self.odom_y
        odom.pose.pose.orientation.z = math.sin(self.odom_yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.odom_yaw / 2)
        odom.twist.twist.linear.x = vel_x
        odom.twist.twist.linear.y = vel_y
        odom.twist.twist.angular.z = vel_z
        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = ChassisDriver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
