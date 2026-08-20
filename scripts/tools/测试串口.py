#!/usr/bin/env python3
import serial
import time
import struct

ser = serial.Serial('/dev/ttyACM0', 115200, timeout=1)
print(f"串口已打开: {ser.name}")

# 测试接收 STM32 反馈帧
print("\n--- 测试接收（等待 3 秒）---")
start = time.time()
recv_count = 0
while time.time() - start < 3:
    if ser.in_waiting >= 24:
        data = ser.read(24)
        if data[0] == 0x7B and data[23] == 0x7D:
            bcc = 0
            for b in data[:22]:
                bcc ^= b
            if bcc == data[22]:
                recv_count += 1
                voltage = struct.unpack('>h', bytes(data[20:22]))[0] / 1000.0
                vel_x = struct.unpack('>h', bytes(data[2:4]))[0] / 1000.0
                vel_y = struct.unpack('>h', bytes(data[4:6]))[0] / 1000.0
                vel_z = struct.unpack('>h', bytes(data[6:8]))[0] / 1000.0
                if recv_count <= 5:
                    print(f"  帧#{recv_count}: 电压={voltage:.2f}V  Vel=({vel_x:.3f}, {vel_y:.3f}, {vel_z:.3f}) m/s")
            else:
                print("  BCC 校验失败")

print(f"\n3秒内共收到 {recv_count} 帧有效数据")
if recv_count >= 50:
    print(">>> 串口通信完全正常！")
elif recv_count > 0:
    print(">>> 部分正常，可能有轻微丢帧")
else:
    print(">>> 未收到有效数据")

ser.close()