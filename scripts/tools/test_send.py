import serial
import time
import struct

ser = serial.Serial('/dev/ttyACM0',115200,timeout=1)

def send_speed(vx, vy, vz):
    """发送速度指令(单位m/s)"""
    vx_mm = int(vx + 1000)
    vy_mm = int(vy + 1000)
    vz_mm = int(vz + 1000)

    frame = bytearray(9)
    frame[0] = 0x7B   # 帧头
    frame[1] = 0x00   # 速度控制模式
    frame[2] = 0x00   # 保留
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

    ser.write(bytes(frame))

print(">>> 3秒后发送前进0.3m/s指令,请扶稳小车!")
time.sleep(3)

# 发送前进0.3m/s
send_speed(0.3, 0, 0)
print("已发送:前进0.3m/s")

time.sleep(3)

# 停止
send_speed(0, 0, 0)
print("已发送:停止")

ser.close()
print("测试结束")