#!/usr/bin/env python3
import serial
import time

ser = serial.Serial('/dev/ttyACM0', 115200)

# 连续发送5次停止帧，确保收到
for i in range(5):
    frame = bytearray(9)
    frame[0] = 0x7B
    frame[1] = 0x00
    frame[2] = 0x00
    frame[3] = 0x00
    frame[4] = 0x00
    frame[5] = 0x00
    frame[6] = 0x00
    frame[7] = 0x00
    frame[8] = 0x00
    bcc = 0
    for b in frame:
        bcc ^= b
    frame.append(bcc)
    frame.append(0x7D)
    ser.write(bytes(frame))
    hex_str = ' '.join('{:02X}'.format(b) for b in frame)
    print('第{}次停止帧: {}'.format(i + 1, hex_str))
    time.sleep(0.1)

ser.close()
print('停止指令发送完毕')