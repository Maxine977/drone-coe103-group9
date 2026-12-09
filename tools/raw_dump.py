# 原始字节查看：不做任何解析，直接显示串口收到的字节，用来排查接线和电平问题
# 用法: python raw_dump.py COM5 [--baud 115200] [--seconds 10]
import argparse
import sys
import time

try:
    import serial
except ImportError:
    print('没有安装 pyserial，请先运行: pip install pyserial')
    sys.exit(1)

ap = argparse.ArgumentParser()
ap.add_argument('port')
ap.add_argument('--baud', type=int, default=115200)
ap.add_argument('--seconds', type=float, default=10)
a = ap.parse_args()

try:
    ser = serial.Serial(a.port, a.baud, timeout=0.2)
except Exception as e:
    print('打不开串口 %s: %s' % (a.port, e))
    sys.exit(1)

total = 0
shown = 0
t0 = time.time()
print('监听 %s，波特率 %d，%g 秒。现在可以按飞控 K1。' % (a.port, a.baud, a.seconds))
while time.time() - t0 < a.seconds:
    data = ser.read(256)
    if not data:
        continue
    total += len(data)
    if shown < 600:
        shown += len(data)
        print(data.decode('ascii', errors='replace').replace('\r', ''), end='')
        print('  [hex] ' + data[:24].hex(' '))
ser.close()
print('')
print('共收到 %d 字节' % total)
if total == 0:
    print('判断: 一个字节都没有。线没接对、串口号不对，或飞控没发')
else:
    print('判断: 有字节。若是可读的 seq,t_ms 开头的文本，线路正常；若全是乱码，多半是电平或波特率问题')
