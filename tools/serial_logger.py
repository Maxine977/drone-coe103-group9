# 串口接收脚本：读飞控记录程序发来的 CSV，存文件，并检查数据是否合格
# 用法: python serial_logger.py COM3 A_静止_01.csv [--seconds 120]
# 按 Ctrl+C 或到时间后结束，并打印合格/不合格
import argparse
import sys
import time

try:
    import serial
except ImportError:
    print('没有安装 pyserial，请先运行: pip install pyserial')
    sys.exit(1)

HEADER = 'seq,t_ms,dx,dy,sumx,sumy,fx,fy,vx,vy,squal,shutter,obs,gx,gy,h_cm,laser_ok,drop,overrun'
NCOL = len(HEADER.split(','))


def new_stats():
    return {'rows': 0, 'gaps': 0, 'lost': 0, 'bad': 0, 'last': None, 'maxdrop': 0, 'maxover': 0,
            'first': None, 'last_time': time.time()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('port', help='串口号，例如 COM3')
    ap.add_argument('out', help='输出 CSV 文件名')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--seconds', type=float, default=0, help='记录多少秒后自动结束，0 表示一直记到 Ctrl+C')
    a = ap.parse_args()

    try:
        ser = serial.Serial(a.port, a.baud, timeout=0.5)
    except Exception as e:
        print('打不开串口 %s: %s' % (a.port, e))
        sys.exit(1)

    f = open(a.out, 'w', encoding='utf-8')
    st = new_stats()
    have_header = False
    t0 = time.time()
    t_print = t0
    print('开始接收，串口 %s，波特率 %d。按 Ctrl+C 结束。' % (a.port, a.baud))
    try:
        while True:
            if a.seconds and time.time() - t0 >= a.seconds:
                break
            raw = ser.readline()
            if time.time() - t_print >= 1.0:
                t_print = time.time()
                print('已收到 %d 行，丢包段 %d，坏行 %d' % (st['rows'], st['gaps'], st['bad']))
            if not raw:
                continue
            s = raw.decode('ascii', errors='replace').strip()
            if not s:
                continue
            if s.startswith('seq'):
                # 飞控按 K1 重新开始记录时会重发表头：清空文件和统计，从头记
                f.seek(0)
                f.truncate()
                print(s, file=f)
                st = new_stats()
                have_header = True
                t0 = time.time()
                print('收到表头，重新开始记录')
                continue
            p = s.split(',')
            try:
                if len(p) != NCOL:
                    raise ValueError('列数不对')
                seq = int(float(p[0]))
                drop = int(float(p[17]))
                over = int(float(p[18]))
            except ValueError:
                if st['rows'] > 0:
                    st['bad'] += 1
                continue
            if not have_header:
                print(HEADER, file=f)
                have_header = True
            print(s, file=f)
            st['rows'] += 1
            st['last_time'] = time.time()
            if st['first'] is None:
                st['first'] = seq
            if st['last'] is not None and seq != st['last'] + 1:
                st['gaps'] += 1
                if seq > st['last']:
                    st['lost'] += seq - st['last'] - 1
            st['last'] = seq
            st['maxdrop'] = max(st['maxdrop'], drop)
            st['maxover'] = max(st['maxover'], over)
            if st['rows'] % 20 == 0:
                f.flush()
    except KeyboardInterrupt:
        print('手动结束')
    finally:
        f.close()
        ser.close()

    print('')
    print('文件: %s' % a.out)
    print('数据行数: %d，seq 断档 %d 处（共少 %d 行），坏行 %d，drop 最大 %d，overrun 最大 %d' % (
        st['rows'], st['gaps'], st['lost'], st['bad'], st['maxdrop'], st['maxover']))
    # 记录中途停止（例如误按 K1 变成暂停）：最后一行之后 2 秒以上没有新数据
    stalled = st['rows'] > 0 and (time.time() - st['last_time']) > 2.0
    # 没收到表头就开始有数据，说明飞控一直处于记录状态，计数没有清零
    no_reset = st['rows'] > 0 and st['first'] != 1
    ok = (st['rows'] > 0 and st['gaps'] == 0 and st['bad'] == 0 and st['maxdrop'] == 0
          and st['maxover'] == 0 and not stalled and not no_reset)
    if stalled:
        print('警告: 最后一行之后 %.1f 秒没有新数据，记录中途停止了（可能误按了 K1）' % (time.time() - st['last_time']))
    if no_reset:
        print('警告: 第一行 seq 是 %d，不是 1。飞控没有从“等待”开始，请先按 RST 再按 K1' % st['first'])
    if st['rows'] == 0:
        print('结果: 不合格，一行数据都没收到。检查串口号、接线、飞控是否在“记录”状态（K1 单击切换）')
    elif ok:
        print('结果: 合格')
    else:
        print('结果: 不合格，这组数据作废，请重测')


if __name__ == '__main__':
    main()
