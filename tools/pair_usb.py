"""Read the CH340 USB V2 radio or match it to the firmware's Pair.h."""
import argparse
from pathlib import Path
import re
import time

PAIR = Path(__file__).resolve().parents[1] / 'work/自主飞行程序/User/Pair.h'
RATES = (4800, 9600, 14400, 19200, 38400, 57600, 115200)


def target():
    text = PAIR.read_text(encoding='utf8')
    channel = int(re.search(r'#define G9_RF_CH (\d+)', text)[1])
    addr = re.search(r'#define G9_PC_ADDR \{([^}]+)\}', text)[1]
    octets = bytes(int(x, 16) for x in addr.split(','))
    if len(octets) != 5 or not 1 <= channel <= 82:
        raise ValueError('Check Pair.h channel and address')
    return dict(TXA=octets, RXA=octets, FREQ=2400 + channel, CRC=16, RATE=3, BAUD=115200)


def parse(raw):
    text = re.sub(r'\s+', '', raw.decode('gb18030', 'replace')).replace('：', ':')
    def get(pattern):
        match = re.search(pattern, text, re.I)
        if not match:
            raise ValueError('Incomplete USB V2 AT? response')
        return match[1]

    def addr(label):
        val = get(label + r':((?:0x[0-9a-f]{2},){4}0x[0-9a-f]{2})')
        return bytes(int(x, 16) for x in val.split(','))

    rate = get(r'传输速率:(250K|1M|2M)bps').upper()
    get(r'发射功率:(0)dBm')
    return dict(TXA=addr('目标地址'), RXA=addr('本地接收地址0'),
                FREQ=2000 + int(get(r'通讯频率:2\.(\d{3})GHz')),
                CRC=int(get(r'校验(?:模式|方式):(8|16)位CRC')),
                RATE=('250K','1M','2M').index(rate) + 1, BAUD=int(get(r'波特率:(\d+)')))


def command(key, val):
    if key in ('TXA', 'RXA'):
        val = ','.join(f'0x{x:02X}' for x in val)
    elif key == 'FREQ':
        val = f'2.{val - 2000:03d}G'
    elif key == 'BAUD':
        val = RATES.index(val) + 1
    return f'AT+{key}={val}'


def exchange(port, cmd):
    time.sleep(.08)
    port.reset_input_buffer()
    msg = cmd.encode('ascii')
    if port.write(msg) != len(msg):
        raise OSError('Short AT write')
    port.flush()
    return port.read(512)


def query(port):
    raw = exchange(port, 'AT?')
    print(raw.decode('gb18030', 'replace').strip())
    cfg = parse(raw)
    if cfg['BAUD'] != port.baudrate:
        raise ValueError('UART baud mismatch')
    return cfg


def main():
    import serial
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('port')
    ap.add_argument('--baud', type=int, choices=RATES, default=115200)
    ap.add_argument('--apply', action='store_true')
    args = ap.parse_args()
    port = serial.Serial(None, args.baud, timeout=max(.35, 3000 / args.baud), write_timeout=.5)
    port.dtr = port.rts = False
    port.port = args.port
    with port:
        cfg = query(port)
        want = target()
        for key, val in want.items():
            if cfg[key] == val:
                continue
            cmd = command(key, val)
            print(cmd)
            if args.apply:
                exchange(port, cmd)
                if key == 'BAUD':
                    port.baudrate = val
        if args.apply and query(port) != want:
            raise SystemExit('Readback mismatch. Check module settings above.')
        if cfg == want or args.apply:
            print('Verified against Pair.h')


if __name__ == '__main__':
    main()
