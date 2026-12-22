"""Stopped-board hand carry over USB V2. Subscribe only, never arm."""
import argparse
import csv
import json
import math
import secrets
import struct
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path
from statistics import median
from typing import NamedTuple

from groundstation.protocol import Frame, REQUEST, RESULT, STREAM, SUBSCRIBE, StreamDecoder
from groundstation.transport import SerialTransport

ROUTE = ((0, 0), (5, 0), (5, 3.5), (0, 3.5), (0, 0))


class Sample(NamedTuple):
    time_ms: int
    sequence: int
    x_mm: int
    y_mm: int
    range_mm: int
    dx: int
    dy: int
    roll_dps: float
    pitch_dps: float
    yaw_deg: float
    age_ms: int
    squal_floor: int
    horizontal: bool
    imu: bool


def decode_sample(frame):
    if frame.kind != STREAM or frame.type != 62 or len(frame.payload) != 18:
        raise ValueError('需要第 62 组手持快照')
    x, y, h, dx, dy, gx, gy, yaw, age, flags = struct.unpack('<hhHHHhhhBB', frame.payload)
    return Sample(frame.time_ms, frame.sequence, x, y, h, dx, dy, gx/100, gy/100, yaw/100,
                  age, flags & 252, bool(flags & 1), bool(flags & 2))


def center(samples):
    return tuple(median(a[i] for a in samples) for i in (2, 3))


class Route:
    def __init__(self, min_progress=.60, face_legs=False):
        self.face_legs = face_legs
        self.turns = []
        self.aligned_since = None
        if not 0 < min_progress <= 1:
            raise ValueError('进度比例必须在 (0, 1] 内')
        self.min_progress = min_progress
        self.window = deque()
        self.points = []
        self.previous = None
        self.lost = 0
        self.gaps = []
        self.samples = 0
        self.first = None
        self.moving = False

    def push(self, s):
        if self.previous:
            elapsed = s.time_ms - self.previous.time_ms
            step = (s.sequence - self.previous.sequence) & 65535
            if not step and not elapsed:
                return
            if elapsed <= 0:
                raise RuntimeError('飞控时钟回退，请重新采集')
            if not step or elapsed != 10*step:
                self.gaps.append(dict(before=self.previous.time_ms, after=s.time_ms,
                                      previous_seq=self.previous.sequence, sequence=s.sequence))
                step = max(1,round(elapsed/10))
            self.lost += step-1
            # A renewed subscription may restart sequence numbers while the
            # board clock and estimator keep running. Bound the actual gap.
            if elapsed > 150:
                self.window.clear()
                self.aligned_since = None
        else:
            self.first = s.time_ms
        self.previous = s
        self.samples += 1
        if not (s.horizontal and s.imu and s.age_ms <= 100 and 750 <= s.range_mm <= 1250
                and min(s.x_mm, s.y_mm) > -32768):
            self.window.clear()
            self.aligned_since = None
            return
        i = len(self.points)
        if self.face_legs and i and len(self.turns)<i:
            dx,dy = (u-v for u,v in zip(ROUTE[i], ROUTE[i-1]))
            desired = self.points[0]['yaw_deg'] + math.degrees(math.atan2(dy,dx))
            if abs((s.yaw_deg-desired+180)%360-180)>6:
                self.aligned_since = None
                return
            if self.aligned_since is None:
                self.aligned_since = s.time_ms
            if s.time_ms-self.aligned_since < 200:
                return
            self.turns.append(dict(leg=i,time_ms=s.time_ms,yaw_deg=s.yaw_deg,
                                   xy_mm=[s.x_mm,s.y_mm]))
            self.aligned_since = None
        if i and not self.moving:
            last = self.points[-1]['xy_mm']
            # Require progress along the expected leg, without snapping the
            # measurement to the marked endpoint or judging its accuracy.
            length = math.dist(ROUTE[i], ROUTE[i-1])
            along = sum((a-b)*(u-v) for a, b, u, v in
                        zip((s.x_mm, s.y_mm), last, ROUTE[i], ROUTE[i-1])) / length
            if along < 1000*self.min_progress*length:
                return
            self.moving = True
        w = self.window
        w.append(s)
        duration = 1500 if not i else 5000
        while w and s.time_ms-w[0].time_ms > duration:
            w.popleft()
        # Gate the audible cue on sufficient evidence of a hold. Report
        # radio completeness separately, without synthesizing any samples.
        if s.time_ms-w[0].time_ms < duration-50 or len(w) < duration*.055:
            return
        # Reject movement, including a slow pass through the target.
        if any(max(a[j] for a in w)-min(a[j] for a in w) > width
               for j, width in ((2, 180), (3, 180), (4, 160))):
            return
        xy = center(w)
        origin = self.points[0]['xy_mm'] if i else xy
        point = dict(index=i, target_m=ROUTE[i], start_ms=w[0].time_ms, end_ms=s.time_ms,
                     yaw_deg=s.yaw_deg,
                     xy_mm=xy, laser_mm=median(a.range_mm for a in w), samples=len(w),
                     window_hz=1000*(len(w)-1)/(s.time_ms-w[0].time_ms),
                     estimate_minus_marker_mm=[a-b-1000*u for a,b,u in zip(xy,origin,ROUTE[i])])
        self.points.append(point)
        self.moving = False
        w.clear()
        return point

    def summary(self):
        span = self.previous.time_ms-self.first if self.previous else 0
        return dict(points=self.points, complete=len(self.points)==len(ROUTE),
                    min_progress=self.min_progress,face_legs=self.face_legs,turns=self.turns,
                    received=self.samples, lost=self.lost, gaps=self.gaps,
                    received_hz=1000*(self.samples-1)/span if span else 0)


def cue(index):
    import winsound
    if index <= 0:
        winsound.Beep(1200, 450)
    elif index == 4:
        for freq in (1400, 1000, 700):
            winsound.Beep(freq, 130)
    else:
        winsound.Beep(1500, 180)


def record(link, folder, sound=cue, seconds=240, min_progress=.60, face_legs=False):
    route = Route(min_progress,face_legs)
    decoder = StreamDecoder(radio=link.radio)
    session = secrets.randbelow(65535)+1
    seq = 0
    start = last = time.monotonic()
    renew = start
    print('请在原点平抬到约 1 m，听到长音后开始移动。', flush=True)
    try:
        with (folder/'samples.csv').open('x', newline='', encoding='utf8') as f:
            writer = csv.writer(f)
            writer.writerow(Sample._fields)
            while len(route.points) < len(ROUTE):
                now = time.monotonic()
                if now-start > seconds:
                    raise RuntimeError('采集超时，已保留数据')
                if now-last > (5 if route.samples else 10):
                    raise RuntimeError('未收到手持快照，请检查固件、停机状态和连接')
                if now >= renew:
                    seq += 1
                    link.write(Frame(REQUEST,SUBSCRIBE,seq,0,session,bytes([13,10])).encode())
                    renew = now+.29
                for frame in decoder.feed(link.read(.02)):
                    if frame.session != session:
                        continue
                    if frame.kind == RESULT and frame.type == SUBSCRIBE:
                        if frame.payload != bytes([0,13,10]):
                            raise RuntimeError('订阅被拒绝，请确认 1.0.30 已停机且地面站已断开')
                        continue
                    s = decode_sample(frame)
                    last = time.monotonic()
                    writer.writerow(s)
                    turns = len(route.turns)
                    point = route.push(s)
                    if len(route.turns)>max(1,turns):
                        print('已对准，沿下一段移动',flush=True)
                        sound(-1)
                    if route.samples % 100 == 0:
                        f.flush()
                        print(f'激光 {s.range_mm} mm，水平有效 {s.horizontal}，'
                              f'已收 {route.samples}，漏帧 {route.lost}', flush=True)
                    if point:
                        f.flush()
                        print('已记录',point,flush=True)
                        sound(point['index'])
                        if len(route.points)==len(ROUTE):
                            break
    finally:
        summary = route.summary()
        summary.update(bad_frames=decoder.bad, profile=link.profile)
        (folder/'summary.json').write_text(json.dumps(summary,indent=2),encoding='utf8')
        print('数据保存在',folder,'实收 Hz',round(summary['received_hz'],2),flush=True)
        if seq:
            link.write(Frame(REQUEST,SUBSCRIBE,seq+1,0,session,bytes([0,0])).encode())
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('port',nargs='?',default='COM8')
    p.add_argument('--face-legs',action='store_true',help='短音后手动右转 90°，长音后继续移动')
    p.add_argument('--min-progress',type=float,default=.60,
                   help='手持报点要求的最小航段进度比例，默认 0.60')
    p.add_argument('--profile',choices=['nrf-v2','uart-raw32'],default='nrf-v2')
    args = p.parse_args()
    folder = Path('build')/datetime.now().strftime('carry100-%Y%m%d-%H%M%S')
    folder.mkdir(parents=True,exist_ok=False)
    link = SerialTransport(args.port,profile=args.profile)
    try:
        # Keep draining the USB bridge during the long start tone.
        with ThreadPoolExecutor(max_workers=1) as audio:
            pending = []
            def signal(index):
                if pending:
                    pending.pop().result()
                pending.append(audio.submit(cue, index))
            record(link,folder,signal,min_progress=args.min_progress,face_legs=args.face_legs)
            if pending:
                pending.pop().result()
    finally:
        link.close()


if __name__ == '__main__':
    main()
