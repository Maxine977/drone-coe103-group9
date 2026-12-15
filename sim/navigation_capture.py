"""Bounded host-only snapshots of actual-main navigation calls, not MCU timing."""
import ctypes as C
import csv
import hashlib
import json
from pathlib import Path
import struct
import sys

RECORD_BYTES=5620
HEADER=struct.Struct('<13I')
MAX_BYTES=192*1024*1024

def file_hash(path):
    digest=hashlib.sha256()
    with Path(path).open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):digest.update(chunk)
    return digest.hexdigest()


def decode_record(raw):
    if len(raw)!=RECORD_BYTES:raise ValueError('Truncated navigation record')
    keys=('now','ordinal','accepted','inputs','positions','replays','object_bytes','optical_bytes','x_offset','y_offset','replay_offset','parent','version')
    meta=dict(zip(keys,HEADER.unpack_from(raw)))
    if (meta['object_bytes'],meta['optical_bytes'],meta['version'])!=(2768,32,1) or meta['accepted'] not in (0,1):raise ValueError('Unsupported navigation record')
    if not meta['ordinal'] or meta['inputs']>40 or meta['positions']>8 or meta['replays']>11 or meta['parent'] not in (1,3):raise ValueError('Invalid navigation trace bounds')
    if not (meta['x_offset']+732<=2768 and meta['y_offset']+732<=2768 and meta['replay_offset']+4<=732):raise ValueError('Invalid native layout')
    return meta,raw[52:2820],raw[2820:2852],raw[2852:]


class NavigationCapture:
    def __init__(self,board,directory):
        if sys.byteorder!='little':raise ValueError('Native capture requires little-endian host')
        self.board=board;self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True)
        self.lib=board.lib
        self.lib.Board_NavTraceEnable.argtypes=[C.c_uint8];self.lib.Board_NavTraceEnable.restype=C.c_int
        self.lib.Board_NavTraceRead.argtypes=[C.POINTER(C.c_uint8),C.c_uint32];self.lib.Board_NavTraceRead.restype=C.c_int
        self.lib.Board_NavTraceStatus.argtypes=[C.POINTER(C.c_uint32)]
        self.raw=(C.c_uint8*RECORD_BYTES)();self.status=(C.c_uint32*8)()
        self.records=self.batches=self.host_dropped=self.native_dropped=0
        self.maximum_fusions=self.maximum_replays=self.maximum_positions=self.combined_batches=0
        self.closed=False;self.failed=False

    def __enter__(self):
        self.binary=(self.directory/'fusions.bin').open('wb')
        try:self.steps=(self.directory/'steps.csv').open('w',newline='',encoding='utf-8')
        except BaseException:self.binary.close();raise
        self.writer=csv.writer(self.steps)
        self.writer.writerow(('time_ms','predict_calls','external_calls','observe_calls','fuse_calls','captured','accepted','maximum_replays','dropped_total'))
        if not self.lib.Board_NavTraceEnable(1):self.binary.close();self.steps.close();raise RuntimeError('Could not enable native navigation capture')
        return self

    def after(self,now):
        self.lib.Board_NavTraceStatus(self.status)
        enabled,time,predict,external,observe,fusions,dropped,pending=self.status
        if not enabled or time!=now:raise ValueError('Navigation capture clock mismatch')
        accepted=maximum=captured=0
        while True:
            count=self.lib.Board_NavTraceRead(self.raw,RECORD_BYTES)
            if not count:break
            raw=bytes(self.raw[:count]);meta,_,_,_=decode_record(raw)
            if meta['now']!=now:raise ValueError('Undrained record from an earlier virtual tick')
            captured+=1;accepted+=meta['accepted'];maximum=max(maximum,meta['replays'])
            self.maximum_positions=max(self.maximum_positions,meta['positions'])
            if (self.records+1)*RECORD_BYTES<=MAX_BYTES:self.binary.write(raw);self.records+=1
            else:self.host_dropped+=1
        if captured!=pending or captured>fusions:raise ValueError('Inconsistent native record count')
        if predict or external or observe or fusions:
            self.writer.writerow((now,predict,external,observe,fusions,captured,accepted,maximum,dropped));self.batches+=1
        self.maximum_fusions=max(self.maximum_fusions,fusions);self.maximum_replays=max(self.maximum_replays,maximum)
        self.native_dropped=dropped;self.combined_batches+=int(bool(external and fusions))

    def __exit__(self,exception_type,*args):
        self.failed=exception_type is not None
        self.lib.Board_NavTraceEnable(0);self.binary.close();self.steps.close();self.closed=True

    def summary(self):
        if not self.closed:raise RuntimeError('Capture must be closed before hashing')
        root=Path(__file__).resolve().parents[1]
        sources=('CMakeLists.txt','sim/board.c','sim/nav_trace.h','sim/navigation_capture.py','research/nav_trace.cpp',
                 'work/自主飞行程序/User/Core/DelayedHorizontal.cpp','work/自主飞行程序/User/Core/DelayedAxis.cpp')
        report=dict(schema='g9.navigation_capture.v1',enabled=True,hardware_tested=False,record_bytes=RECORD_BYTES,
            records=self.records,batches=self.batches,native_dropped=self.native_dropped,host_dropped=self.host_dropped,
            complete=not(self.native_dropped or self.host_dropped or self.failed),capture_failed=self.failed,maximum_fusions_per_tick=self.maximum_fusions,
            maximum_shared_replay_steps=self.maximum_replays,maximum_retained_positions=self.maximum_positions,
            batches_with_external_and_fusion=self.combined_batches,
            binary_sha256=hashlib.sha256(self.board.path.read_bytes()).hexdigest(),
            source_sha256={name:hashlib.sha256((root/name).read_bytes()).hexdigest() for name in sources},
            files={name:file_hash(self.directory/name) for name in ('fusions.bin','steps.csv')},
            limitation='Virtual actual-main call order and fusion snapshots only; no target time, peripherals or ISR scheduling delay model.')
        (self.directory/'manifest.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
        return report
