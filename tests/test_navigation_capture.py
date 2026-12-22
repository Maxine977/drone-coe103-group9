import json
from pathlib import Path
import subprocess
import sys
import textwrap
import unittest
from sim.navigation_capture import decode_record,RECORD_BYTES

ROOT=Path(__file__).resolve().parents[1]
SETUP='''
import ctypes as C,hashlib,json,tempfile
from sim.physics import Board
from sim.navigation_capture import NavigationCapture,decode_record,RECORD_BYTES
b=Board();b.configure(.3,.477,patch={21:1,22:0,23:100});now=0
values=[0,0,1,0,0,0,.477,101325,3.9,0,0,50,0,0,100]
b.lib.Board_NavTraceRead.argtypes=[C.POINTER(C.c_uint8),C.c_uint32]
b.lib.Board_NavTraceStatus.argtypes=[C.POINTER(C.c_uint32)]
buffer=(C.c_uint8*RECORD_BYTES)();status=(C.c_uint32*8)()
digest=hashlib.sha256()
def advance(count,capture=None):
 global now
 for _ in range(count):
  now+=1;out=b.step(now,values,0)
  assert out[0]==0 and not any(out[4:8])
  digest.update(bytes(b.output))
  if capture:capture.after(now)
'''


class NavigationCaptureTests(unittest.TestCase):
    def run_board(self,body):
        r=subprocess.run([sys.executable,'-X','utf8','-c',SETUP+textwrap.dedent(body)],cwd=ROOT,capture_output=True,text=True,timeout=20)
        self.assertEqual(r.returncode,0,r.stdout+r.stderr);return r.stdout.strip()

    def test_native_ring_backpressure_and_disable(self):
        self.run_board('''
assert b.lib.Board_NavTraceEnable(1)==1
advance(1800);b.lib.Board_NavTraceStatus(status)
assert status[6]>0 and status[7]==4
assert b.lib.Board_NavTraceRead(buffer,RECORD_BYTES-1)==0
records=[]
for _ in range(4):
 assert b.lib.Board_NavTraceRead(buffer,RECORD_BYTES)==RECORD_BYTES
 meta,before,optical,after=decode_record(bytes(buffer));records.append(meta)
 assert meta['now']%8==7 and meta['accepted']==1
 assert len(before)==len(after)==2768 and len(optical)==32
assert all(a['now']<z['now'] for a,z in zip(records,records[1:]))
assert b.lib.Board_NavTraceRead(buffer,RECORD_BYTES)==0
advance(8);assert b.lib.Board_NavTraceRead(buffer,RECORD_BYTES)==RECORD_BYTES
assert b.lib.Board_NavTraceEnable(0)==1
advance(16);b.lib.Board_NavTraceStatus(status)
assert status[0]==0 and status[7]==0 and b.lib.Board_NavTraceRead(buffer,RECORD_BYTES)==0
''')

    def test_drained_capture_preserves_all_board_outputs(self):
        baseline=self.run_board('advance(1800);print(digest.hexdigest())')
        captured=self.run_board('''
with tempfile.TemporaryDirectory() as directory:
 with NavigationCapture(b,directory) as capture:advance(1800,capture)
 report=capture.summary()
 assert report['complete'] and report['records']>30 and report['maximum_fusions_per_tick']==1
 assert report['maximum_shared_replay_steps']<=11 and report['native_dropped']==report['host_dropped']==0
print(digest.hexdigest())
''')
        self.assertEqual(baseline,captured)

    def test_invalid_record_rejected(self):
        for raw in (b'',b'\0'*RECORD_BYTES,b'\0'*(RECORD_BYTES-1)):
            with self.assertRaises(ValueError):decode_record(raw)

    def test_interrupted_capture_cannot_advertise_completion(self):
        self.run_board('''
from research.arm_navigation_workload import select_batches
from pathlib import Path
with tempfile.TemporaryDirectory() as directory:
 try:
  with NavigationCapture(b,directory) as capture:
   advance(300,capture)
   raise RuntimeError('deliberate test interruption')
 except RuntimeError:pass
 report=capture.summary();assert report['capture_failed'] and not report['complete']
 try:select_batches(Path(directory),2)
 except ValueError:pass
 else:raise AssertionError('partial capture accepted')
''')
