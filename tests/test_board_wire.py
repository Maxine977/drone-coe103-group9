"""Actual-main raw serial and external observation integration, in fresh processes."""
from pathlib import Path
import subprocess
import sys
import textwrap
import unittest

ROOT=Path(__file__).resolve().parents[1]
SETUP = """
from sim.physics import Board
from groundstation.protocol import Frame,REQUEST,HELLO,POLL,EXTERNAL_POSITION
from groundstation.telemetry import decode
import struct
b=Board();b.configure(.3,.477,patch={21:1,22:0,23:100});now=0
values=[0,0,1,0,0,0,.477,101325,3.9,0,0,50,0,0,100]
def advance(count):
    global now
    for _ in range(count):
        now+=1;out=b.step(now,values,0)
        assert out[0]==0 and all(v==0 for v in out[4:8]), 'wire monitoring armed motors'
def exchange(frame):
    assert b.queue_bytes(frame.encode());advance(16)
    reply=b.read_bytes();assert len(reply)==32
    return Frame.decode(reply)
def poll(group):return decode(exchange(Frame(REQUEST,POLL,99,now,42,bytes([group]))))['values']
def external(sequence,stamp,x=0,y=0,height=477):
    return Frame(REQUEST,EXTERNAL_POSITION,sequence,stamp,42,struct.pack('<iihhHHBB',x,y,height,0,50,950,1,0))
"""

class ActualBoardWireTests(unittest.TestCase):
    def run_board(self,body):
        r=subprocess.run([sys.executable,'-X','utf8','-c',SETUP+textwrap.dedent(body)],cwd=ROOT,
                         text=True,capture_output=True,timeout=15)
        self.assertEqual(r.returncode,0,r.stdout+r.stderr)

    def test_carry_cadence_and_arm_interlock(self):
        self.run_board("""
from groundstation.protocol import SUBSCRIBE, STREAM
from research.carry100 import decode_sample
values[6]=1
advance(1600)
assert exchange(Frame(REQUEST,SUBSCRIBE,1,now,42,bytes([13,8]))).payload==bytes([5])
assert b.queue_bytes(Frame(REQUEST,SUBSCRIBE,2,now,42,bytes([13,10])).encode())
values[9:11]=[1,-1]
frames=[]
for i in range(1230):
    advance(1)
    raw=b.read_bytes()
    if raw:
        f=Frame.decode(raw)
        if f.kind==STREAM:frames.append(decode_sample(f))
assert len(frames)>=120
assert all(f.range_mm==1000 and f.age_ms<60 and f.imu for f in frames)
assert all(b.time_ms-a.time_ms==10 for a,b in zip(frames,frames[1:]))
assert (frames[100].dx-frames[0].dx)%65536==125
assert (frames[0].dy-frames[100].dy)%65536==125
b.lib.Board_Remote(0,0,0,0)
advance(10)
assert b.lib.Board_Command(1)==7
advance(900)
b.lib.Board_Remote(0,0,0,0)
advance(10)
assert b.lib.Board_Command(1)==0
""")

    def test_live_scope_timestamp_cadence_loss_stop_and_expiry(self):
        self.run_board("""
from groundstation.protocol import SUBSCRIBE,STREAM,COMMAND,RESULT
from groundstation.telemetry import unpack
assert exchange(Frame(REQUEST,HELLO,1,now,42)).payload[4]&64
def start(mode,period,seq):
    assert b.queue_bytes(Frame(REQUEST,SUBSCRIBE,seq,now,42,bytes([mode,period])).encode())
    for _ in range(16):
        advance(1)
        raw=b.read_bytes()
        if raw:
            f=Frame.decode(raw)
            if f.kind==RESULT: return f.payload
assert start(11,8,2)==bytes([5])
assert start(11,4,3)==bytes([0,11,4])
frames=[]; samples=[]
for _ in range(1200):
    values[1]=-(now+1)/2048
    advance(1)
    raw=b.read_bytes()
    if not raw:continue
    frame=Frame.decode(raw)
    assert frame.kind==STREAM and frame.session==42
    frames.append(frame)
    if frame.type==56:samples.extend(unpack(frame))
assert len(frames)==300 and [f.sequence for f in frames]==list(range(1,301))
assert len(samples)==600
assert all(row['values']['ax']==row['sample_ms'] for row in samples)
assert all(b['sample_ms']-a['sample_ms']==2 for a,b in zip(samples,samples[1:]))
assert {32,48,50,51}<=set(f.type for f in frames)
assert start(11,4,4)==bytes([0,11,4])
advance(40)
older=Frame.decode(b.read_bytes())
advance(4)
newer=Frame.decode(b.read_bytes())
assert newer.sequence>older.sequence+1
assert b.queue_bytes(Frame(REQUEST,COMMAND,1,now,42,bytes([0])).encode())
for _ in range(20):
    advance(1); raw=b.read_bytes()
    if raw and Frame.decode(raw).kind==RESULT:
        reply=Frame.decode(raw)
        assert reply.type==COMMAND and reply.payload==bytes([0])
        break
else:raise AssertionError('no STOP reply')
advance(2100); b.read_bytes(); advance(40)
assert not b.read_bytes()
assert start(3,4,5)==bytes([0,3,4])
pos=[]
for _ in range(1200):
    advance(1);raw=b.read_bytes()
    if raw and Frame.decode(raw).type==52: pos.extend(unpack(Frame.decode(raw)))
assert len(pos)==225
assert len({item['sample_ms'] for item in pos})>=150
assert start(0,0,6)==bytes([0,0,0])
advance(40); assert not b.read_bytes()
""")

    def test_bounded_input_split_bad_crc_and_resynchronization(self):
        self.run_board("""
assert b.queue_bytes(bytes([0x55])*128)
assert not b.queue_bytes(b'x')
advance(1);assert not b.read_bytes()
hello=Frame(REQUEST,HELLO,1,now,42).encode()
assert b.queue_bytes(hello[:13]);advance(16);assert not b.read_bytes()
assert b.queue_bytes(hello[13:]);advance(16)
r=Frame.decode(b.read_bytes());assert r.type==HELLO and r.payload[0]==0
bad=bytearray(Frame(REQUEST,POLL,2,now,42,bytes([51])).encode());bad[15]^=1
valid=Frame(REQUEST,POLL,3,now,42,bytes([51])).encode()
assert b.queue_bytes(b'noise'+bad+valid);advance(16)
r=Frame.decode(b.read_bytes());assert r.sequence==3 and r.type==51
assert not b.read_bytes()
""")

    def test_mailbox_drops_and_reply_backpressure_are_visible(self):
        self.run_board("""
hello=Frame(REQUEST,HELLO,1,now,42)
query=Frame(REQUEST,POLL,2,now,42,bytes([51]))
assert b.queue_bytes(hello.encode()+query.encode());advance(16)
assert Frame.decode(b.read_bytes()).type==HELLO
assert poll(45)['queue_drops']==1
# Leave first reply unread, then request another. It must remain pending,
# never overwrite the serial output boundary's unread frame.
assert b.queue_bytes(query.encode());advance(16)
second=Frame(REQUEST,POLL,3,now,42,bytes([45]))
assert b.queue_bytes(second.encode());advance(16)
r=Frame.decode(b.read_bytes());assert r.sequence==2 and r.type==51
advance(1);r=Frame.decode(b.read_bytes());assert r.sequence==3 and r.type==45
assert not b.read_bytes()
""")

    def test_external_commit_duplicates_conflicts_age_and_recovery(self):
        self.run_board("""
assert exchange(Frame(REQUEST,HELLO,1,now,42)).payload[0]==0
advance(300);assert poll(51)['horizontal_valid']==0
advance(1100);assert poll(51)['horizontal_valid']==1
q=external(1,now-40);assert exchange(q).payload[0]==0
assert poll(51)['accepted_external']==1
assert exchange(external(2,now-40,y=2000)).payload[0]==7
assert poll(51)['accepted_external']==1
assert exchange(external(3,now+200)).payload[0]==3
assert exchange(external(4,now-150)).payload[0]==3
q=external(5,now-40);first=exchange(q);assert first.payload[0]==0
assert poll(51)['accepted_external']==2
advance(160)
replay=exchange(q);assert replay==first # cached OK, not a second fusion
assert poll(51)['accepted_external']==2
assert exchange(external(5,q.time_ms,x=1)).payload[0]==4
assert exchange(external(4,now-40)).payload[0]==3
assert poll(51)['accepted_external']==2
assert exchange(external(6,now-40)).payload[0]==0
assert poll(51)['accepted_external']==3
""")

if __name__=='__main__':unittest.main()
