"""Serialized request/reply client with aircraft clock sync and exact-byte retries.

Queries never advance mutation ordering. An uncertain mutation blocks further
mutations until retried/resolved; STOP is the deliberate exception. Reconnection
must retain this object/session and pending request, and never re-arms a vehicle.
"""
from __future__ import annotations
from enum import IntEnum
import math
import secrets
import struct
from dataclasses import replace
import threading
import time
from .protocol import (Frame, wire_frame, StreamDecoder, REQUEST, RESULT, TELEMETRY, HELLO, POLL,
    COMMAND, PARAM_READ, PARAM_WRITE, PLAN_BEGIN, PLAN_POINT, PLAN_COMMIT,
    EXTERNAL_POSITION, TIME_SYNC, PLAN_READ, OPERATION_STATUS, STREAM, SUBSCRIBE)
from .mission import Mission, quantize
from .telemetry import decode as decode_telemetry, unpack, MODES, RATES

class Result(IntEnum):
    OK=0; BAD_FRAME=1; BAD_SESSION=2; STALE=3; CONFLICT=4; INVALID=5; BUSY=6
    DENIED=7; INCOMPLETE=8; QUEUED=9; IO_ERROR=10

class Command(IntEnum):
    STOP=0; ARM=1; START=2; CANCEL=3; LAND=4; SAVE=5; APPLY=6; DISCARD=7; ZERO_IMU=8; LASER_PRIMARY=9; BARO_PRIMARY=10

class Rejected(RuntimeError):
    def __init__(self, frame):
        self.frame = frame
        self.result = Result(frame.payload[0])
        super().__init__(f'{self.result.name}: type={frame.type}, sequence={frame.sequence}')

class UncertainResult(TimeoutError):
    def __init__(self, request):
        self.request = request
        super().__init__(f'No result for type={request.type}, sequence={request.sequence}; outcome unknown, retry the identical request')

def delta32(a,b): return ((a-b+0x80000000)&0xffffffff)-0x80000000

class Client:
    def __init__(self, transport, *, session=None, timeout=.12, attempts=3, clock=time.monotonic, logger=None, cancel_event=None):
        self.transport = transport; self.session = session if session is not None else secrets.randbelow(65535)+1
        if not 1<=self.session<=65535 or not .001<=timeout<=5 or not 1<=attempts<=10: raise ValueError('Invalid client options')
        self.timeout=timeout; self.attempts=attempts; self.clock=clock; self.logger=logger
        self.decoder=StreamDecoder(radio=getattr(transport,"radio",False)); self.lock=threading.RLock()
        self.query_seq=0; self.mutation_seq=0; self.external_seq=0
        self.offset=0.; self.synced_at=None; self.clock_rtt_ms=None
        self.owner=False; self.pending=None; self.async_sequence=None
        self.zero_result=None; self.zero_sequence=None
        self.cancel_event=cancel_event
        self.capabilities=0; self.on_sample=None; self.stream_sequence=None
        self.stream_frames=0; self.stream_lost=0; self.stream_duplicates=0
        self.stream_config=None; self.stream_received=None
        self.sent=0; self.retries=0; self.unmatched=0; self.last_received=None
        self.recording_error=None
        self.parameter_count=None
        self.firmware_version=None

    def _next(self, channel):
        key = channel+'_seq'; v = (getattr(self,key)+1)&0xffff; setattr(self,key,v); return v

    def aircraft_time(self): return round(self.clock()*1000+self.offset)&0xffffffff

    def _log(self, direction, data):
        if self.logger and self.recording_error is None:
            try: self.logger(direction, data)
            except Exception as e:
                # Recording is evidence, never a prerequisite for control/replies.
                # Latch the error and stop calling the failed sink.
                self.recording_error=f'{type(e).__name__}: {e}'

    def _frames(self,raw):
        self._log('rx',raw)
        for frame in self.decoder.feed(raw):
            if frame.kind!=STREAM:
                yield frame
                continue
            if frame.session!=self.session:
                self.unmatched+=1
                continue
            try: batch=unpack(frame)
            except ValueError:
                self.unmatched+=1
                continue
            if self.stream_sequence is not None:
                gap=(frame.sequence-self.stream_sequence)&65535
                if gap==0 or gap>=32768:
                    self.stream_duplicates+=1
                    continue
                self.stream_lost+=gap-1
            self.stream_sequence=frame.sequence
            self.stream_frames+=1; self.stream_received=self.clock()
            if self.on_sample:
                for item in batch: self.on_sample(item)

    def receive_stream(self,timeout=0):
        with self.lock:
            raw=self.transport.read(timeout)
            if raw:
                for _ in self._frames(raw): self.unmatched+=1

    def subscribe(self,mode='overview',rate=50):
        if mode not in MODES or (rate!=0 and rate not in RATES) or (MODES.index(mode)>=8 and rate!=250):
            raise ValueError('Invalid stream mode or rate')
        payload=bytes([MODES.index(mode),1000//rate if rate else 0])
        with self.lock:
            r=self._check(self.query(SUBSCRIBE,payload))
            if r.payload[1:]!=payload: raise ValueError('Invalid subscription echo')
            if self.stream_config!=payload or self.stream_received is None or self.clock()-self.stream_received>=1.5:
                self.stream_sequence=None
            self.stream_config=payload if rate else None

    def _exchange(self, q):
        data=q.encode()
        for attempt in range(self.attempts):
            if self.cancel_event and self.cancel_event.is_set(): raise RuntimeError('Operation interrupted by STOP request')
            if attempt: self.retries+=1
            # Timestamp and sequence stay unchanged even across timeout retries.
            self._log('tx',wire_frame(data, self.decoder.radio)); self.sent+=1; self.transport.write(data)
            deadline=time.monotonic()+self.timeout
            while time.monotonic()<deadline:
                if self.cancel_event and self.cancel_event.is_set(): raise RuntimeError('Operation interrupted by STOP request')
                raw=self.transport.read(max(0,deadline-time.monotonic()))
                if not raw: continue
                matched = None
                for r in self._frames(raw):
                    expected=(r.kind==RESULT and r.type==q.type) or (
                        q.type==POLL and r.kind==TELEMETRY and r.type==q.payload[0])
                    if r.session==q.session and r.sequence==q.sequence and expected and matched is None:
                        matched=r
                    else: self.unmatched+=1
                if matched is not None:
                    self.last_received=time.monotonic(); return matched
        raise UncertainResult(q)

    @staticmethod
    def _check(r, allowed=(Result.OK,)):
        if r.kind!=RESULT or not r.payload or r.payload[0] not in set(Result):
            raise ValueError('Malformed command result')
        if r.payload[0] not in allowed: raise Rejected(r)
        return r

    def query(self, type_, payload=b''):
        with self.lock:
            q=Frame(REQUEST,type_,self._next('query'),self.aircraft_time(),self.session,payload)
            return self._exchange(q)

    def hello(self):
        with self.lock:
            r=self._check(self.query(HELLO), (Result.OK,Result.BUSY))
            if len(r.payload)!=8 or r.payload[1]!=1: raise ValueError('Incompatible Hello response')
            if r.payload[3] not in (83,87): raise ValueError('Unsupported firmware parameter catalogue')
            self.parameter_count=r.payload[3]
            self.capabilities,release=struct.unpack_from('<HH',r.payload,4)
            self.firmware_version=f'{release>>12}.{release>>8&15}.{release&255}' if release else None
            self.owner=r.payload[0]==Result.OK
            return dict(owner=self.owner,version=r.payload[1],max_waypoints=r.payload[2],parameters=r.payload[3],
                        capabilities=self.capabilities,firmware_version=self.firmware_version)

    def synchronize(self, samples=3):
        if not 1<=samples<=10: raise ValueError('Clock sync requires 1..10 samples')
        with self.lock:
            best=None
            for _ in range(samples):
                start=self.clock()*1000
                q=Frame(REQUEST,TIME_SYNC,self._next('query'),round(start)&0xffffffff,self.session)
                r=self._check(self._exchange(q)); end=self.clock()*1000
                if len(r.payload)!=13: raise ValueError('Invalid time sync response')
                echo,received,sent=struct.unpack_from('<III',r.payload,1)
                if echo!=q.time_ms or delta32(sent,received)<0: raise ValueError('Invalid time sync echo')
                rtt=end-start-delta32(sent,received)
                offset=delta32(received,round(start)&0xffffffff)-rtt/2
                if best is None or rtt<best[0]: best=(rtt,offset)
            if best[0]>100 or best[0]<-2: raise RuntimeError('Clock uncertainty too high for control; monitor only')
            self.clock_rtt_ms,self.offset=best; self.synced_at=self.clock()
            return dict(rtt_ms=self.clock_rtt_ms,offset_ms=self.offset)

    def _clock_ready(self):
        if self.synced_at is None or self.clock()-self.synced_at>10: self.synchronize()

    def mutate(self, type_, payload, *, stop=False):
        with self.lock:
            if not self.owner: raise RuntimeError('No command session; Hello may claim ownership only while stopped')
            if (self.pending is not None or self.async_sequence is not None) and not stop:
                raise RuntimeError('Resolve the outstanding operation before another mutation')
            self._clock_ready()
            q=Frame(REQUEST,type_,self._next('mutation'),self.aircraft_time(),self.session,payload)
            if type_==COMMAND and payload==bytes([Command.ZERO_IMU]):
                self.zero_sequence=q.sequence
                self.zero_result='UNKNOWN'
            self.pending=q
            # On I/O error or timeout leave the exact request available for retry.
            r=self._exchange(q)
            self.pending=None
            if q.sequence==self.zero_sequence and type_==COMMAND and payload==bytes([Command.ZERO_IMU]):
                self.zero_result=Result(r.payload[0]).name
            self._check(r,(Result.OK,Result.QUEUED))
            if r.payload[0]==Result.QUEUED: self.async_sequence=q.sequence
            return r

    def retry_pending(self):
        with self.lock:
            if self.pending is None: raise RuntimeError('No unresolved request')
            req=self.pending
            r=self._exchange(req); self.pending=None
            if req.type==COMMAND and req.payload==bytes([Command.ZERO_IMU]):
                self.zero_result=Result(r.payload[0]).name
            self._check(r,(Result.OK,Result.QUEUED))
            if r.payload[0]==Result.QUEUED: self.async_sequence=r.sequence
            return r

    def operation_status(self):
        with self.lock:
            if self.async_sequence is None: raise RuntimeError('No asynchronous operation')
            sequence=self.async_sequence
            r=self.query(OPERATION_STATUS,struct.pack('<H',sequence))
            if len(r.payload)!=3 or struct.unpack_from('<H',r.payload,1)[0]!=sequence: raise ValueError('Malformed operation status')
            if sequence==self.zero_sequence and self.zero_result=='QUEUED':
                self.zero_result=Result(r.payload[0]).name
            if r.payload[0]!=Result.QUEUED: self.async_sequence=None
            self._check(r,(Result.OK,Result.QUEUED))
            return Result(r.payload[0])

    def command(self, command):
        command=Command(command)
        return self.mutate(COMMAND,bytes([command]),stop=command==Command.STOP)

    def poll(self, group):
        r=self.query(POLL,bytes([group]))
        if r.kind==RESULT: self._check(r)
        return decode_telemetry(r)

    def parameter_catalog(self):
        from .parameters import CATALOG
        return CATALOG[:self.parameter_count] if self.parameter_count is not None else CATALOG

    def validate_parameter_ids(self, ids):
        supported={p['id'] for p in self.parameter_catalog()}
        if any(type(id_) is not int or id_ not in supported for id_ in ids):
            raise ValueError('Parameter ID unsupported by connected firmware')

    def read_parameter(self, id_, pending=False):
        self.validate_parameter_ids([id_])
        r=self._check(self.query(PARAM_READ,struct.pack('<HB',id_,int(pending))))
        if len(r.payload)!=8: raise ValueError('Malformed parameter reply')
        id_returned,bank,value=struct.unpack_from('<HBf',r.payload,1)
        if (id_returned,bank)!=(id_,int(pending)) or not math.isfinite(value): raise ValueError('Parameter reply mismatch')
        return value

    def stage_parameter(self, id_, value):
        self.validate_parameter_ids([id_])
        if not math.isfinite(value): raise ValueError('Parameter must be finite')
        return self.mutate(PARAM_WRITE,struct.pack('<Hf',id_,value))

    def stage_calibration(self, report):
        from .calibration import validate_report
        patch=validate_report(report)
        with self.lock:
            for id_,value in patch.items():self.stage_parameter(id_,value)
            for id_,value in patch.items():
                actual=self.read_parameter(id_,True)
                if not math.isclose(actual,value,rel_tol=2e-6,abs_tol=1e-8):raise ValueError(f'Calibration readback mismatch for {id_}')
        return dict(kind=report['kind'],staged=len(patch),applied=False,activation='disabled')

    def _fixed_arrival(self):
        if self.firmware_version and tuple(map(int,self.firmware_version.split('.'))) < (1,0,16):
            return (.4 if self.firmware_version=='1.0.15' else .15,.05)
        return None

    def read_mission(self):
        with self.lock:
            r=self._check(self.query(PLAN_READ,b'\xff'))
            if len(r.payload) not in (17,18): raise ValueError('Malformed mission header')
            header=r.payload[1:-2]; checksum=struct.unpack_from('<H',r.payload,-2)[0]
            if not 1<=header[0]<=16: raise ValueError('Invalid mission count')
            points=[]
            for index in range(header[0]):
                p=self._check(self.query(PLAN_READ,bytes([index])))
                if len(p.payload)!=12: raise ValueError('Malformed mission point')
                points.append(p.payload[1:])
            plan=Mission.from_wire(header,points)
            if plan.checksum()!=checksum: raise ValueError('Mission changed during readback or CRC mismatch')
            fixed=self._fixed_arrival()
            if fixed:
                # Older firmware hard-coded the tolerances outside the plan.
                plan=replace(plan,arrival_radius=fixed[0],arrival_speed=fixed[1])
            return plan

    def upload_mission(self, plan: Mission):
        with self.lock:
            # Validate quantized values too, before changing the staging bank.
            fixed=self._fixed_arrival()
            if fixed and (plan.arrival_radius,plan.arrival_speed)!=fixed:
                raise ValueError('修改到点偏差或速度需要飞控固件 1.0.16 或更高版本')
            wire_plan=replace(plan,arrival_radius=.4,arrival_speed=.1) if fixed else plan
            header=wire_plan.header(); points=[plan.point(i) for i in range(len(plan.waypoints))]
            canonical=Mission.from_wire(header,points); checksum=canonical.checksum()
            if canonical.speed>self.read_parameter(2)+1e-5 or canonical.acceleration>self.read_parameter(3)+1e-5:
                raise ValueError('Mission exceeds active speed/acceleration limits')
            self.mutate(PLAN_BEGIN,header)
            for p in points: self.mutate(PLAN_POINT,p)
            r=self.mutate(PLAN_COMMIT,struct.pack('<H',checksum))
            if len(r.payload)!=3 or struct.unpack_from('<H',r.payload,1)[0]!=checksum: raise ValueError('Commit CRC mismatch')
            actual=self.read_mission()
            if fixed:
                canonical=replace(canonical,arrival_radius=fixed[0],arrival_speed=fixed[1])
            if actual.canonical()!=canonical.canonical(): raise ValueError('Committed mission readback mismatch')
            return actual

    def external_position(self, x,y,height, *, sample_ms, sigma=.05, quality=.9, yaw_deg=None):
        with self.lock:
            if not self.owner: raise RuntimeError('External observations require command ownership')
            if not .01<=sigma<=1 or not .6<=quality<=1: raise ValueError('External quality/sigma out of range')
            if yaw_deg is not None and not -180<=yaw_deg<=180: raise ValueError('Yaw outside -180..180 deg')
            payload=struct.pack('<iihhHHBB',quantize(x,1000),quantize(y,1000),quantize(height,1000),
                quantize(yaw_deg or 0,100),quantize(sigma,1000),quantize(quality,1000),3 if yaw_deg is not None else 1,0)
            q=Frame(REQUEST,EXTERNAL_POSITION,self._next('external'),sample_ms&0xffffffff,self.session,payload)
            return self._check(self._exchange(q))

    def reconnect(self, transport):
        with self.lock:
            self.stream_sequence=self.stream_received=self.stream_config=None
            old=self.transport; self.transport=transport; self.decoder=StreamDecoder(radio=getattr(transport,"radio",False)); self.synced_at=None
            try: old.close()
            except OSError: pass # already detached; the replacement remains owned
            # Preserve session, ordering and pending operation. No automatic start/retry.
            hello=self.hello(); self.synchronize(); return hello

    def close(self):
        with self.lock: self.transport.close()
