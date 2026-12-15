"""Synthetic external observations through the actual main's serial boundary.

This rig owns a separate observation session, not the aircraft controls. It never
uses estimated position as a reference and never calls FC_External directly.
"""
from __future__ import annotations
from dataclasses import asdict,dataclass
import hashlib
import heapq
import json
import math
from pathlib import Path
import struct
import numpy as np
from groundstation.protocol import Frame,REQUEST,RESULT,TELEMETRY,HELLO,POLL,EXTERNAL_POSITION
from groundstation.client import Result
from groundstation.telemetry import decode

@dataclass(frozen=True)
class ReferenceOptions:
    enabled: bool=False
    period_ms: int=40
    latency_ms: int=40
    jitter_ms: int=0
    sigma_m: float=.02
    drop_start_s: float|None=None
    drop_seconds: float=0
    outlier_at_s: float|None=None

    def validate(self):
        if type(self.enabled) is not bool:raise ValueError('Reference enable must be boolean')
        if type(self.period_ms) is not int or not 8<=self.period_ms<=1000:raise ValueError('Reference period must be 8..1000ms')
        if type(self.latency_ms) is not int or not 0<=self.latency_ms<=200:raise ValueError('Reference latency must be 0..200ms')
        if type(self.jitter_ms) is not int or not 0<=self.jitter_ms<=min(100,self.latency_ms):raise ValueError('Reference jitter exceeds latency or 100ms')
        if not math.isfinite(self.sigma_m) or not .01<=self.sigma_m<=1:raise ValueError('Reference sigma must be .01..1m')
        if not math.isfinite(self.drop_seconds) or not 0<=self.drop_seconds<=600:raise ValueError('Invalid reference dropout duration')
        for value in (self.drop_start_s,self.outlier_at_s):
            if value is not None and (not math.isfinite(value) or not 0<=value<=600):raise ValueError('Invalid reference fault time')
        if (self.drop_start_s is None)!=(self.drop_seconds==0):raise ValueError('Reference dropout needs both start and positive duration')
        return self

class ReferenceLink:
    capacity=64
    def __init__(self,board,options,seed,log):
        self.board=board;self.options=options.validate();self.rng=np.random.default_rng(seed^0x3905)
        self.log=log;self.path=Path(log.name);self.session=4242
        self.started=self.connected=False;self.pending=None;self.queue=[]
        self.external_seq=0;self.query_seq=1;self.next_poll=0;self.outlier_used=False
        self.generated=self.source_dropped=self.queue_dropped=self.maximum_queue=0
        self.sent=self.accepted=self.timeouts=self.outliers=0;self.rejected={};self.reply_age_min=self.reply_age_max=None
        self.polls=0;self.navigation=None
        self._record(dict(schema='g9.synthetic_reference_wire.v1',source='six-DOF model truth in initial-heading field frame',
                          source_is_measured=False,options=asdict(options),seed=seed))

    def _record(self,row):self.log.write(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n')

    def _send(self,frame,tick,meta=None):
        if self.pending is not None:raise RuntimeError('Reference rig permits one outstanding request')
        raw=frame.encode()
        if not self.board.queue_bytes(raw):raise RuntimeError('Board serial boundary rejected a bounded request')
        self.pending=(frame,tick,meta)
        if frame.type==EXTERNAL_POSITION:self.sent+=1
        self._record(dict(tick_ms=tick,direction='tx',hex=raw.hex(),observation=meta))

    def before(self,tick,truth):
        if not self.started:
            self.started=True;self._send(Frame(REQUEST,HELLO,1,tick,self.session),tick);return
        if self.pending and tick-self.pending[1]>64:
            q,sent,meta=self.pending;self.timeouts+=1
            self._record(dict(tick_ms=tick,event='reply_timeout',sequence=q.sequence,type=q.type,sample_ms=q.time_ms))
            self.pending=None
            if q.type==HELLO:raise RuntimeError('Actual main did not acknowledge reference Hello')
        if not self.connected:return
        o=self.options
        if tick>=1000 and tick%o.period_ms==0:
            self.generated+=1
            if o.drop_start_s is not None and o.drop_start_s*1000<=tick<(o.drop_start_s+o.drop_seconds)*1000:
                self.source_dropped+=1;self._record(dict(tick_ms=tick,event='source_dropout'))
            elif len(self.queue)==self.capacity:
                self.queue_dropped+=1;self._record(dict(tick_ms=tick,event='source_queue_full'))
            else:
                measured=np.asarray(truth,dtype=float)+self.rng.normal(0,o.sigma_m,3)
                injected=o.outlier_at_s is not None and tick>=o.outlier_at_s*1000 and not self.outlier_used
                if injected:measured[0]+=2;self.outlier_used=True;self.outliers+=1
                self.external_seq=(self.external_seq+1)&0xffff
                payload=struct.pack('<iihhHHBB',round(measured[0]*1000),round(measured[1]*1000),round(measured[2]*1000),
                                    0,round(o.sigma_m*1000),950,1,0)
                q=Frame(REQUEST,EXTERNAL_POSITION,self.external_seq,tick,self.session,payload)
                latency=o.latency_ms+(int(self.rng.integers(-o.jitter_ms,o.jitter_ms+1)) if o.jitter_ms else 0)
                meta=dict(sample_ms=tick,truth_m=list(truth),observed_m=measured.tolist(),outlier=injected,release_ms=tick+latency)
                heapq.heappush(self.queue,(tick+latency,self.generated,q,meta));self.maximum_queue=max(self.maximum_queue,len(self.queue))
        if self.pending is None:
            if self.queue and self.queue[0][0]<=tick:
                _,_,q,meta=heapq.heappop(self.queue);self._send(q,tick,meta)
            elif tick>=self.next_poll:
                self.query_seq=(self.query_seq+1)&0xffff;self.next_poll=tick+200
                self._send(Frame(REQUEST,POLL,self.query_seq,tick,self.session,bytes([51])),tick)

    def after(self,tick):
        raw=self.board.read_bytes()
        if not raw:return
        r=Frame.decode(raw);self._record(dict(tick_ms=tick,direction='rx',hex=raw.hex()))
        if self.pending is None:raise RuntimeError('Unexpected board reply without outstanding request')
        q,sent,meta=self.pending
        if (r.session,r.sequence)!=(q.session,q.sequence):raise RuntimeError('Board reply session/sequence mismatch')
        if q.type==POLL:
            if r.kind!=TELEMETRY or r.type!=51:raise RuntimeError('Board rejected navigation diagnostic poll')
            self.navigation=decode(r);self.polls+=1
        else:
            if r.kind!=RESULT or r.type!=q.type or not r.payload:raise RuntimeError('Malformed board result')
            result=Result(r.payload[0])
            if q.type==HELLO:
                if result!=Result.OK:raise RuntimeError('Reference session could not claim stopped board')
                self.connected=True
            else:
                age=(r.time_ms-q.time_ms)&0xffffffff
                self.reply_age_min=age if self.reply_age_min is None else min(age,self.reply_age_min)
                self.reply_age_max=age if self.reply_age_max is None else max(age,self.reply_age_max)
                if result==Result.OK:self.accepted+=1
                else:self.rejected[result.name]=self.rejected.get(result.name,0)+1
                self._record(dict(tick_ms=tick,event='external_result',sequence=q.sequence,sample_ms=q.time_ms,
                                  result=result.name,service_age_ms=age,outlier=meta['outlier']))
        self.pending=None

    def summary(self):
        return dict(enabled=True,source_is_measured=False,generated=self.generated,source_dropped=self.source_dropped,
                    queue_dropped=self.queue_dropped,maximum_queue=self.maximum_queue,pending_delivery=len(self.queue),
                    sent=self.sent,accepted=self.accepted,rejected=dict(self.rejected),reply_timeouts=self.timeouts,
                    pending_reply=self.pending is not None,outliers=self.outliers,
                    service_age_min_ms=self.reply_age_min,service_age_max_ms=self.reply_age_max,
                    diagnostic_polls=self.polls,last_navigation=self.navigation,
                    raw_log=self.path.name,raw_log_sha256=hashlib.sha256(self.path.read_bytes()).hexdigest(),
                    limitations='Synthetic truth plus independent noise; no UART electrical, USB framing or RF/RC collision model. Timed-out requests have unknown outcomes.')
