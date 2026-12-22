"""One transport owner/worker; HTTP threads only enqueue work or read snapshots."""
from __future__ import annotations
from collections import deque
import copy
import json
from pathlib import Path
import queue
import secrets
import threading
import time
from .client import Client, Command, Result, UncertainResult
from .mission import Mission
from .parameters import CATALOG
from .recording import QueuedRecorder, recording_groups, timeline
from .telemetry import MODES, RATES
from .protocol import STREAM_CAPABILITY
from .freshness import annotate
from .transport import NativeTransport, SerialTransport, PROFILES

SCHEDULES={
    'overview':[32,35,36,33,38,35,36,41,32,37,39,45,34,42,43,44,46,47,40,48,49,50,51],
    'control':[32,40,44,41,35,36,40,44,41,37,33,39,45,38,34,42,43,46,47,48,49,50,51],
    'sensors':[32,34,47,38,42,43,35,34,47,38,42,43,39,45,36,33,37,40,41,44,46,48,49,50,51],
}

class Station:
    def __init__(self, log_directory: Path):
        self.log_directory=log_directory.resolve()
        self.lock=threading.RLock(); self.jobs=queue.PriorityQueue(32); self.results={}; self.job_counter=0
        self.stop_event=threading.Event(); self.client=None; self.recorder=None; self.profile=None; self.connection=None
        self.emergency=threading.Event()
        self.replay=None; self.replay_next=None; self.replay_started=0; self.replay_origin=0; self.replay_speed=1
        self.history=deque(maxlen=40000); self.epoch=secrets.token_hex(8)
        self.events=deque(maxlen=60); self.latest={}
        self.mode='disconnected'; self.error=''; self.poll_schedule='overview'; self.poll_index=0; self.poll_rate=50
        self.streaming=False; self.next_renew=0; self.stream_warning=''
        self.sample_times=deque(maxlen=1500); self.frame_times=deque(maxlen=800)
        self.last_frame=None
        self.trends=deque(maxlen=600); self.trend_time={}
        self.sequence=0; self.connected=False; self.owner=False
        self.mission=None
        self.firmware_version=None
        self.recording_status=dict(state='idle',error=None,dropped=0,queued=0,written=0,file=None)
        self.source_simulation=False; self.replay_clock=0
        self.recovering=False; self._poll_error=None
        self.thread=threading.Thread(target=self._run,name='flight-link',daemon=True); self.thread.start()
    def _event(self, action, result):
        with self.lock:
            self.events.appendleft(dict(time=time.strftime('%H:%M:%S'),action=action,result=result))
        self._record_event(action,result)
    def _record_event(self, action, result):
        if self.recorder:
            try: self.recorder.event(action,result)
            except Exception as e: self.recorder._fail(f'Event recording failed: {e}')
    def submit(self, action, args, key=None):
        key=key or secrets.token_hex(12)
        if not isinstance(key,str) or len(key)>80: raise ValueError('Invalid operation key')
        signature=json.dumps([action,args],sort_keys=True,allow_nan=False)
        with self.lock:
            if key in self.results:
                if self.results[key]['signature']!=signature: raise ValueError('Operation key already used with different arguments')
                return key
            if len(self.results)>=256:
                for old in list(self.results):
                    if self.results[old]['state']!='queued': del self.results[old]; break
            self.job_counter+=1
            if action=='command' and args.get('command')==0:
                self.emergency.set()
                while True:
                    try:
                        old_job=self.jobs.get_nowait(); self.jobs.task_done()
                        self.results[old_job[2]].update(state='error',error='Cancelled by STOP')
                    except queue.Empty: break
            self.jobs.put_nowait((0 if action=='command' and args.get('command')==0 else 1,self.job_counter,key,action,args))
            self.results[key]=dict(state='queued',signature=signature)
        return key
    def result(self,key):
        with self.lock:
            if key not in self.results: raise KeyError('Unknown operation')
            return {k:v for k,v in self.results[key].items() if k!='signature'}
    def parameter_catalog(self):
        with self.lock:
            return list(self.client.parameter_catalog()) if self.client else list(CATALOG)

    def _reset_samples(self):
        self.epoch=secrets.token_hex(8)
        self.latest.clear(); self.history.clear(); self.trends.clear(); self.trend_time.clear()
        self.sample_times.clear(); self.frame_times.clear(); self.last_frame=None

    def _history_since(self, after, epoch):
        # Preserve the short snapshot used by scripts. The UI asks for an initial
        # minute, then only the tail it missed, including after a background tab wakes.
        if after is None:
            after=self.sequence-1500
        elif epoch!=self.epoch or after>self.sequence:
            after=0
        rows=[]
        for sample in reversed(self.history):
            if sample['event_id']<=after: break
            rows.append(sample)
        rows.reverse()
        return rows

    def snapshot(self, after=None, epoch=None):
        with self.lock:
            now=time.monotonic()
            recording=self.recorder.status() if self.recorder else dict(self.recording_status)
            if self.client and self.client.recording_error:
                recording.update(state='failed',error=self.client.recording_error)
            latest=copy.deepcopy(self.latest)
            for row in latest.values():
                received=row.pop('_received')
                row['received_age_ms']=max(0,round((self.replay_clock-row.get('received_s',self.replay_clock))*1000)) if self.mode=='replay' else round((now-received)*1000)
            annotate(latest)
            counts={}; unique={}
            for stamp,name,sample in reversed(self.sample_times):
                if now-stamp>1: break
                counts[name]=counts.get(name,0)+1
                unique.setdefault(name,set()).add(sample)
            return dict(firmware_version=self.firmware_version,streaming=self.streaming,stream_warning=self.stream_warning,
                stream_supported=bool(self.client and self.client.capabilities&STREAM_CAPABILITY),
                samples_per_second=counts,distinct_per_second={k:len(v) for k,v in unique.items()},
                frames_per_second=sum(now-t<=1 for t in self.frame_times),
                stream_gaps=self.client.stream_lost if self.client else 0,parameter_count=self.client.parameter_count if self.client else None,mode=self.mode,connected=self.connected,owner=self.owner,error=self.error,sequence=self.sequence,
                latest=latest,epoch=self.epoch,history=self._history_since(after,epoch),
                trends=list(self.trends) if after is None else [],events=list(self.events),schedule=self.poll_schedule,poll_rate=self.poll_rate,
                port=self.connection[1] if self.connected else None,baud=self.connection[2] if self.connected else None,
                log=recording['file'],recording=recording,profile=self.profile,mission=copy.deepcopy(self.mission),source_simulation=self.source_simulation,
                unresolved=self.client.pending.sequence if self.client and self.client.pending else None,
                zero_supported=bool(self.client and self.client.capabilities&0x80),
                navigation_profiles=(self.client.capabilities >> 10) & 3 if self.client else 0,
                zero_result=self.client.zero_result if self.client else None,
                saving=self.client.async_sequence if self.client else None,
                statistics=dict(sent=self.client.sent,retries=self.client.retries,bad_crc=self.client.decoder.bad,
                    discarded=self.client.decoder.discarded,unmatched=self.client.unmatched,clock_rtt_ms=self.client.clock_rtt_ms) if self.client else {})
    def _receive(self, data):
        data=dict(data)
        mission=data.pop('mission',None)
        with self.lock:
            if mission is not None: self.mission=mission
            if self.connected:
                now=time.monotonic()
                self.sample_times.append((now,data['name'],data['sample_ms']))
                if not self.streaming or data['sequence']!=self.last_frame:
                    self.frame_times.append(now); self.last_frame=data['sequence']
            self.sequence+=1
            row=dict(data,_received=time.monotonic(),event_id=self.sequence)
            self.latest[data['name']]=row
            item={k:v for k,v in row.items() if k!='_received'}
            name=data['name']; stamp=data['sample_ms']
            # Device milliseconds wrap at 2**32. A delayed sample must not evict newer ones.
            while self.history and 61000 < (stamp-self.history[0]['sample_ms'])&0xffffffff < 0x80000000:
                self.history.popleft()
            self.history.append(item)
            if name in ('navigation','target') and (name not in self.trend_time or
                    (stamp-self.trend_time[name])&0xffffffff>=250):
                self.trend_time[name]=stamp
                self.trends.append(item)
    def _play(self, item):
        if 'event' not in item:
            self._receive(item)
            return
        with self.lock:
            if item['event']=='firmware_version':
                self.firmware_version=item['result']
            elif item['event']=='mission':
                self.mission=item['result']
            elif item['event']=='transport_reset':
                self._reset_samples()
                self.firmware_version=None
                self.mission=None
            elif isinstance(item['result'],str):
                self.events.appendleft(dict(time=f"+{item['received_s']:.3f}s",
                                            action=item['event'],result=item['result']))
    def _configure_stream(self):
        c=self.client
        self.streaming=False
        self.stream_warning=''
        if self.poll_rate<=60 and self.poll_rate not in RATES:
            if c.stream_config: c.subscribe('overview',0)
            return
        if not c.capabilities&STREAM_CAPABILITY or (self.mode=='live' and self.connection[2]<self.poll_rate*320):
            self.stream_warning='固件或串口速率不支持所选档位，已回到轮询'
            if c.stream_config: c.subscribe('overview',0)
            return
        c.on_sample=self._receive
        try: c.subscribe(self.poll_schedule,self.poll_rate)
        except (UncertainResult,RuntimeError,ValueError) as e:
            self.stream_warning=f'订阅失败，已回到轮询 · {e}'
            return
        self.streaming=True
        self.next_renew=time.monotonic()+.75
        self.stream_start=time.monotonic()
        with self.lock:
            self.sample_times.clear(); self.frame_times.clear(); self.last_frame=None

    def _stream_step(self,now):
        c=self.client
        c.receive_stream()
        if now>=self.next_renew:
            if now-max(self.stream_start,c.stream_received or 0)>.6:
                self.streaming=False
                self.stream_warning='未收到主动遥测，已回到轮询'
                c.subscribe('overview',0)
                return
            # A subscription is idempotent. A lost ACK with live data does not
            # justify reopening the serial port or clearing the sample history.
            before=c.stream_frames
            try:
                c.subscribe(self.poll_schedule,self.poll_rate)
            except UncertainResult:
                if c.stream_frames==before:
                    raise
                self.stream_warning='续订回执超时，遥测仍在接收'
                self.next_renew=time.monotonic()+.15
                return
            self.stream_warning=''
            self.next_renew=time.monotonic()+.75

    def _disconnect(self):
        client,replay=self.client,self.replay
        if client and client.stream_config and not self.emergency.is_set():
            try: client.subscribe('overview',0)
            except Exception: pass # lease expires even after serial removal
        self.streaming=False; self.stream_warning=''
        with self.lock: self.sample_times.clear(); self.frame_times.clear()
        self.client=self.replay=None; self.replay_next=None
        with self.lock:
            self.connected=self.owner=self.recovering=False
            self.mode='disconnected'
            self.firmware_version=None
        for resource in (client,replay):
            if resource:
                try: resource.close()
                except Exception as e:
                    with self.lock: self.error=f'Close failed: {e}'
        self._close_recorder()
    def _close_recorder(self):
        recorder=self.recorder
        if recorder:
            recorder.close()
            with self.lock:
                self.recording_status=recorder.status()
                if not self.recording_status['error']: self.recording_status['state']='closed'
                self.recorder=None
    def _accept_hello(self, hello):
        with self.lock:
            self.owner=hello['owner']
            self.firmware_version=hello['firmware_version']
        self._record_event('firmware_version',hello['firmware_version'])

    def _connect(self, args):
        profile=args['profile']; port=args.get('port',''); baud=int(args.get('baud',115200))
        if profile!='simulation' and profile not in PROFILES: raise ValueError('Unsupported connection profile')
        if profile!='simulation' and (not isinstance(port,str) or not port or len(port)>128 or '://' in port): raise ValueError('Enter a local serial port')
        if baud not in (9600,19200,38400,57600,115200,230400,460800,921600): raise ValueError('Unsupported baud rate')
        previous=self.client if self.connection==(profile,port,baud) and profile!='simulation' else None
        with self.lock:
            self.connected=self.owner=self.recovering=False
            self.firmware_version=None
        # Keep same Client/session and unknown request when reopening the same hardware.
        if previous:
            try: previous.transport.close()
            except OSError as e: self.error=f'Close failed: {e}'
            self._close_recorder()
        else: self._disconnect()
        transport=NativeTransport() if profile=='simulation' else SerialTransport(port,profile=profile,baud=baud)
        # Attach immediately so a failed handshake still has an owned, closable
        # transport and a recoverable session. Disk creation is on another worker.
        if previous:
            previous.transport=transport
            previous.decoder=type(previous.decoder)(radio=getattr(transport,'radio',False))
            previous.synced_at=None
        else: self.client=Client(transport,cancel_event=self.emergency)
        with self.lock:
            self.connection=(profile,port,baud); self.profile=profile; self.mode='simulation' if profile=='simulation' else 'live'
            self.source_simulation=profile=='simulation'
        self.recorder=QueuedRecorder(self.log_directory,dict(profile=profile,port=port,baud=baud,simulation=profile=='simulation'))
        self.client.logger=self.recorder; self.client.recording_error=None
        hello=self.client.hello()
        self._accept_hello(hello)
        self.client.synchronize()
        mission=self.client.read_mission().to_dict()
        self._record_event('mission',mission)
        with self.lock:
            self.connection=(profile,port,baud); self.profile=profile; self.mode='simulation' if profile=='simulation' else 'live'
            self.mission=mission
            self.source_simulation=profile=='simulation'
            self.connected=True; self.error=''; self._reset_samples()
        self._configure_stream()
        return hello
    def _execute(self, action, args):
        if action=='connect': return self._connect(args)
        if action=='disconnect': self._disconnect(); return {'disconnected':True}
        if action=='schedule':
            name=args['name']; rate=int(args['rate'])
            if name not in MODES or (rate not in RATES and not (name in SCHEDULES and 5<=rate<=60)):
                raise ValueError('Invalid telemetry schedule/rate')
            if MODES.index(name)>=8 and rate!=250: raise ValueError('示波模式需要 250 帧/秒')
            self.poll_schedule=name; self.poll_rate=rate
            if self.connected: self._configure_stream()
            return {'name':name,'rate':rate,'streaming':self.streaming}
        if action=='replay':
            path=self.log_path(args['file']); speed=float(args.get('speed',1))
            if not .1<=speed<=10: raise ValueError('Replay speed must be 0.1..10')
            # Drain pending evidence before opening a live recording for replay.
            self._disconnect()
            source=timeline(path)
            initial=deque(maxlen=60)
            first=next(source,None)
            while first is not None and 'event' in first:
                initial.append(first)
                first=next(source,None)
            if first is None: raise ValueError('Recording has no telemetry')
            self.replay=source; self.replay_next=first; self.replay_origin=first['received_s']
            self.replay_started=time.monotonic(); self.replay_speed=speed
            self.replay_clock=self.replay_origin; self.source_simulation=first['simulation']
            with self.lock:
                self.mode='replay'; self.profile=path.name; self._reset_samples()
                self.events.clear(); self.error=''; self.mission=first['mission']
                for item in initial: self._play(item)
            return {'file':path.name,'speed':speed}
        if action=='command' and args.get('command')==0: self.emergency.clear()
        if not self.client or not self.connected: raise RuntimeError('Connect to a flight controller first')
        if self.recovering and not (action=='command' and args.get('command')==0):
            raise RuntimeError('Waiting for serial reconnect and mission readback')
        c=self.client
        if action=='command':
            command=Command(int(args['command']))
            if command==Command.STOP: self.emergency.clear()
            r=c.command(command); return {'result':Result(r.payload[0]).name,'sequence':r.sequence}
        if action=='retry':
            r=c.retry_pending(); return {'result':Result(r.payload[0]).name,'sequence':r.sequence}
        if action=='claim':
            hello=c.hello()
            self._accept_hello(hello)
            c.synchronize()
            return hello
        if action in ('mission_read','mission_upload'):
            plan=c.read_mission() if action=='mission_read' else c.upload_mission(Mission.from_dict(args['mission']))
            with self.lock: self.mission=plan.to_dict()
            self._record_event('mission',self.mission)
            return self.mission
        if action=='parameter_read':
            ids=args.get('ids',[p['id'] for p in c.parameter_catalog()])
            if not isinstance(ids,list) or len(ids)>len(CATALOG): raise ValueError('Too many parameters')
            c.validate_parameter_ids(ids)
            return {str(id_):dict(active=c.read_parameter(id_),pending=c.read_parameter(id_,True)) for id_ in ids}
        if action=='parameter_stage':
            values=args['values']
            if not isinstance(values,dict) or not 1<=len(values)<=len(CATALOG): raise ValueError('Expected 1..87 parameter values')
            c.validate_parameter_ids([int(key) for key in values])
            # Staging may partially succeed; caller sees the error and can read/discard.
            for key,value in values.items(): c.stage_parameter(int(key),float(value))
            return {'staged':len(values),'applied':False}
        if action=='calibration_stage':
            result=c.stage_calibration(args['report'])
            self._record_event('calibration',args['report'])
            return result
        if action=='faults' and self.mode=='simulation':
            mask=int(args['mask'])
            if not 0<=mask<=63: raise ValueError('Invalid simulator fault mask')
            c.transport.lib.Sim_SetFaults(mask); return {'mask':mask}
        raise ValueError('Unknown action')
    def log_path(self,name):
        if not isinstance(name,str) or Path(name).name!=name or not name.endswith('.jsonl'): raise ValueError('Invalid recording name')
        path=(self.log_directory/name).resolve()
        if path.parent!=self.log_directory or not path.is_file(): raise ValueError('Recording not found')
        return path
    def logs(self):
        groups=recording_groups(self.log_directory)
        return [dict(name=parts[0].name,bytes=sum(p.stat().st_size for p in parts),parts=len(parts))
                for _,parts in sorted(groups.items(),reverse=True)[:100]]
    def _reopen(self):
        profile,port,baud=self.connection
        try: self.client.transport.close()
        except OSError: pass
        transport=SerialTransport(port,profile=profile,baud=baud)
        self._record_event('transport_reset','重新打开串口')
        with self.lock:
            self._reset_samples()
            self.mission=self.firmware_version=None
        self._accept_hello(self.client.reconnect(transport))
        mission=self.client.read_mission().to_dict()
        self._record_event('mission',mission)
        with self.lock:
            self.error=''; self.mission=mission; self.recovering=False
        self._configure_stream()
        self._event('reconnect','链路恢复，未重新发送控制命令')
    def _run(self):
        next_poll=0; save_poll=0; failure_count=0
        while not self.stop_event.is_set():
            try: job=self.jobs.get(timeout=.002 if self.streaming else .005)
            except queue.Empty: job=None
            if job:
                _,_,key,action,args=job
                try:
                    value=self._execute(action,args)
                    if action in ('connect','schedule'): next_poll=save_poll=failure_count=0
                    with self.lock: self.results[key].update(state='done',value=value)
                    self._event(action,'完成')
                except Exception as e:
                    with self.lock: self.results[key].update(state='error',error=str(e)); self.error=str(e)
                    self._event(action,str(e))
                self.jobs.task_done()
            now=time.monotonic()
            if self.replay:
                try:
                    elapsed=(now-self.replay_started)*self.replay_speed+self.replay_origin
                    for _ in range(100):
                        if self.replay_next is None:
                            self.replay.close(); self.replay=None; self._event('replay','回放结束'); break
                        if self.replay_next['received_s']>elapsed: break
                        self.replay_clock=self.replay_next['received_s']; self._play(self.replay_next); self.replay_next=next(self.replay,None)
                    if self.replay: self.replay_clock=max(self.replay_clock,elapsed)
                except Exception as e:
                    self.error=str(e); self.replay.close(); self.replay=None
            if self.client and self.connected and now>=next_poll:
                next_poll=now+(.001 if self.streaming else 1/min(self.poll_rate,50))
                try:
                    if self.recovering:
                        if self.emergency.is_set(): continue
                        self._reopen()
                    if self.streaming:
                        self._stream_step(now)
                    else:
                        schedule=[g for g in SCHEDULES.get(self.poll_schedule,SCHEDULES['overview'])
                                  if g!=51 or self.client.parameter_count==87]
                        if self.client.capabilities & 0x100:
                            schedule.append(59)
                        if self.client.capabilities & 0x200:
                            schedule.append(60)
                        if self.client.capabilities & 0x1000:
                            schedule.append(61)
                        group=schedule[self.poll_index%len(schedule)]; self.poll_index+=1
                        self._receive(self.client.poll(group))
                    failure_count=0
                    with self.lock:
                        if self.error==self._poll_error: self.error=''
                    if self.client.async_sequence is not None and now>=save_poll:
                        save_poll=now+.2; result=self.client.operation_status()
                        if result!=Result.QUEUED: self._event('save',result.name)
                except Exception as e:
                    failure_count+=1; next_poll=now+min(4,.1*2**min(failure_count,6))
                    with self.lock: self.error=self._poll_error=str(e)
                    if failure_count==1: self._event('link',str(e))
                    # A serial device removed/reinserted gets the same session and
                    # counters. Never replay an unresolved mutation automatically.
                    if isinstance(e,OSError) and self.mode=='live' and self.connection:
                        if not isinstance(e,UncertainResult) or failure_count>=3:
                            self.recovering=True
        self._disconnect()
    def close(self):
        self.stop_event.set(); self.emergency.set(); self.thread.join(timeout=10)
