"""Append-only raw traffic journal and streaming telemetry replay/export."""
from __future__ import annotations
import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import secrets
import queue
import re
import tempfile
import threading
import time
from .protocol import USB_V2, StreamDecoder, TELEMETRY, STREAM
from .telemetry import unpack

class Recorder:
    def __init__(self, directory: Path, metadata: dict, max_bytes=32*1024*1024):
        directory.mkdir(parents=True,exist_ok=True)
        self.directory=directory; self.metadata=metadata; self.limit=max_bytes; self.part=0
        self.stem=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'-'+secrets.token_hex(8)
        self.rows=0; self.first_row=0; self.ended=False
        self.started=time.monotonic(); self.file=None; self.bytes=0
        try: self._open()
        except BaseException:
            try:
                if self.file: self.file.close()
            except Exception: pass
            raise
    def _line(self, data):
        text=json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n'
        self.file.write(text); self.file.flush(); self.bytes+=len(text.encode('utf-8'))
    def _open(self):
        if self.file: self.file.close()
        self.path=self.directory/f'{self.stem}-{self.part:03d}.jsonl'
        self.bytes=0; self.first_row=self.rows
        self.file=self.path.open('x',encoding='utf-8',newline='\n')
        self._line(dict(self.metadata,schema='g9.raw.v2',utc=datetime.now(timezone.utc).isoformat(),
                        recording=self.stem,part=self.part,first_row=self.rows))
        self.part+=1
    def __call__(self,direction,data):
        if direction not in ('tx','rx'): raise ValueError('Invalid log direction')
        self.append(dict(t=round(time.monotonic()-self.started,6),direction=direction,hex=data.hex()))
    def event(self, action, result):
        self.append(dict(t=round(time.monotonic()-self.started,6),event=action,result=result))
    def append(self, row):
        if self.ended: raise ValueError('Recording already ended')
        terminal=row.get('event')=='recording_end'
        if not terminal and self.bytes>=self.limit and self.rows>self.first_row: self._open()
        self.ended=terminal
        self._line(row)
        if not terminal: self.rows+=1
    def close(self):
        if not self.file: return
        try:
            if not self.ended:
                self.event('recording_end',dict(error=None,dropped=0,written=self.rows))
        finally:
            file,self.file=self.file,None
            file.close()

class QueuedRecorder:
    """Bounded disk worker; serial/control never wait on filesystem writes.

    First failure or overflow permanently ends this recording. The caller must
    expose status: a partial file must never be presented as complete evidence.
    Timestamps are captured at enqueue, not when disk writes eventually run.
    """
    def __init__(self, directory, metadata, capacity=256, factory=Recorder):
        self.started=time.monotonic(); self.queue=queue.Queue(capacity)
        self.lock=threading.Lock(); self.closing=threading.Event()
        self.error=None; self.dropped=0; self.path=None; self.written=0
        self.thread=threading.Thread(target=self._run,args=(directory,metadata,factory),name='flight-recording',daemon=True)
        self.thread.start()
    def _fail(self, error):
        with self.lock:
            if self.error is None: self.error=str(error)
    def _offer(self, row):
        with self.lock:
            if self.error is not None or self.closing.is_set():
                self.dropped+=1; return
            try: self.queue.put_nowait(row)
            except queue.Full:
                self.error='Recording queue overflow; recording stopped, evidence incomplete'
                self.dropped+=1
    def __call__(self, direction, data):
        self._offer(dict(t=round(time.monotonic()-self.started,6),direction=direction,hex=data.hex()))
    def event(self, action, result):
        # Freeze mutable caller data before the worker sees it.
        self._offer(dict(t=round(time.monotonic()-self.started,6),event=action,
                         result=json.loads(json.dumps(result,ensure_ascii=False,allow_nan=False))))
    def status(self):
        with self.lock:
            return dict(error=self.error,dropped=self.dropped,queued=self.queue.qsize(),written=self.written,
                        file=self.path.name if self.path else None,
                        state='failed' if self.error else 'closing' if self.closing.is_set() else 'recording')
    def _run(self, directory, metadata, factory):
        recorder=None
        try:
            recorder=factory(directory,metadata)
            with self.lock: self.path=recorder.path
            while not self.closing.is_set() or not self.queue.empty():
                if self.error is not None: break
                try: row=self.queue.get(timeout=.05)
                except queue.Empty: continue
                try:
                    recorder.append(row)
                    with self.lock: self.path=recorder.path; self.written+=1
                except Exception:
                    with self.lock: self.dropped+=1
                    raise
                finally: self.queue.task_done()
        except Exception as e: self._fail(f'{type(e).__name__}: {e}')
        finally:
            while True:
                try:
                    self.queue.get_nowait(); self.queue.task_done()
                    with self.lock: self.dropped+=1
                except queue.Empty: break
            if recorder:
                try:
                    recorder.append(dict(t=round(time.monotonic()-self.started,6),event='recording_end',
                                         result=dict(error=self.error,dropped=self.dropped,written=self.written)))
                    with self.lock: self.path=recorder.path
                except Exception as e: self._fail(f'Final record failed: {e}')
                try: recorder.close()
                except Exception as e: self._fail(f'Close failed: {e}')
    def close(self, timeout=1):
        self.closing.set(); self.thread.join(timeout)
        if self.thread.is_alive(): self._fail('Recording close timed out; evidence may be incomplete')

_PART=re.compile(r'([0-9]{8}T[0-9]{6}Z-[0-9a-f]{16})-([0-9]{3,})\.jsonl')
_MAX_LINE=512*1024

def recording_groups(directory: Path):
    """Group only the new filename format. Legacy files have no session identity."""
    groups={}
    for path in directory.glob('*.jsonl'):
        if path.is_symlink() or not path.is_file(): continue
        match=_PART.fullmatch(path.name)
        key=match[1] if match else path.name
        index=int(match[2]) if match else 0
        groups.setdefault(key,[]).append((index,path))
    return {key:[p for _,p in sorted(parts)] for key,parts in groups.items()}

def recording_parts(path: Path):
    match=_PART.fullmatch(path.name)
    if not match: return [path]
    parts=recording_groups(path.parent).get(match[1],[])
    if path not in parts: raise ValueError(f'Recording not found: {path.name}')
    return parts

def _object(line):
    value=json.loads(line.decode('utf-8'))
    if not isinstance(value,dict): raise ValueError('Expected a JSON object')
    if 'result' in value:
        json.dumps(value['result'],allow_nan=False,ensure_ascii=False).encode('utf-8')
    return value

def _rows(path):
    parts=recording_parts(path)
    previous=-1.; count=0; ended=False; identity=None
    for index,part in enumerate(parts):
        with part.open('rb') as f:
            try:
                header=_object(f.readline(_MAX_LINE))
                legacy=header.get('schema')=='g9.raw.v1'
                if legacy:
                    if len(parts)!=1: raise ValueError('Cannot join legacy recordings')
                else:
                    if header.get('schema')!='g9.raw.v2': raise ValueError('Unknown recording format')
                    if type(header.get('part')) is not int or header['part']!=index:
                        raise ValueError(f'Missing or out-of-order part {index:03d}')
                    if type(header.get('first_row')) is not int or header['first_row']!=count:
                        raise ValueError(f'Expected cumulative row count {count}')
                    if not index: identity=header['recording']
                    if not isinstance(identity,str) or header['recording']!=identity:
                        raise ValueError('Recording identity mismatch')
                    if _PART.fullmatch(part.name) and part.name!=f'{identity}-{index:03d}.jsonl':
                        raise ValueError('Recording filename mismatch')
                    if index==0: metadata=header
                    for field in ('profile','port','baud','simulation'):
                        if header.get(field)!=metadata.get(field): raise ValueError(f'Changed {field}')
                simulation=header.get('simulation',False)
                if not isinstance(simulation,bool): raise ValueError('Invalid simulation flag')
            except (ValueError,KeyError,RecursionError) as e:
                raise ValueError(f'{part.name} header: {e}') from e
            number=1
            while line:=f.readline(_MAX_LINE):
                number+=1
                try:
                    if not line.endswith(b'\n'):
                        if len(line)==_MAX_LINE: raise ValueError('Oversized row')
                        if index!=len(parts)-1: raise ValueError('Truncated intermediate part')
                        break
                    if ended: raise ValueError('Data after recording_end')
                    row=_object(line)
                    when=row['t']
                    if type(when) not in (int,float) or not 0<=when<1e10 or when<previous:
                        raise ValueError('Invalid or nonmonotonic log time')
                    previous=when
                    if 'event' in row:
                        if 'direction' in row or not isinstance(row['event'],str):
                            raise ValueError('Invalid event')
                        result=row['result']
                        if row['event']=='recording_end':
                            if not isinstance(result,dict) or (not legacy and result.get('written')!=count) or result.get('dropped')!=0 or result.get('error') is not None:
                                raise ValueError(f'Incomplete recording after {count} rows: {result}')
                            ended=True
                            continue
                        if row['event']=='mission' and not isinstance(result,dict):
                            raise ValueError('Invalid mission')
                    else:
                        if row['direction'] not in ('rx','tx'): raise ValueError('Invalid direction')
                        row['raw']=bytes.fromhex(row['hex'])
                        if len(row['raw'])>65536: raise ValueError('Oversized raw chunk')
                    count+=1
                    yield when,simulation,row,header.get('profile')
                except (ValueError,KeyError,TypeError,RecursionError) as e:
                    raise ValueError(f'{part.name} invalid recording row {number}: {e}') from e
    if not legacy and not ended:
        raise ValueError(f'{part.name}: missing recording_end, recording still open or incomplete')

def timeline(path: Path):
    """Decode one connection, keeping partial frames across file boundaries."""
    decoder=None; mission=None
    for when,simulation,row,profile in _rows(path):
        if decoder is None:
            decoder=StreamDecoder(radio=USB_V2 if profile==USB_V2 else None)
        if 'event' in row:
            event=row['event']
            if event=='mission': mission=row['result']
            if event=='transport_reset':
                decoder=None
                mission=None
            yield dict(received_s=when,simulation=simulation,event=event,result=row['result'])
        elif row['direction']=='rx':
            for frame in decoder.feed(row['raw']):
                if frame.kind not in (TELEMETRY,STREAM): continue
                try: batch=unpack(frame)
                except ValueError: continue # future/unknown groups retained in raw log
                for sample in batch:
                    yield dict(received_s=when,session=frame.session,mission=mission,simulation=simulation,**sample)

def samples(path: Path):
    for item in timeline(path):
        if 'event' not in item: yield item

def export_csv(source: Path, destination):
    writer=csv.writer(destination)
    writer.writerow(('received_s','aircraft_ms','session','sequence','group','field','value'))
    for sample in samples(source):
        for field,value in sample['values'].items():
            writer.writerow((sample['received_s'],sample['sample_ms'],sample['session'],sample['sequence'],sample['name'],field,
                             '' if value is None else value))

def export_file(source: Path, destination: Path):
    if destination.suffix.lower()=='.jsonl' or destination.resolve()==source.resolve():
        raise ValueError('CSV destination cannot replace a raw log')
    temporary=None
    try:
        with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8-sig',newline='',
                                         dir=destination.parent,delete=False) as output:
            temporary=Path(output.name)
            export_csv(source,output)
        temporary.replace(destination)
    finally:
        if temporary: temporary.unlink(missing_ok=True)
