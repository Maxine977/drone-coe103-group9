"""Record/decode the motors-disabled, wired-UART G9CP research image (921600 baud).

This is a separate bench image, never the 32-byte flight/RF protocol. Raw binary
is retained, CRC/sequence/timestamp gaps are reported, and no missing samples are
invented. Flow calibration needs a separately synchronized motion reference.
"""
from __future__ import annotations
import argparse
import bisect
import csv
import hashlib
import json
import math
from pathlib import Path
import struct
import time
from groundstation.protocol import crc16

SIZES={1:80,2:96}
SIZE=SIZES[2]
SENSOR_BITS={'imu':1,'range':2,'flow':4,'baro':8,'mag':16}
EXTENDED_FIELDS=('flow_interval_ms','ready_mask','seen_mask','flow_resyncs','imu_misses','bus_errors')
IMU_FIELDS=('t','ax_g','ay_g','az_g','gx_rad_s','gy_rad_s','gz_rad_s','ref_x','ref_y','ref_z')
FLOW_FIELDS=('t','dt','dx','dy','height_m','gyro_x_rad_s','gyro_y_rad_s','forward_mps','right_mps','quality')
FLOW_OBSERVATION_FIELDS=tuple(k for k in FLOW_FIELDS if not k.startswith('gyro_'))
FLOW_RAW_FIELDS=('t','dt','dx','dy','quality','motion','observation','shutter')

def decode(packet):
    if len(packet)<8 or packet[:4]!=b'G9CP' or packet[4] not in SIZES:
        raise ValueError('Unknown capture header/version')
    size=SIZES[packet[4]]
    if len(packet)!=size or packet[5]&1!=1 or packet[5]&0xf0 or struct.unpack_from('<H',packet,6)[0]!=size:
        raise ValueError('Invalid motors-disabled capture length/flags')
    if crc16(packet[:-2])!=struct.unpack_from('<H',packet,size-2)[0]:raise ValueError('Capture CRC mismatch')
    names=('sequence','now_ms','imu_ms','flow_ms','range_ms','mag_ms','baro_ms')
    result=dict(zip(names,struct.unpack_from('<7I',packet,8)))
    result.update(zip(('ax','ay','az','gx','gy','gz','mx','my','mz','dx','dy'),struct.unpack_from('<11h',packet,36)))
    result.update(zip(('quality','motion','observation','range_status'),packet[58:62]))
    result.update(zip(('range_m','pressure'),struct.unpack_from('<2f',packet,62)))
    result.update(zip(('shutter','dropped'),struct.unpack_from('<2I',packet,70)))
    result.update(version=packet[4],flags=packet[5],**dict.fromkeys(EXTENDED_FIELDS))
    if packet[4]==2:
        result.update(zip(EXTENDED_FIELDS,struct.unpack_from('<HBBIII',packet,78)))
        if result['ready_mask']&~31 or result['seen_mask']&~31 or (result['ready_mask']&7)!=((packet[5]>>1)&7):
            raise ValueError('Invalid capture sensor masks')
    if not all(math.isfinite(result[k]) for k in ('range_m','pressure')):raise ValueError('Nonfinite capture')
    return result

class Decoder:
    def __init__(self):
        self.buffer=bytearray();self.good=self.bad=self.discarded=0;self.versions={}
    def feed(self,data):
        result=[]
        for byte in data:
            self.buffer.append(byte)
            while self.buffer:
                if self.buffer[:min(4,len(self.buffer))]!=b'G9CP'[:min(4,len(self.buffer))]:
                    del self.buffer[0];self.discarded+=1;continue
                if len(self.buffer)<8:break
                size=SIZES.get(self.buffer[4])
                if size is None or struct.unpack_from('<H',self.buffer,6)[0]!=size or self.buffer[5]&1!=1 or self.buffer[5]&0xf0:
                    self.bad+=1;self.discarded+=1;del self.buffer[0];continue
                if len(self.buffer)<size:break
                try:row=decode(self.buffer[:size])
                except ValueError:self.bad+=1;self.discarded+=1;del self.buffer[0]
                else:
                    result.append(row);self.good+=1;del self.buffer[:size]
                    key=str(row['version']);self.versions[key]=self.versions.get(key,0)+1
        return result

def sensor_state(row,sensor):
    """Ready and ever-published are independent; v1 cannot represent all states."""
    bit=SENSOR_BITS[sensor]
    if row['version']==2:return bool(row['ready_mask']&bit),bool(row['seen_mask']&bit)
    ready=bool(row['flags']&(bit<<1)) if sensor in ('imu','range','flow') else None
    seen=True if sensor=='imu' else row[sensor+'_ms']!=0
    return ready,seen

def flow_interval(row,previous_stamp):
    if row['version']==2:
        interval=row['flow_interval_ms']
        return interval/1000 if 2<=interval<=50 else None
    return .008 if previous_stamp is not None and ((row['flow_ms']-previous_stamp)&0xffffffff)==8 else None

class CaptureReader:
    """Bounded decoder + shared clock accounting. Hash includes unread error tails."""
    def __init__(self,source,report):
        self.source=Path(source);self.report=report;self.decoder=Decoder();self.digest=hashlib.sha256()
        report.update(complete=False,sequence_gaps=0,duplicates=0,maximum_snapshot_gap_s=0.,
                      firmware_dropped_max=0,time_origin='first valid capture packet now_ms; reference must use the same origin')
    def __enter__(self):self.file=self.source.open('rb');return self
    def __iter__(self):
        previous=None;elapsed_ms=0
        while data:=self.file.read(16384):
            self.digest.update(data)
            for row in self.decoder.feed(data):
                if previous:
                    if row['version']!=previous['version']:raise ValueError('Capture format transition; split the recording')
                    steps=(row['sequence']-previous['sequence'])&0xffffffff
                    if steps==0:
                        if row!=previous:raise ValueError('Conflicting duplicate capture sequence; split the recording')
                        self.report['duplicates']+=1;continue
                    delta=(row['now_ms']-previous['now_ms'])&0xffffffff
                    if steps>0x7fffffff or not 0<delta<=0x7fffffff:
                        raise ValueError('Capture crosses a reset or reorders timestamps; split the recording')
                    elapsed_ms+=delta;self.report['sequence_gaps']+=steps-1
                    self.report['maximum_snapshot_gap_s']=max(self.report['maximum_snapshot_gap_s'],delta/1000)
                previous=row
                self.report['firmware_dropped_max']=max(self.report['firmware_dropped_max'],row['dropped'])
                yield row,elapsed_ms/1000
    def __exit__(self,*exc):
        try:
            while data:=self.file.read(16384):self.digest.update(data)
        finally:self.file.close()
        d=self.decoder
        self.report.update(input_sha256=self.digest.hexdigest(),valid_frames=d.good,bad_frames=d.bad,
                           discarded_bytes=d.discarded,trailing_bytes=len(d.buffer),observed_versions=d.versions,
                           decode_complete=exc[0] is None)

class SensorSamples:
    """Track acquisitions, never treat repeated snapshots as new measurements."""
    def __init__(self,report):
        self.last={};self.report=report
        report.update(maximum_imu_gap_s=0.,imu_new_samples=0,imu_held_frames=0,imu_unavailable_frames=0)
    def take(self,row,sensor,elapsed,max_age):
        ready,seen=sensor_state(row,sensor);stamp=row[sensor+'_ms'];old=self.last.get(sensor)
        if ready is False or not seen:
            if sensor=='imu':self.report['imu_unavailable_frames']+=1
            return None
        if old==stamp:
            if sensor=='imu':self.report['imu_held_frames']+=1
            return None
        if old is not None:
            delta=(stamp-old)&0xffffffff
            if delta>0x7fffffff:raise ValueError('Sensor acquisition clock reset/reordered; split the recording')
            if sensor=='imu':self.report['maximum_imu_gap_s']=max(self.report['maximum_imu_gap_s'],delta/1000)
        self.last[sensor]=stamp
        age=((row['now_ms']-stamp)&0xffffffff)/1000
        if age>max_age:
            if sensor=='imu':self.report['imu_unavailable_frames']+=1
            return None
        if sensor=='imu':self.report['imu_new_samples']+=1
        return elapsed-age,old

def ensure_distinct(source,destination):
    # Reports/configuration are outputs too; do not overwrite input through an alias.
    for output in (destination,destination.with_suffix(destination.suffix+'.json'),destination.with_suffix(destination.suffix+'.config.json')):
        if source.resolve()==output.resolve() or (output.exists() and source.exists() and source.samefile(output)):
            raise ValueError('Capture input and output must be different files')

def save_report(destination,report):
    destination.with_suffix(destination.suffix+'.json').write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf-8')

def mapped_imu(row):
    return (-row['ay']/2048,-row['ax']/2048,row['az']/2048,
            row['gy']/16*math.pi/180,row['gx']/16*math.pi/180,-row['gz']/16*math.pi/180)

class Reference:
    def __init__(self,path,metadata):
        self.metadata=json.loads(Path(metadata).read_text(encoding='utf-8-sig'))
        if not all(isinstance(self.metadata.get(k),str) and self.metadata[k].strip() for k in ('source','time_alignment_record')):
            raise ValueError('Reference needs a source and measured time-alignment record')
        with Path(path).open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
        self.values=[tuple(float(r[k]) for k in ('t','forward_mps','right_mps','height_m')) for r in rows]
        if len(self.values)<2 or any(not all(math.isfinite(v) for v in r) for r in self.values):raise ValueError('Invalid reference samples')
        self.times=[r[0] for r in self.values]
        if any(b<=a for a,b in zip(self.times,self.times[1:])):raise ValueError('Reference clock must increase')
        self.metadata['input_sha256']=hashlib.sha256(Path(path).read_bytes()).hexdigest()
    def at(self,t):
        i=bisect.bisect_left(self.times,t)
        if i<len(self.times) and abs(self.times[i]-t)<1e-9:return self.values[i][1:]
        if i==0 or i==len(self.times):return None
        a,b=self.values[i-1],self.values[i]
        if b[0]-a[0]>.020001:return None
        weight=(t-a[0])/(b[0]-a[0]);return tuple(x+(y-x)*weight for x,y in zip(a[1:],b[1:]))

DIAGNOSTIC_FIELDS=('t','version','sequence','now_ms','flags','ready_mask','seen_mask',
                   *(sensor+'_ms' for sensor in SENSOR_BITS),
                   *(sensor+'_age_ms' for sensor in SENSOR_BITS),
                   'flow_interval_ms','flow_resyncs','imu_misses','bus_errors','dropped')

def export(source,destination,sensor,reference=None,*,separate_imu=False):
    source,destination=Path(source),Path(destination);ensure_distinct(source,destination)
    if sensor not in ('imu','magnetic','flow','flow_raw','diagnostics'):raise ValueError('Unknown capture export sensor')
    if sensor=='flow' and reference is None:raise ValueError('Flow export needs an independent synchronized reference')
    if separate_imu and sensor!='flow':raise ValueError('Separate IMU mode is only for flow export')
    report=dict(schema='g9.capture.export.v2',sensor=sensor,rows=0,maximum_sensor_gap_s=0.,rejected_sensor_rows=0,
                interpolation='reference and gyro linear only, bracket <=20ms and <=4ms respectively',
                flow_interval='v2 published interval 2..50ms; v1 only adjacent 8ms timestamps',
                gyro_source=('separate-imu-v1' if separate_imu else 'flow-endpoints-v1') if sensor=='flow' else None)
    if separate_imu:report['interpolation']='reference linear bracket <=20ms; independent gyro history, no endpoint interpolation'
    samples=SensorSamples(report);previous_imu=None;last_written=None
    fields=IMU_FIELDS if sensor=='imu' else ('t','mx','my','mz') if sensor=='magnetic' else DIAGNOSTIC_FIELDS if sensor=='diagnostics' else FLOW_FIELDS
    if separate_imu:fields=FLOW_OBSERVATION_FIELDS
    if sensor=='flow_raw':fields=FLOW_RAW_FIELDS;report['interpolation']='none; raw published optical observations'
    try:
        with CaptureReader(source,report) as capture,destination.open('w',encoding='utf-8-sig',newline='') as out:
            writer=csv.writer(out);writer.writerow(fields)
            for row,elapsed in capture:
                acquired=samples.take(row,'imu',elapsed,.02)
                current_imu=(acquired[0],mapped_imu(row)) if acquired else None
                line=None;when=None
                if sensor=='diagnostics':
                    diagnostic=dict(row,t=elapsed)
                    for name in SENSOR_BITS:
                        _,seen=sensor_state(row,name)
                        diagnostic[name+'_age_ms']=((row['now_ms']-row[name+'_ms'])&0xffffffff) if seen else None
                    line=[diagnostic[k] for k in fields];when=elapsed
                elif sensor=='imu':
                    if current_imu:when=current_imu[0];line=[when,*current_imu[1],'','','']
                else:
                    name='mag' if sensor=='magnetic' else 'flow'
                    observation=samples.take(row,name,elapsed,.12 if name=='mag' else .02)
                    if observation:
                        when,old=observation
                        if name=='mag':line=[when,row['mx'],row['my'],row['mz']]
                        elif sensor=='flow_raw':
                            dt=flow_interval(row,old)
                            if dt is not None:line=[when,dt,*(row[k] for k in FLOW_RAW_FIELDS[2:])]
                        else:
                            dt=flow_interval(row,old);ref=reference.at(when);gyro=None
                            if current_imu and previous_imu:
                                a,b=previous_imu,current_imu
                                if a[0]-1e-9<=when<=b[0]+1e-9 and 0<b[0]-a[0]<=.004001:
                                    w=(when-a[0])/(b[0]-a[0]);gyro=[x+(y-x)*w for x,y in zip(a[1][3:5],b[1][3:5])]
                            mode=row['observation']>>6
                            valid_flow=mode<3 and row['observation']&63==63 and not row['motion']&1 and row['quality']>=80
                            if mode<3 and row['quality']<(25,70,85)[mode] and row['shutter']>=(0xff80,0xff80,0x025998)[mode]:valid_flow=False
                            if dt is not None and ref and (separate_imu or gyro) and valid_flow and abs(row['dx'])<32767 and abs(row['dy'])<32767:
                                forward,right,height=ref;dx,dy=(row['dx'],row['dy']) if row['motion']&128 else (0,0)
                                line=[when,dt,dx,dy,height,*([] if separate_imu else gyro),forward,right,row['quality']]
                        if line is None:report['rejected_sensor_rows']+=1
                if line is not None:
                    if last_written is not None:report['maximum_sensor_gap_s']=max(report['maximum_sensor_gap_s'],when-last_written)
                    writer.writerow(line);report['rows']+=1;last_written=when
                if current_imu:previous_imu=current_imu
        if report['rows']==0:raise ValueError('No usable samples; inspect the export report')
        report['output_sha256']=hashlib.sha256(destination.read_bytes()).hexdigest()
        report['complete']=True
    except BaseException as exc:
        report['error']=str(exc) or type(exc).__name__;raise
    finally:
        if reference:report['reference']=reference.metadata
        save_report(destination,report)
    return report


def record(port,output,duration,firmware_manifest):
    if not math.isfinite(duration) or not 0<duration<=3600:raise ValueError('Capture duration must be 0..3600 seconds')
    manifest=json.loads(Path(firmware_manifest).read_text(encoding='utf-8-sig'))
    if manifest.get('build_mode')!='bench_capture_motors_disabled':raise ValueError('Select the dedicated bench-capture build manifest')
    import serial
    path=Path(output);started=time.monotonic();decoder=Decoder();digest=hashlib.sha256();count=0
    report=dict(schema='g9.capture.record.v2',port=port,baud=921600,firmware_manifest=manifest,hardware_identity_verified=False,complete=False)
    with path.open('xb') as f:
        try:
            with serial.Serial(port,921600,timeout=.2,write_timeout=.2) as link:
                while time.monotonic()-started<duration:
                    data=link.read(min(max(link.in_waiting,1),16384))
                    f.write(data);digest.update(data);count+=len(data);decoder.feed(data)
                    if time.monotonic()-started>3 and not decoder.good:raise ValueError('No valid bench packets: check image, wired UART, baud and wiring')
                if not decoder.good:raise ValueError('No valid bench packets in recording')
            report['complete']=True
        except KeyboardInterrupt:report['interrupted']=True
        except BaseException as exc:report['error']=str(exc) or type(exc).__name__;raise
        finally:
            expected=manifest.get('capture_format')
            matches=None if not isinstance(expected,dict) or not decoder.versions else all(
                expected.get('magic')=='G9CP' and expected.get('version')==int(v) and expected.get('packet_bytes')==SIZES[int(v)] and expected.get('baud')==921600
                for v in decoder.versions)
            report.update(bytes=count,sha256=digest.hexdigest(),seconds=time.monotonic()-started,valid_frames=decoder.good,bad_frames=decoder.bad,
                          observed_versions=decoder.versions,manifest_format_matches=matches,discarded_bytes=decoder.discarded,trailing_bytes=len(decoder.buffer))
            path.with_suffix(path.suffix+'.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    return report

def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__);sub=parser.add_subparsers(dest='command',required=True)
    rec=sub.add_parser('record');rec.add_argument('port');rec.add_argument('output',type=Path);rec.add_argument('--duration',type=float,default=30)
    rec.add_argument('--firmware-manifest',type=Path,required=True)
    exp=sub.add_parser('export');exp.add_argument('input',type=Path);exp.add_argument('output',type=Path);exp.add_argument('--sensor',choices=('imu','magnetic','flow','flow_raw','diagnostics'),required=True)
    exp.add_argument('--reference',type=Path);exp.add_argument('--reference-metadata',type=Path)
    exp.add_argument('--separate-imu',action='store_true',help='flow observations without endpoint gyro; export IMU from the same capture separately')
    args=parser.parse_args(argv)
    if args.command=='record':result=record(args.port,args.output,args.duration,args.firmware_manifest)
    else:
        if args.sensor=='flow' and (not args.reference or not args.reference_metadata):parser.error('flow export requires synchronized reference CSV and metadata')
        ref=Reference(args.reference,args.reference_metadata) if args.reference and args.reference_metadata else None
        result=export(args.input,args.output,args.sensor,ref,separate_imu=args.separate_imu)
    print(json.dumps(result,ensure_ascii=False,indent=2));return 0

if __name__=='__main__':raise SystemExit(main())
