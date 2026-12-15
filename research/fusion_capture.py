"""Convert dedicated bench captures into timestamped fusion replay events.

Does not interpolate lost bursts. Magnetometer events require an explicit
calibration artifact; raw chip counts are never labelled calibrated field units.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
from pathlib import Path
from groundstation.calibration import validate_report
from .capture import CaptureReader,SensorSamples,mapped_imu,flow_interval,ensure_distinct,save_report
from .fusion import FIELDS

def export(source,destination,calibrations=()):
    source,destination=Path(source),Path(destination);ensure_distinct(source,destination)
    patches={};artifacts={};config={}
    for path in calibrations:
        artifact=json.loads(Path(path).read_text(encoding='utf-8-sig'));patch=validate_report(artifact);kind=artifact['kind']
        if kind in patches:raise ValueError('Multiple calibration files for the same sensor')
        patches[kind]=patch;artifacts[kind]=hashlib.sha256(Path(path).read_bytes()).hexdigest()
        if kind=='optical_flow':config.update(scale=patch[7],rotation=patch[8],delay_ms=int(patch[18]))
        if kind=='magnetometer':config.update(mag_reference=patch[12],declination=patch[13])
    def calibrate(v,kind,base):
        if kind not in patches:return v
        patch=patches[kind];center=[v[j]-patch[base+j] for j in range(3)]
        return [sum(patch[base+3+i*3+j]*center[j] for j in range(3)) for i in range(3)]
    report=dict(schema='g9.fusion_capture.v2',rows=0,flow_gaps_rejected=0,negative_imu_times_omitted=0,
        magnetic_omitted_without_calibration='magnetometer' not in patches,calibration_sha256=artifacts,configuration=config,
        flow_interval='v2 published interval 2..50ms; v1 only adjacent 8ms timestamps',
        schedule='distinct IMU acquisition rows; newest available slow observation per sensor; no invented IMU samples')
    samples=SensorSamples(report)
    try:
        with CaptureReader(source,report) as capture,destination.open('w',encoding='utf-8-sig',newline='') as out:
            writer=csv.DictWriter(out,fieldnames=FIELDS);writer.writeheader()
            for packet,elapsed in capture:
                acquired=samples.take(packet,'imu',elapsed,.02)
                if acquired is None:continue
                timestamp=round(acquired[0],6)
                if timestamp<0:report['negative_imu_times_omitted']+=1;continue
                imu=mapped_imu(packet)
                imu=[*calibrate(imu[:3],'accelerometer',32),*calibrate(imu[3:],'gyroscope',48)]
                row=dict(zip(FIELDS[:7],[timestamp,*imu]))
                for sensor in ('range','baro','flow','mag'):
                    # A slow event newer than this held IMU belongs to a later row.
                    age=((packet['now_ms']-packet[sensor+'_ms'])&0xffffffff)/1000
                    if elapsed-age>timestamp+1e-9:continue
                    observation=samples.take(packet,sensor,elapsed,.02 if sensor=='flow' else .12)
                    if observation is None:continue
                    when,old=observation;when=round(when,6)
                    if when<0:continue
                    if sensor=='range' and packet['range_status']==0:
                        row.update(range_t=when,range_m=packet['range_m'])
                    elif sensor=='baro' and 30000<packet['pressure']<120000:
                        row.update(baro_t=when,baro_height_m=44330*(1-(packet['pressure']/101325)**(1/5.255)))
                    elif sensor=='flow':
                        dt=flow_interval(packet,old)
                        if dt is None:report['flow_gaps_rejected']+=1;continue
                        row.update(flow_t=when,flow_dt=dt,**{k:packet[k] for k in ('dx','dy','quality','observation','motion','shutter')})
                    elif sensor=='mag' and 'magnetometer' in patches:
                        mx,my,mz=calibrate([packet['mx'],packet['my'],packet['mz']],'magnetometer',64)
                        row.update(mag_t=when,mx=mx,my=my,mz=mz)
                writer.writerow(row);report['rows']+=1
        if report['rows']<2:raise ValueError('Too few capture samples')
        report['complete']=True
    except BaseException as exc:
        report['error']=str(exc) or type(exc).__name__;raise
    finally:
        save_report(destination,report)
        destination.with_suffix(destination.suffix+'.config.json').write_text(json.dumps(config,indent=2),encoding='utf-8')

    return report

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('input',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--calibration',type=Path,action='append',default=[]);a=p.parse_args(argv)
    print(json.dumps(export(a.input,a.output,a.calibration),ensure_ascii=False,indent=2));return 0
if __name__=='__main__':raise SystemExit(main())
