"""Identify image/reference and gyro-alignment delays separately on held-out data.

This research report is NOT a deployable calibration patch. Independent reference
velocities must already be in body forward/right axes on the capture clock.
"""
from __future__ import annotations
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from .calibration import _load,least_squares,metrics
from .flow_inputs import digest,paired_sources
from .gyro_window import interval_mean,linear_window_mean

SCHEMA='g9.flow_delay_fit.v1'
FLOW=('t','dt','dx','dy','quality','motion','observation','shutter')
IMU=('t','gx_rad_s','gy_rad_s','gz_rad_s')
REFERENCE=('t','forward_mps','right_mps','height_m')
IMAGE_GRID=tuple(range(0,161,8))
GYRO_GRID=tuple(range(0,81,8))


def columns(data,names,minimum,maximum):
    if any(k not in data for k in names):raise ValueError('Missing columns: '+','.join(k for k in names if k not in data))
    out={k:np.asarray(data[k],dtype=float) for k in names}
    if out['t'].ndim!=1:raise ValueError('Expected a one-dimensional sample clock')
    n=len(out['t'])
    if not minimum<=n<=maximum or any(v.shape!=(n,) or not np.isfinite(v).all() for v in out.values()):
        raise ValueError(f'Expected {minimum}..{maximum} finite rows')
    if np.any(np.diff(out['t'])<=0):raise ValueError('Sample timestamps must increase; do not reorder or join resets')
    return out


def grid(values,maximum):
    values=tuple(values)
    if len(values)<2 or any(isinstance(v,bool) or not isinstance(v,(int,np.integer)) or not 0<=v<=maximum for v in values) or any(b<=a for a,b in zip(values,values[1:])):
        raise ValueError('Delay grid must contain increasing distinct bounded integer milliseconds')
    return values


def prepare(flow,imu,reference,image_grid,gyro_grid):
    f=columns(flow,FLOW,150,50000);g=columns(imu,IMU,2,2000000)
    if any(k not in reference for k in REFERENCE):raise ValueError('Missing reference columns')
    clock=np.asarray(reference['t'],dtype=float)
    valid=np.asarray(reference.get('reference_valid',np.ones(clock.shape)),dtype=float)
    if clock.ndim!=1 or valid.shape!=clock.shape or not np.isin(valid,(0,1)).all():raise ValueError('reference_valid must be a complete 0/1 column')
    sanitized=dict(t=clock)
    for key in REFERENCE[1:]:
        values=np.asarray(reference[key],dtype=float)
        if values.shape!=clock.shape:raise ValueError('Reference column shape mismatch')
        # Unavailable reference rows stay in the clock as interpolation barriers.
        # Their placeholders never contribute to a covered window.
        sanitized[key]=np.where(valid.astype(bool),values,0)
    r=columns(sanitized,REFERENCE,2,2000000)
    for key,lo,hi in (('dx',-32768,32767),('dy',-32768,32767),('quality',0,255),('motion',0,255),('observation',0,255),('shutter',0,0xffffff)):
        if np.any(f[key]!=np.rint(f[key])) or np.any(f[key]<lo) or np.any(f[key]>hi):raise ValueError('Optical counts/status outside wire range')
    if np.any(f['dt']<.002-1e-9) or np.any(f['dt']>.05+1e-9):raise ValueError('Optical interval must be 2..50ms')
    if max(np.max(np.abs(g[k])) for k in IMU[1:])>40:raise ValueError('Gyro history exceeds 40rad/s; inspect axes/units')
    if max(np.max(np.abs(r[k])) for k in REFERENCE[1:3])>10:raise ValueError('Reference speed exceeds supported 10m/s domain')
    mode=f['observation'].astype(int)>>6;motion=f['motion'].astype(int)
    good=(mode<3)&((f['observation'].astype(int)&63)==63)&((motion&1)==0)&(f['quality']>=80)
    good&=(f['dx']>-32768)&(f['dx']<32767)&(f['dy']>-32768)&(f['dy']<32767)
    for m,q,shutter in ((0,25,0xff80),(1,70,0xff80),(2,85,0x025998)):
        good&=~((mode==m)&(f['quality']<q)&(f['shutter']>=shutter))
    active=(motion&128)!=0
    target=np.c_[-np.where(active,f['dx'],0),-np.where(active,f['dy'],0)]
    reference_valid=valid.astype(bool)&(r['height_m']>=.12)&(r['height_m']<=2)
    inverse=np.divide(1,r['height_m'],out=np.zeros(len(r['t'])),where=reference_valid)
    angular=np.c_[r['forward_mps']*inverse,r['right_mps']*inverse,inverse]
    ref_means={};gyro_means={};ref_covered=np.ones(len(f['t']),dtype=bool);gyro_covered=ref_covered.copy()
    for delay in image_grid:
        mean=linear_window_mean(r['t'],angular,f['t']-delay*.001,f['dt'],maximum_gap=.02,sample_valid=reference_valid)
        ref_covered&=np.isfinite(mean).all(axis=1);ref_means[delay]=mean
    for delay in gyro_grid:
        mean=interval_mean(g['t'],np.c_[g['gx_rad_s'],g['gy_rad_s']],f['t']-delay*.001,f['dt'],available_at=f['t'])
        gyro_covered&=np.isfinite(mean).all(axis=1);gyro_means[delay]=mean
    keep=good&ref_covered&gyro_covered
    info=dict(input_rows=len(keep),quality_rejected=int((~good).sum()),retained_rows=int(keep.sum()),
              reference_uncovered_quality_rows=int((good&~ref_covered).sum()),gyro_uncovered_quality_rows=int((good&~gyro_covered).sum()),
              imu_rows=len(g['t']),reference_rows=len(r['t']),reference_invalid_samples=int((~reference_valid).sum()),
              maximum_imu_gap_s=float(np.max(np.diff(g['t']))),maximum_reference_gap_s=float(np.max(np.diff(r['t']))))
    if keep.sum()<100:raise ValueError(f'Too few jointly covered quality windows: {int(keep.sum())}; need 100')
    return dict(dt=f['dt'][keep],target=target[keep],reference={k:v[keep] for k,v in ref_means.items()},
                gyro={k:v[keep] for k,v in gyro_means.items()},info=info)


def design(data,image_delay,gyro_delay):
    ref=data['reference'][image_delay];gyro=data['gyro'][gyro_delay];dt=data['dt']
    # Fit inverse scale and rotation/scale in COUNT space: quantization noise
    # has approximately fixed count magnitude, not fixed rate at variable dt.
    matrix=np.r_[np.c_[ref[:,0]*dt,gyro[:,1]*dt],np.c_[ref[:,1]*dt,-gyro[:,0]*dt]]
    target=np.r_[data['target'][:,0],data['target'][:,1]]
    height=1/ref[:,2]
    return matrix,target,np.r_[height/dt,height/dt]


def residual(data,image_delay,gyro_delay,coefficients):
    matrix,target,conversion=design(data,image_delay,gyro_delay)
    error=matrix@coefficients-target
    return dict(counts=metrics(error),equivalent_mps=metrics(error*conversion/coefficients[0]))


def identify(training,validation,*,training_imu,validation_imu,training_reference,validation_reference,
             image_delays=IMAGE_GRID,gyro_delays=GYRO_GRID):
    images=grid(image_delays,200);gyros=grid(gyro_delays,80)
    train=prepare(training,training_imu,training_reference,images,gyros)
    valid=prepare(validation,validation_imu,validation_reference,images,gyros)
    candidates=[];fits=[]
    for image_delay in images:
        for gyro_delay in gyros:
            row=dict(image_delay_ms=int(image_delay),gyro_alignment_ms=int(gyro_delay))
            matrix,target,_=design(train,image_delay,gyro_delay)
            try:coef,condition,outliers=least_squares(matrix,target)
            except ValueError:
                row.update(usable=False,reason='insufficient excitation or degenerate geometry');candidates.append(row);continue
            if coef[0]<=0 or not .0001<=1/coef[0]<=.01 or not -3<=coef[1]/coef[0]<=3:
                row.update(usable=False,reason='scale/rotation outside supported bounds');candidates.append(row);continue
            stats=residual(train,image_delay,gyro_delay,coef)
            row.update(usable=True,training_count_rms=stats['counts']['rms'],scale=float(1/coef[0]),rotation=float(coef[1]/coef[0]),condition=condition)
            candidates.append(row);fits.append((stats['counts']['rms'],image_delay,gyro_delay,coef,condition,outliers,stats))
    report=dict(schema=SCHEMA,deployable=False,identified=False,model=None,training=None,validation=None,
                coverage=dict(training=train['info'],validation=valid['info']),candidates=candidates,
                image_grid_ms=list(images),gyro_grid_ms=list(gyros),reasons=[],
                method='common windows; count-domain Huber fit; training-only two-delay search; fixed held-out validation',
                limits=['Image delay is relative to the independently aligned reference clock, not proven intrinsic sensor latency.',
                        'Gyro delay is relative to IMU timestamps; do not equate it to image delay or camera-reference offset.',
                        'Reference body velocity/height must be independent; no fitted shifting of the reference clock.',
                        'Small-tilt planar model; no full perspective or yaw-image-rotation model.',
                        'Reference angular-rate ratios are piecewise linear with <=20ms gaps and no extrapolation.',
                        'Gyro uses <=8ms gaps, <=2ms newest hold and no samples acquired after the flow timestamp.',
                        'Grid margins are identifiability diagnostics, not statistical confidence intervals.',
                        'No firmware parameter patch, delayed navigation update or automatic deployment is produced.'])
    if not fits:
        report['reasons'].append('no bounded, sufficiently excited fit');return report
    fits.sort(key=lambda v:v[0]);_,image_delay,gyro_delay,coef,condition,outliers,stats=fits[0]
    profiles={};identifiable={}
    for name,index in (('image_delay_ms',1),('gyro_alignment_ms',2)):
        values=sorted({int(f[index]) for f in fits})
        scores=[(v,min(f[0] for f in fits if f[index]==v)) for v in values]
        ordered=sorted(scores,key=lambda v:v[1]);margin=ordered[1][1]-ordered[0][1] if len(ordered)>1 else None
        identifiable[name]=margin is not None and margin>max(1e-6,ordered[0][1]*.03)
        profiles[name]=dict(scores=[dict(delay_ms=v,rms_counts=s) for v,s in scores],runner_up_margin_counts=margin,
                            identifiable=bool(identifiable[name]))
    held_out=residual(valid,image_delay,gyro_delay,coef)
    validation_passed=held_out['equivalent_mps']['rms']<.08 and held_out['equivalent_mps']['p95']<.15
    report.update(model=dict(image_delay_ms=int(image_delay),gyro_alignment_ms=int(gyro_delay),radians_per_count=float(1/coef[0]),rotation_scale=float(coef[1]/coef[0])),
                  training=stats,validation=held_out,condition=condition,downweighted_training_components=outliers,
                  profiles=profiles,validation_passed=bool(validation_passed))
    if not all(identifiable.values()):report['reasons'].append('delay dimensions are not separately identifiable on the search grid')
    if image_delay==images[-1] or gyro_delay==gyros[-1]:report['reasons'].append('best delay reaches an upper search bound; delay outside the grid remains possible')
    if image_delay==images[0] or gyro_delay==gyros[0]:report['reasons'].append('best delay reaches a lower search bound; zero/sub-grid or negative relative offset is unresolved')
    if not validation_passed:report['reasons'].append('independent validation residual exceeds limits')
    if stats['equivalent_mps']['rms']>=.08:report['reasons'].append('training residual exceeds limits')
    report['identified']=not report['reasons']
    return report


def reference_sources(flow,reference,metadata):
    note=json.loads(metadata.read_text(encoding='utf-8-sig'))
    if not isinstance(note,dict) or any(not isinstance(note.get(k),str) or not note[k].strip() for k in ('source','time_alignment_record')):
        raise ValueError('Reference requires source and measured time-alignment record')
    if note.get('shared_clock') is not True or note.get('independent_reference') is not True or note.get('velocity_frame')!='body_forward_right':
        raise ValueError('Declare an independent reference in body_forward_right on the capture clock')
    if note.get('flow_sha256')!=digest(flow) or note.get('reference_sha256')!=digest(reference):raise ValueError('Reference/flow file hashes do not match alignment metadata')
    return dict(path=str(reference),sha256=digest(reference),metadata=note,metadata_sha256=digest(metadata))


def load_reference(path):
    with path.open(encoding='utf-8-sig',newline='') as f:
        reader=csv.DictReader(f)
        if not reader.fieldnames or not set(REFERENCE)<=set(reader.fieldnames):raise ValueError('Missing reference columns')
        data={key:[] for key in (*REFERENCE,'reference_valid')}
        for row in reader:
            valid=float(row['reference_valid']) if 'reference_valid' in reader.fieldnames else 1.
            data['reference_valid'].append(valid);data['t'].append(float(row['t']))
            for key in REFERENCE[1:]:data[key].append(float(row[key]) if row[key] and row[key].strip() else np.nan)
    return {key:np.asarray(value) for key,value in data.items()}


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('training',type=Path);p.add_argument('validation',type=Path)
    for name in ('training-imu','validation-imu','training-reference','validation-reference','training-reference-metadata','validation-reference-metadata'):
        p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--imu-alignment',type=Path)
    p.add_argument('--image-max-ms',type=int,default=160,help='8ms grid upper bound, 16..200ms')
    p.add_argument('--output',type=Path,required=True);a=p.parse_args(argv)
    if not 16<=a.image_max_ms<=200 or a.image_max_ms%8:raise ValueError('Image maximum must be 16..200ms in 8ms steps')
    inputs=[value for key,value in vars(a).items() if key!='output' and isinstance(value,Path)]
    inputs.extend(path.with_suffix(path.suffix+'.json') for path in list(inputs) if path.suffix=='.csv')
    for path in inputs:
        if path.resolve()==a.output.resolve() or (path.exists() and a.output.exists() and path.samefile(a.output)):
            raise ValueError('Output must not overwrite input evidence')
    sources=paired_sources(a.training,a.validation,a.training_imu,a.validation_imu,a.imu_alignment,flow_sensor='flow_raw')
    references={name:reference_sources(getattr(a,name),getattr(a,name+'_reference'),getattr(a,name+'_reference_metadata')) for name in ('training','validation')}
    if references['training']['sha256']==references['validation']['sha256']:raise ValueError('Training and validation reference files must be independent captures')
    report=identify(_load(a.training),_load(a.validation),training_imu=_load(a.training_imu),validation_imu=_load(a.validation_imu),
                    training_reference=load_reference(a.training_reference),validation_reference=load_reference(a.validation_reference),image_delays=tuple(range(0,a.image_max_ms+1,8)))
    report.update(sources=sources,references=references)
    paths=[Path(__file__),Path(__file__).with_name('gyro_window.py'),Path(__file__).with_name('calibration.py')]
    report['source_sha256']={path.name:digest(path) for path in paths}
    a.output.write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2),encoding='utf-8')
    print(str(a.output)+(': independently identified; research only' if report['identified'] else ': not identified; inspect reasons'))
    return 0 if report['identified'] else 2


if __name__=='__main__':raise SystemExit(main())
