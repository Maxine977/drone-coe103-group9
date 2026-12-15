"""Independent-capture sensor calibration, validation and schema-1 parameter patches.

The firmware convention is corrected = matrix @ (mapped_raw - bias).
Accelerometer input is negative specific force / g, stationary level z=+1.
Gyro input is body rad/s. Magnetometer input is chip raw counts.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from .gyro_window import interval_mean,ALIGNMENT

SCHEMA='g9.calibration.v1'

def vectors(value, minimum=1):
    value=np.asarray(value,dtype=float)
    if value.ndim!=2 or value.shape[1]!=3 or len(value)<minimum or not np.isfinite(value).all():
        raise ValueError(f'Expected at least {minimum} finite xyz samples')
    return value

def metrics(error):
    error=np.asarray(error,dtype=float)
    if error.ndim==2:error=np.linalg.norm(error,axis=1)
    error=np.abs(error)
    return dict(samples=len(error),rms=float(np.sqrt(np.mean(error**2))),mean=float(np.mean(error)),
                p95=float(np.quantile(error,.95,method='higher')),maximum=float(np.max(error)))

def least_squares(design,target):
    """Column equilibration plus Huber IRLS; retain all-sample residual metrics."""
    scale=np.linalg.norm(design,axis=0)
    if np.any(scale<1e-12):raise ValueError('Calibration motion does not excite every fitted parameter')
    normalized=design/scale
    singular=np.linalg.svd(normalized,compute_uv=False)
    condition=float(singular[0]/max(singular[-1],1e-30))
    if condition>1e5:raise ValueError('Degenerate calibration geometry')
    weights=np.ones(len(design))
    for _ in range(8):
        root=np.sqrt(weights)
        fit=np.linalg.lstsq(normalized*root[:,None],target*root if target.ndim==1 else target*root[:,None],rcond=None)[0]
        residual=normalized@fit-target
        norm=np.abs(residual) if residual.ndim==1 else np.linalg.norm(residual,axis=1)
        sigma=max(float(np.median(norm))*1.4826,1e-9)
        weights=np.minimum(1.,2.5*sigma/np.maximum(norm,1e-12))
    return fit/scale if fit.ndim==1 else fit/scale[:,None],condition,int(np.sum(weights<.5))

def _patch(first,bias,matrix):
    result={str(first+i):float(v) for i,v in enumerate(np.r_[bias,np.asarray(matrix).ravel()])}
    from groundstation.parameters import CATALOG
    catalog={p['id']:p for p in CATALOG}
    for key,value in result.items():
        p=catalog[int(key)]
        if not math.isfinite(value) or not p['minimum']<=value<=p['maximum']:raise ValueError(f'Calibration exceeds firmware parameter {key} range')
    row_norm=np.linalg.norm(matrix,axis=1)
    if abs(np.linalg.det(matrix))<=.05*np.prod(row_norm):raise ValueError('Calibration matrix is nearly singular')
    if first!=64 and (np.any(row_norm<.5) or np.any(row_norm>2)):raise ValueError('IMU correction exceeds firmware row norm limits')
    if first==64 and (np.any(row_norm<.00001) or np.any(row_norm>20)):raise ValueError('Magnetic correction exceeds firmware limits')
    return result

def _report(kind,parameters,training,validation,accepted,**details):
    return dict(schema=SCHEMA,configuration_schema=1,kind=kind,accepted=bool(accepted),parameters=parameters,
                training=training,validation=validation,details=details,
                activation='disabled; verify axes and operating conditions before explicitly enabling')

def _six_faces(reference,minimum_each):
    reference=vectors(reference)
    faces=np.r_[np.eye(3),-np.eye(3)]
    distance=np.linalg.norm(reference[:,None,:]-faces[None,:,:],axis=2)
    labels=np.argmin(distance,axis=1)
    if np.any(np.min(distance,axis=1)>.001) or np.any(np.bincount(labels,minlength=6)<minimum_each):
        raise ValueError('All six +/- body-axis faces require independent static samples')
    return reference

def accelerometer(train,reference,validation,validation_reference):
    train=vectors(train,60);reference=_six_faces(reference,10)
    validation=vectors(validation,12);validation_reference=_six_faces(validation_reference,2)
    if train.shape!=reference.shape or validation.shape!=validation_reference.shape:raise ValueError('Reference/sample count mismatch')
    affine,condition,outliers=least_squares(np.c_[train,np.ones(len(train))],reference)
    matrix=affine[:3].T;bias=-np.linalg.solve(matrix,affine[3])
    parameters=_patch(32,bias,matrix);parameters['19']=0.
    tr=metrics((train-bias)@matrix.T-reference);va=metrics((validation-bias)@matrix.T-validation_reference)
    return _report('accelerometer',parameters,tr,va,va['rms']<=.03 and va['maximum']<=.1 and outliers<=len(train)*.1,
                   bias=bias.tolist(),matrix=matrix.tolist(),condition=condition,downweighted_samples=outliers,error_unit='g')

def gyroscope(train,train_down,validation,validation_down):
    train=vectors(train,100);validation=vectors(validation,50)
    for gyro,down in ((train,train_down),(validation,validation_down)):
        down=vectors(down,len(gyro))
        if len(down)!=len(gyro) or np.max(np.abs(np.linalg.norm(down,axis=1)-1))>.08 or \
           np.max(np.linalg.norm(down-np.mean(down,axis=0),axis=1))>.04:
            raise ValueError('Gyro bias capture must remain stationary in one orientation')
    bias=np.median(train,axis=0);matrix=np.eye(3);parameters=_patch(48,bias,matrix);parameters['20']=0.
    tr=metrics(train-bias);va=metrics(validation-bias)
    return _report('gyroscope',parameters,tr,va,tr['rms']<.02 and va['rms']<.02 and va['maximum']<.08,
                   bias=bias.tolist(),matrix=matrix.tolist(),error_unit='rad/s',scale_identified=False)

def _coverage(raw):
    centered=raw-np.mean(raw,axis=0);cov=np.linalg.eigvalsh(np.cov(centered.T))
    if cov[0]<=0 or cov[0]/cov[-1]<.05:raise ValueError('Magnetic capture must cover 3-D orientations, not a flat circle')
    octants=np.sum((centered>0)*np.array([1,2,4]),axis=1)
    if np.any(np.bincount(octants,minlength=8)<3):raise ValueError('Magnetic capture does not cover all eight octants')

def magnetometer(train,validation,*,body_rotation,field_magnitude,declination):
    train=vectors(train,200);validation=vectors(validation,100);_coverage(train);_coverage(validation)
    rotation=np.asarray(body_rotation,dtype=float)
    if rotation.shape!=(3,3) or not np.isfinite(rotation).all() or not np.allclose(rotation@rotation.T,np.eye(3),atol=1e-5) or np.linalg.det(rotation)<.999:
        raise ValueError('Provide an explicitly verified proper rotation from sensor axes to body axes')
    if not 5<=field_magnitude<=20000 or not -math.pi<=declination<=math.pi:raise ValueError('Invalid field magnitude/declination')
    center=np.mean(train,axis=0);scale=float(np.sqrt(np.mean((train-center)**2)));xyz=(train-center)/scale;x,y,z=xyz.T
    design=np.c_[x*x,y*y,z*z,2*x*y,2*x*z,2*y*z,x,y,z]
    fit,condition,outliers=least_squares(design,np.ones(len(train)))
    q=np.array([[fit[0],fit[3],fit[4]],[fit[3],fit[1],fit[5]],[fit[4],fit[5],fit[2]]]);b=-.5*np.linalg.solve(q,fit[6:])
    denominator=1+b@q@b
    if denominator<=0:raise ValueError('Fitted magnetic quadric is not an ellipsoid')
    eigen,basis=np.linalg.eigh(q/denominator)
    if np.min(eigen)<=0 or np.max(eigen)/np.min(eigen)>100:raise ValueError('Nonpositive or poorly conditioned magnetic ellipsoid')
    correction=basis@np.diag(np.sqrt(eigen))@basis.T
    bias=center+scale*b;matrix=rotation@correction*(field_magnitude/scale)
    parameters=_patch(64,bias,matrix);parameters.update({'11':0.,'12':float(field_magnitude),'13':float(declination)})
    tr=metrics(np.linalg.norm((train-bias)@matrix.T,axis=1)-field_magnitude)
    va=metrics(np.linalg.norm((validation-bias)@matrix.T,axis=1)-field_magnitude)
    return _report('magnetometer',parameters,tr,va,va['rms']<=field_magnitude*.05 and va['p95']<=field_magnitude*.1 and outliers<=len(train)*.1,
                   bias=bias.tolist(),matrix=matrix.tolist(),condition=condition,downweighted_samples=outliers,
                   error_unit='field units',heading_validated=False,
                   limitation='Ellipsoid fitting cannot identify mounting rotation, magnetic north or motor-current interference')

FLOW_FIELDS=('t','dt','dx','dy','height_m','gyro_x_rad_s','gyro_y_rad_s','forward_mps','right_mps','quality')
def _flow_data(data,imu=None):
    keys=FLOW_FIELDS if imu is None else tuple(k for k in FLOW_FIELDS if not k.startswith('gyro_'))
    if any(k not in data for k in keys):raise ValueError('Missing required flow columns')
    result={key:np.asarray(data[key],dtype=float) for key in keys}
    n=len(result['t'])
    if n<150 or any(v.ndim!=1 or len(v)!=n or not np.isfinite(v).all() for v in result.values()):raise ValueError('Flow fitting requires at least 150 finite synchronized samples')
    intervals=np.diff(result['t'])
    if np.any(intervals<=0):raise ValueError('Flow timestamps must increase')
    if imu is None and np.max(intervals)>.020001:raise ValueError('Flow/gyro calibration requires <=20 ms timestamp spacing; split longer gaps or supply separate IMU history')
    if np.any(result['dt']<.002) or np.any(result['dt']>.05):raise ValueError('Flow integration interval outside 2..50 ms')
    if imu is None:
        gyro_t=result['t'];gyro=np.c_[result['gyro_x_rad_s'],result['gyro_y_rad_s']]
    else:
        if any(k not in imu for k in ('t','gx_rad_s','gy_rad_s','gz_rad_s')):raise ValueError('Separate IMU requires t,gx_rad_s,gy_rad_s,gz_rad_s in body rad/s')
        gyro_t=np.asarray(imu['t'],dtype=float);columns=[np.asarray(imu[k],dtype=float) for k in ('gx_rad_s','gy_rad_s','gz_rad_s')]
        if gyro_t.ndim!=1 or len(gyro_t)<2 or not np.isfinite(gyro_t).all() or any(v.shape!=gyro_t.shape or not np.isfinite(v).all() for v in columns):
            raise ValueError('Invalid finite timestamped IMU history')
        gyro=np.column_stack(columns)[:,:2]
    quality=(result['quality']>=80)&(result['height_m']>=.12)&(result['height_m']<=2)
    covered=np.ones(n,dtype=bool);means={}
    # Every delay candidate uses the same rows; no candidate gets to win by
    # silently dropping a different set of hard observations around gyro gaps.
    for delay_ms in range(0,81,8):
        means[delay_ms]=interval_mean(gyro_t,gyro,result['t']-delay_ms/1000,result['dt'],available_at=result['t'])
        covered&=np.isfinite(means[delay_ms]).all(axis=1)
    good=quality&covered
    if np.count_nonzero(good)<100:raise ValueError('Too few quality flow observations with covered gyro windows')
    result['_gyro_means']=means
    info=dict(input_flow_rows=n,quality_rejected_rows=int((~quality).sum()),
              uncovered_quality_rows=int((quality&~covered).sum()),retained_rows=int(good.sum()),
              imu_samples=len(gyro_t),imu_start_s=float(gyro_t[0]),imu_end_s=float(gyro_t[-1]),
              maximum_imu_gap_s=float(np.max(np.diff(gyro_t))),maximum_flow_gap_s=float(np.max(intervals)))
    return result,good,info

def _flow_matrix(data,good,delay_ms):
    mean=data['_gyro_means'][delay_ms][good]
    if not np.isfinite(mean).all():raise ValueError('Gyro history does not cover complete optical windows')
    gx,gy=mean.T
    h=data['height_m'][good]
    # Counts are quantized measurements, not noise-free regressors. Fit inverse
    # scale to counts to avoid errors-in-variables attenuation at low speed.
    design=np.r_[np.c_[data['forward_mps'][good]/h,gy],np.c_[data['right_mps'][good]/h,-gx]]
    target=np.r_[-data['dx'][good]/data['dt'][good],-data['dy'][good]/data['dt'][good]]
    return design,target,np.r_[h,h]

def optical_flow(train,validation,*,training_imu=None,validation_imu=None):
    if (training_imu is None)!=(validation_imu is None):raise ValueError('Provide both training and validation IMU histories')
    train,good,train_info=_flow_data(train,training_imu);validation,valid,valid_info=_flow_data(validation,validation_imu);candidates=[]
    for delay_ms in range(0,81,8):
        design,target,height=_flow_matrix(train,good,delay_ms)
        fit,condition,outliers=least_squares(design,target)
        if fit[0]<=0:continue
        scale,rotation=1/float(fit[0]),float(fit[1]/fit[0])
        if not .0001<=scale<=.01 or not -3<=rotation<=3:continue
        stats=metrics((design@fit-target)*height/fit[0])
        candidates.append((stats['rms'],delay_ms,fit,condition,outliers,stats))
    if not candidates:raise ValueError('Optical flow fit exceeds firmware bounds; check axes/units')
    candidates.sort(key=lambda x:x[0]);_,delay,fit,condition,outliers,tr=candidates[0]
    scale,rotation=1/float(fit[0]),float(fit[1]/fit[0])
    design,target,height=_flow_matrix(validation,valid,delay)
    va=metrics((design@fit-target)*height/fit[0])
    identifiable=len(candidates)>1 and candidates[1][0]-candidates[0][0]>max(1e-6,candidates[0][0]*.03)
    return _report('optical_flow',{'7':scale,'8':rotation,'18':float(delay)},tr,va,
                   va['rms']<.08 and va['p95']<.15 and identifiable,condition=condition,downweighted_samples=outliers,
                   error_unit='m/s per component',delay_identifiable=bool(identifiable),gyro_alignment=ALIGNMENT,
                   gyro_source='flow-endpoints-v1' if training_imu is None else 'separate-imu-v1',
                   gyro_availability='at-or-before-flow-timestamp',
                   gyro_history=dict(training=train_info,validation=valid_info),
                   retained_training_rows=int(good.sum()),retained_validation_rows=int(valid.sum()),
                   delay_candidates=[dict(delay_ms=v[1],rms_mps=v[0]) for v in sorted(candidates,key=lambda x:x[1])])

def _load(path):
    with path.open(newline='',encoding='utf-8-sig') as f:
        rows=list(csv.DictReader(f))
    if not rows:raise ValueError('Empty calibration CSV')
    return {key:np.array([float(r[key]) for r in rows]) for key in rows[0] if all(r[key].strip() for r in rows)}

def _columns(data,names):return np.column_stack([data[k] for k in names])

def extract_recording(source,destination,sensor):
    from groundstation.recording import samples
    group='raw_imu' if sensor=='imu' else 'magnetic';previous=None;elapsed=0.
    with destination.open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f);writer.writerow(('t','ax_g','ay_g','az_g','gx_rad_s','gy_rad_s','gz_rad_s','ref_x','ref_y','ref_z') if sensor=='imu' else ('t','mx','my','mz'))
        for sample in samples(source):
            if sample['name']!=group:continue
            timestamp=sample['sample_ms']
            if previous is not None:
                delta=(timestamp-previous)&0xffffffff
                if delta==0:continue
                if delta>0x7fffffff:raise ValueError('Recording crosses an aircraft clock reset; split captures first')
                elapsed+=delta/1000
            previous=timestamp;v=sample['values']
            if sensor=='imu':
                writer.writerow((elapsed,-v['ay']/2048,-v['ax']/2048,v['az']/2048,v['gy']/16*math.pi/180,v['gx']/16*math.pi/180,-v['gz']/16*math.pi/180,'','',''))
            else:writer.writerow((elapsed,v['mx'],v['my'],v['mz']))

def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__);sub=parser.add_subparsers(dest='kind',required=True)
    for kind in ('accelerometer','gyroscope','magnetometer','optical_flow'):
        fit=sub.add_parser(kind);fit.add_argument('training',type=Path);fit.add_argument('validation',type=Path);fit.add_argument('--output',type=Path,required=True)
        if kind=='magnetometer':
            fit.add_argument('--rotation',type=Path,required=True);fit.add_argument('--field',type=float,required=True);fit.add_argument('--declination',type=float,required=True)
        if kind=='optical_flow':
            fit.add_argument('--training-imu',type=Path,help='separate high-rate body gyro CSV from the training capture')
            fit.add_argument('--validation-imu',type=Path,help='separate high-rate body gyro CSV from the validation capture')
            fit.add_argument('--imu-alignment',type=Path,help='explicit shared-clock metadata for externally prepared CSVs; otherwise verify capture export reports')
    extract=sub.add_parser('extract');extract.add_argument('source',type=Path);extract.add_argument('destination',type=Path);extract.add_argument('--sensor',choices=('imu','magnetic'),required=True)
    args=parser.parse_args(argv)
    if args.kind=='extract':extract_recording(args.source,args.destination,args.sensor);return 0
    inputs=[args.training,args.validation]
    if args.kind=='optical_flow':
        if bool(args.training_imu)!=bool(args.validation_imu):raise ValueError('Provide both training and validation IMU files')
        if args.imu_alignment and not args.training_imu:raise ValueError('--imu-alignment requires separate IMU files')
        inputs.extend(p for p in (args.training_imu,args.validation_imu,args.imu_alignment) if p)
        inputs.extend(p.with_suffix(p.suffix+'.json') for p in list(inputs) if p.suffix=='.csv')
    elif args.kind=='magnetometer':inputs.append(args.rotation)
    for path in inputs:
        if args.output.resolve()==path.resolve() or (args.output.exists() and path.exists() and args.output.samefile(path)):
            raise ValueError('Calibration output must not overwrite input evidence')
    if args.training.resolve()==args.validation.resolve():raise ValueError('Validation must be a separate capture')
    hashes=[hashlib.sha256(p.read_bytes()).hexdigest() for p in (args.training,args.validation)]
    if hashes[0]==hashes[1]:raise ValueError('Training and validation files are byte-identical')
    train=_load(args.training);valid=_load(args.validation);acc=('ax_g','ay_g','az_g');gyro=('gx_rad_s','gy_rad_s','gz_rad_s')
    if args.kind=='accelerometer':result=accelerometer(_columns(train,acc),_columns(train,('ref_x','ref_y','ref_z')),_columns(valid,acc),_columns(valid,('ref_x','ref_y','ref_z')))
    elif args.kind=='gyroscope':result=gyroscope(_columns(train,gyro),_columns(train,acc),_columns(valid,gyro),_columns(valid,acc))
    elif args.kind=='magnetometer':result=magnetometer(_columns(train,('mx','my','mz')),_columns(valid,('mx','my','mz')),
        body_rotation=json.loads(args.rotation.read_text(encoding='utf-8-sig')),field_magnitude=args.field,declination=args.declination)
    else:
        if args.training_imu:
            from .flow_inputs import paired_sources
            provenance=paired_sources(args.training,args.validation,args.training_imu,args.validation_imu,args.imu_alignment)
            result=optical_flow(train,valid,training_imu=_load(args.training_imu),validation_imu=_load(args.validation_imu))
        else:result=optical_flow(train,valid)
    result['sources']=dict(training=str(args.training),validation=str(args.validation),training_sha256=hashes[0],validation_sha256=hashes[1])
    if args.kind=='optical_flow' and args.training_imu:result['sources']=provenance
    args.output.write_text(json.dumps(result,ensure_ascii=False,allow_nan=False,indent=2),encoding='utf-8')
    print(f'{args.output}: '+('accepted for staging; activation still explicit' if result['accepted'] else 'validation failed; do not apply'))
    return 0 if result['accepted'] else 2

if __name__=='__main__':raise SystemExit(main())
