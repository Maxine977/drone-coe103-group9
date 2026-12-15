"""Validate offline calibration artifacts without importing NumPy into the UI."""
import math
from .parameters import CATALOG

ALLOWED={
    'accelerometer':set(range(32,44))|{19},
    'gyroscope':set(range(48,60))|{20},
    'magnetometer':set(range(64,76))|{11,12,13},
    'optical_flow':{7,8,18},
}

def _hash(value):
    return isinstance(value,str) and len(value)==64 and all(c in '0123456789abcdef' for c in value)

def validate_flow_imu_sources(sources):
    """Check declared clock pairing and file identity, not physical authenticity."""
    if not isinstance(sources,dict):raise ValueError('Missing flow/IMU provenance')
    hashes=[sources.get(k) for k in ('training_imu_sha256','validation_imu_sha256')]
    if not all(_hash(h) for h in hashes) or hashes[0]==hashes[1]:raise ValueError('Distinct training/validation IMU hashes required')
    alignment=sources.get('imu_alignment')
    if not isinstance(alignment,dict) or alignment.get('schema')!='g9.flow_imu_alignment.v1' or alignment.get('mode') not in ('capture-export','declared-shared-clock'):
        raise ValueError('Missing flow/IMU time alignment provenance')
    capture_hashes=[]
    for name in ('training','validation'):
        pair=alignment.get(name)
        if not isinstance(pair,dict) or not _hash(pair.get('flow_sha256')) or pair['flow_sha256']!=sources.get(name+'_sha256') or pair.get('imu_sha256')!=sources.get(name+'_imu_sha256'):
            raise ValueError('Flow/IMU alignment hashes do not match the input files')
        if alignment['mode']=='capture-export':
            if not _hash(pair.get('capture_sha256')):raise ValueError('Missing shared capture hash')
            capture_hashes.append(pair['capture_sha256'])
        elif pair.get('shared_clock') is not True or any(not isinstance(pair.get(k),str) or not pair[k].strip() for k in ('source','time_alignment_record')):
            raise ValueError('Explicit shared clock and measured alignment record required')
    if capture_hashes and capture_hashes[0]==capture_hashes[1]:raise ValueError('Training and validation must use separate raw captures')

def validate_report(report):
    if not isinstance(report,dict) or report.get('schema')!='g9.calibration.v1' or report.get('configuration_schema')!=1:
        raise ValueError('Unsupported calibration/configuration schema')
    kind=report.get('kind')
    if kind not in ALLOWED or report.get('accepted') is not True:raise ValueError('Calibration has not passed independent validation')
    if kind=='optical_flow':
        details=report.get('details',{})
        if not isinstance(details,dict) or details.get('gyro_alignment')!='interval-linear-v1':
            raise ValueError('Regenerate optical-flow calibration using interval-linear-v1 gyro alignment')
        if details.get('gyro_source')=='separate-imu-v1':validate_flow_imu_sources(report.get('sources'))
        elif details.get('gyro_source') not in (None,'flow-endpoints-v1'):raise ValueError('Unknown optical-flow gyro source')
    sources=report.get('sources',{});hashes=[sources.get(k,'') for k in ('training_sha256','validation_sha256')]
    if any(not isinstance(h,str) or len(h)!=64 or any(c not in '0123456789abcdef' for c in h) for h in hashes) or hashes[0]==hashes[1]:
        raise ValueError('Distinct training/validation capture hashes required')
    for key in ('training','validation'):
        stats=report.get(key,{})
        if not isinstance(stats.get('samples'),int) or stats['samples']<1:raise ValueError('Missing calibration sample counts')
        if any(not isinstance(stats.get(k),(int,float)) or not math.isfinite(stats[k]) or stats[k]<0 for k in ('rms','mean','p95','maximum')):
            raise ValueError('Invalid residual statistics')
    raw=report.get('parameters',{})
    if not isinstance(raw,dict) or any(not isinstance(k,str) or not k.isdecimal() for k in raw):raise ValueError('Invalid parameter patch')
    patch={int(k):v for k,v in raw.items()}
    if set(patch)!=ALLOWED[kind] or len(patch)!=len(raw):raise ValueError('Calibration patch contains unrelated or missing parameter IDs')
    catalogue={p['id']:p for p in CATALOG}
    for id_,v in patch.items():
        p=catalogue[id_]
        if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or not p['minimum']<=v<=p['maximum']:
            raise ValueError(f'Invalid parameter {id_}')
        if p['step']!='any' and v%p['step']!=0:raise ValueError(f'Invalid parameter {id_} step')
    for enable in (11,19,20):
        if patch.get(enable,0)!=0:raise ValueError('Calibration import must leave sensor activation disabled')
    return patch
