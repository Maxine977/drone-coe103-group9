"""Bind separate flow/IMU CSVs to a common clock without estimating hidden offsets."""
import hashlib
import json
from groundstation.calibration import validate_flow_imu_sources


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def paired_sources(training,validation,training_imu,validation_imu,alignment_path=None,*,flow_sensor='flow'):
    if flow_sensor not in ('flow','flow_raw'):raise ValueError('Unknown flow source sensor')
    paths=dict(training=training,validation=validation,training_imu=training_imu,validation_imu=validation_imu)
    sources={key:str(path) for key,path in paths.items()}
    sources.update({key+'_sha256':digest(path) for key,path in paths.items()})
    if sources['training_sha256']==sources['validation_sha256']:raise ValueError('Training and validation files are byte-identical')
    if alignment_path:
        alignment=json.loads(alignment_path.read_text(encoding='utf-8-sig'))
        if not isinstance(alignment,dict) or alignment.get('mode')!='declared-shared-clock':
            raise ValueError('Explicit alignment metadata must declare a shared clock')
        sources['imu_alignment_sha256']=digest(alignment_path)
    else:
        alignment=dict(schema='g9.flow_imu_alignment.v1',mode='capture-export')
        for name in ('training','validation'):
            pair={};raw_hashes=[];origins=[]
            for suffix,sensor in (('',flow_sensor),('_imu','imu')):
                key=name+suffix;path=paths[key];sidecar=path.with_suffix(path.suffix+'.json')
                if not sidecar.exists():
                    raise ValueError('Regenerate flow and IMU exports from the same capture, or provide --imu-alignment metadata')
                report=json.loads(sidecar.read_text(encoding='utf-8-sig'))
                if not isinstance(report,dict) or report.get('schema')!='g9.capture.export.v2' or report.get('complete') is not True or report.get('sensor')!=sensor:
                    raise ValueError('Incomplete or wrong-sensor capture export report')
                if report.get('output_sha256')!=sources[key+'_sha256']:
                    raise ValueError('Capture export CSV hash mismatch; regenerate the export or declare transformed clock metadata')
                raw_hashes.append(report.get('input_sha256'));origins.append(report.get('time_origin'))
                pair[('imu' if suffix else 'flow')+'_sha256']=sources[key+'_sha256']
                pair[sensor+'_export_sha256']=digest(sidecar)
            if raw_hashes[0]!=raw_hashes[1] or not origins[0] or origins[0]!=origins[1]:
                raise ValueError('Flow and IMU exports must share one raw capture and time origin')
            pair['capture_sha256']=raw_hashes[0];alignment[name]=pair
    sources['imu_alignment']=alignment
    validate_flow_imu_sources(sources)
    return sources
