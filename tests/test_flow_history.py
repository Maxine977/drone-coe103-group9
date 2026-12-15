"""Independent analytic motion and capture-to-calibration integration checks."""
import copy
import csv
import hashlib
import json
from pathlib import Path
import struct
import tempfile
import unittest
import numpy as np
from groundstation.calibration import validate_report
from research.calibration import optical_flow,main
from research.capture import export,Reference
from research.flow_inputs import paired_sources
from test_capture import packet2,checksum


def analytic_capture(phase,seconds=12):
    durations=np.resize([.008,.016,.032,.05],1000)
    t=.2+np.cumsum(durations);keep=t<seconds;t=t[keep];dt=durations[keep]
    scale=.0022;rotation=1.4;h=np.full(len(t),.4);delay=.048
    gx=.8*(np.cos(23*(t+phase-delay-dt))-np.cos(23*(t+phase-delay)))/(23*dt)
    gy=.7*(np.sin(19*(t+phase-delay))-np.sin(19*(t+phase-delay-dt)))/(19*dt)
    forward=.15*np.sin(.8*(t+phase));right=.12*np.cos(.7*(t+phase))
    flow=dict(t=t,dt=dt,dx=np.round(-(forward/h+gy*rotation)*dt/scale),
              dy=np.round(-(right/h-gx*rotation)*dt/scale),height_m=h,
              forward_mps=forward,right_mps=right,quality=np.full(len(t),100))
    it=np.arange(0,seconds+.004,.002)
    imu=dict(t=it,gx_rad_s=.8*np.sin(23*(it+phase)),gy_rad_s=.7*np.cos(19*(it+phase)),gz_rad_s=np.zeros(len(it)))
    return flow,imu


def write_csv(path,columns):
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(columns);w.writerows(zip(*columns.values()))


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def write_declared(root,flow,imu,validation,vimu):
    paths=[root/name for name in ('train.csv','imu.csv','valid.csv','vimu.csv')]
    for path,data in zip(paths,(flow,imu,validation,vimu)):write_csv(path,data)
    record=dict(schema='g9.flow_imu_alignment.v1',mode='declared-shared-clock')
    for name,p,q in (('training',paths[0],paths[1]),('validation',paths[2],paths[3])):
        record[name]=dict(flow_sha256=sha(p),imu_sha256=sha(q),shared_clock=True,
                          source='analytic fixture, not a physical measurement',time_alignment_record='same synthetic time variable')
    metadata=root/'alignment.json';metadata.write_text(json.dumps(record),encoding='utf-8')
    return paths,metadata


class FlowHistoryTests(unittest.TestCase):
    def test_variable_sparse_flow_with_independent_500hz_history(self):
        train,imu=analytic_capture(0);valid,vimu=analytic_capture(23)
        # Drop observations for 0.5 seconds without losing the independent gyro.
        train={k:v[(train['t']<3)|(train['t']>3.5)] for k,v in train.items()}
        r=optical_flow(train,valid,training_imu=imu,validation_imu=vimu)
        self.assertTrue(r['accepted']);self.assertEqual(r['parameters']['18'],48)
        self.assertAlmostEqual(r['parameters']['7'],.0022,delta=.00002)
        self.assertAlmostEqual(r['parameters']['8'],1.4,delta=.02)
        self.assertEqual(r['details']['retained_training_rows'],len(train['t']))
        self.assertEqual(r['details']['gyro_history']['training']['imu_samples'],len(imu['t']))
        self.assertGreater(r['details']['gyro_history']['training']['maximum_flow_gap_s'],.5)
        # An inline gyro table at these optical endpoints cannot represent history.
        inline=dict(train,gyro_x_rad_s=np.interp(train['t'],imu['t'],imu['gx_rad_s']),gyro_y_rad_s=np.interp(train['t'],imu['t'],imu['gy_rad_s']))
        with self.assertRaisesRegex(ValueError,'20 ms'):optical_flow(inline,inline)
        # Validation never selects the fitted delay or parameters.
        invalid=dict(valid,dx=valid['dx']+300)
        bad=optical_flow(train,invalid,training_imu=imu,validation_imu=vimu)
        self.assertFalse(bad['accepted']);self.assertEqual(bad['parameters'],r['parameters'])

    def test_common_coverage_excludes_gyro_holes_but_not_missing_flow(self):
        train,imu=analytic_capture(0);valid,vimu=analytic_capture(23)
        keep=(imu['t']<=2)|(imu['t']>=2.024);gapped={k:v[keep] for k,v in imu.items()}
        r=optical_flow(train,valid,training_imu=gapped,validation_imu=vimu)
        # The first 2ms after the last sample still have the firmware's bounded
        # newest-value hold; future recovery samples must not invalidate it.
        intersects=(train['t']-.08-train['dt']<2.024-1e-9)&(train['t']>2.002+1e-9)
        info=r['details']['gyro_history']['training']
        self.assertEqual(info['uncovered_quality_rows'],int(intersects.sum()))
        self.assertEqual(info['retained_rows'],len(train['t'])-int(intersects.sum()))
        self.assertEqual(r['training']['samples'],2*info['retained_rows'])
        self.assertEqual(r['parameters']['18'],48);self.assertTrue(r['accepted'])
        with self.assertRaisesRegex(ValueError,'covered gyro'):
            optical_flow(train,valid,training_imu={k:v[::10] for k,v in imu.items()},validation_imu=vimu)

    def test_bad_histories_and_constant_rotation_are_not_identifiable(self):
        train,imu=analytic_capture(0);valid,vimu=analytic_capture(23)
        with self.assertRaisesRegex(ValueError,'both'):optical_flow(train,valid,training_imu=imu)
        for field,value in (('t',np.nan),('gx_rad_s',np.inf),('gz_rad_s',np.nan)):
            bad=copy.deepcopy(imu);bad[field][4]=value
            with self.assertRaises(ValueError):optical_flow(train,valid,training_imu=bad,validation_imu=vimu)
        for value in (imu['t'][3],imu['t'][2]):
            bad=copy.deepcopy(imu);bad['t'][4]=value
            with self.assertRaisesRegex(ValueError,'increase'):optical_flow(train,valid,training_imu=bad,validation_imu=vimu)
        for flow,history in ((train,imu),(valid,vimu)):
            history['gx_rad_s'][:]=.8;history['gy_rad_s'][:]=.7
            flow['dx']=-(flow['forward_mps']/.4+.7*1.4)*flow['dt']/.0022
            flow['dy']=-(flow['right_mps']/.4-.8*1.4)*flow['dt']/.0022
        r=optical_flow(train,valid,training_imu=imu,validation_imu=vimu)
        self.assertFalse(r['accepted']);self.assertFalse(r['details']['delay_identifiable'])

    def test_declared_cli_provenance_and_staging_reject_missing_or_mismatched_imu(self):
        train,imu=analytic_capture(0);valid,vimu=analytic_capture(23)
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);paths,metadata=write_declared(root,train,imu,valid,vimu);out=root/'report.json'
            args=['optical_flow',str(paths[0]),str(paths[2]),'--training-imu',str(paths[1]),'--validation-imu',str(paths[3]),'--output',str(out)]
            with self.assertRaisesRegex(ValueError,'Regenerate'):main(args)
            args+=['--imu-alignment',str(metadata)]
            self.assertEqual(main(args),0);report=json.loads(out.read_text());self.assertTrue(validate_report(report))
            self.assertEqual(report['sources']['training_imu_sha256'],sha(paths[1]))
            for mutation in ('missing','same','clock','binding'):
                bad=copy.deepcopy(report)
                if mutation=='missing':bad['sources'].pop('training_imu_sha256')
                elif mutation=='same':bad['sources']['validation_imu_sha256']=bad['sources']['training_imu_sha256']
                elif mutation=='clock':bad['sources']['imu_alignment']['training']['shared_clock']=False
                else:bad['sources']['imu_alignment']['training']['flow_sha256']='0'*64
                with self.assertRaises(ValueError):validate_report(bad)
            original=paths[0].read_bytes();bad_args=list(args);bad_args[bad_args.index('--output')+1]=str(paths[0])
            with self.assertRaisesRegex(ValueError,'overwrite'):main(bad_args)
            self.assertEqual(paths[0].read_bytes(),original)
            paths[1].write_bytes(paths[1].read_bytes()+b'\n')
            with self.assertRaisesRegex(ValueError,'hashes'):main(args)

    def test_capture_export_pairing_and_observations_survive_missing_endpoint_imu(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);raw=root/'raw.g9cap';flow=root/'flow.csv';imu=root/'imu.csv'
            reference=root/'reference.csv';metadata=root/'reference.json'
            write_csv(reference,dict(t=np.arange(0,.102,.002),forward_mps=np.full(51,.2),right_mps=np.full(51,.1),height_m=np.full(51,.4)))
            metadata.write_text(json.dumps(dict(source='fixture',time_alignment_record='shared fixture clock')))
            # No endpoint IMU at 24ms, but the true delayed window is elsewhere.
            raw.write_bytes(packet2(0,0,seen=1)+packet2(1,2,flow=1)+packet2(2,24,flow=23,imu=2,interval=32))
            export(raw,flow,'flow',Reference(reference,metadata),separate_imu=True);export(raw,imu,'imu')
            with flow.open(encoding='utf-8-sig') as f:
                reader=csv.DictReader(f);rows=list(reader);self.assertNotIn('gyro_x_rad_s',reader.fieldnames)
            self.assertEqual(len(rows),2);self.assertEqual(float(rows[1]['dt']),.032)
            validation=root/'validation.g9cap';vf=root/'vflow.csv';vi=root/'vimu.csv'
            p=bytearray(packet2(1,2,flow=1));struct.pack_into('<h',p,42,100)
            validation.write_bytes(packet2(0,0,seen=1)+checksum(p)+packet2(2,24,flow=23,imu=2,interval=32))
            export(validation,vf,'flow',Reference(reference,metadata),separate_imu=True);export(validation,vi,'imu')
            # Same optical motion is possible; flow content equality is rejected.
            with self.assertRaisesRegex(ValueError,'identical'):paired_sources(flow,vf,imu,vi)
            p=bytearray(validation.read_bytes());struct.pack_into('<h',p,96+54,14)
            p[96:192]=checksum(p[96:192]);validation.write_bytes(p)
            export(validation,vf,'flow',Reference(reference,metadata),separate_imu=True);export(validation,vi,'imu')
            sources=paired_sources(flow,vf,imu,vi)
            self.assertEqual(sources['imu_alignment']['training']['capture_sha256'],sha(raw))
            with self.assertRaisesRegex(ValueError,'share one raw'):paired_sources(flow,vf,vi,imu)
            sidecar=imu.with_suffix('.csv.json');report=json.loads(sidecar.read_text());report['complete']=False
            sidecar.write_text(json.dumps(report))
            with self.assertRaisesRegex(ValueError,'Incomplete'):paired_sources(flow,vf,imu,vi)

    def test_wire_to_export_to_fit_with_variable_windows_and_quality_dropouts(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);paths=[]
            for name,phase in (('training',0),('validation',23)):
                flow,history=analytic_capture(phase,8)
                # Acquisition happens on odd optical/even IMU scheduler phases.
                stamps=np.rint(flow['t']*1000).astype(int)-1;t=stamps*.001;dt=flow['dt']
                gx=.8*(np.cos(23*(t+phase-.048-dt))-np.cos(23*(t+phase-.048)))/(23*dt)
                gy=.7*(np.sin(19*(t+phase-.048))-np.sin(19*(t+phase-.048-dt)))/(19*dt)
                dx=np.rint(-(.15*np.sin(.8*(t+phase))/.4+gy*1.4)*dt/.0022).astype(int)
                dy=np.rint(-(.12*np.cos(.7*(t+phase))/.4-gx*1.4)*dt/.0022).astype(int)
                raw=root/(name+'.g9cap');packets=[]
                for i,now in enumerate(range(0,8002,2)):
                    j=np.searchsorted(stamps,now,side='right')-1
                    p=bytearray(packet2(i,now,flow=int(stamps[j]) if j>=0 else 0,
                                        interval=round(dt[j]*1000) if j>=0 else 65535,seen=31 if j>=0 else 27))
                    struct.pack_into('<6h',p,36,0,0,2048,round(.7*np.cos(19*(now*.001+phase))*16*180/np.pi),
                                     round(.8*np.sin(23*(now*.001+phase))*16*180/np.pi),0)
                    if j>=0:
                        struct.pack_into('<2h',p,54,int(dx[j]),int(dy[j]))
                        if j%17==0 or 2.5<t[j]<3:p[58]=10
                    # Deliberate transmission hole must remain an IMU coverage hole.
                    if not 1800<now<1814:packets.append(checksum(p))
                raw.write_bytes(b''.join(packets))
                ref=root/(name+'-ref.csv');meta=root/(name+'-ref.json');rt=np.arange(0,8.004,.002)
                write_csv(ref,dict(t=rt,forward_mps=.15*np.sin(.8*(rt+phase)),right_mps=.12*np.cos(.7*(rt+phase)),height_m=np.full(len(rt),.4)))
                meta.write_text(json.dumps(dict(source='analytic wire fixture',time_alignment_record='identical fixture clock; 1ms flow/IMU phase')))
                f=root/(name+'-flow.csv');im=root/(name+'-imu.csv')
                report=export(raw,f,'flow',Reference(ref,meta),separate_imu=True);export(raw,im,'imu')
                self.assertGreater(report['rejected_sensor_rows'],15);self.assertEqual(report['sequence_gaps'],6)
                paths.extend((f,im))
            out=root/'calibration.json'
            self.assertEqual(main(['optical_flow',str(paths[0]),str(paths[2]),'--training-imu',str(paths[1]),
                                   '--validation-imu',str(paths[3]),'--output',str(out)]),0)
            r=json.loads(out.read_text());patch=validate_report(r)
            self.assertEqual(patch[18],48);self.assertAlmostEqual(patch[7],.0022,delta=.00003)
            self.assertAlmostEqual(patch[8],1.4,delta=.025)
            self.assertEqual(r['sources']['imu_alignment']['mode'],'capture-export')
            self.assertGreater(r['details']['gyro_history']['training']['uncovered_quality_rows'],0)
            # Tampered CSV contents must not retain trusted export pairing.
            paths[1].write_bytes(paths[1].read_bytes()+b'\n')
            with self.assertRaisesRegex(ValueError,'CSV hash mismatch'):paired_sources(paths[0],paths[2],paths[1],paths[3])


if __name__=='__main__':unittest.main()
