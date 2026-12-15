import copy
import json
from pathlib import Path
import struct
import tempfile
import unittest
import numpy as np
from groundstation.calibration import validate_report
from research.capture import export
from research.flow_delay import identify,main,prepare,load_reference,IMAGE_GRID,GYRO_GRID
from research.gyro_window import linear_window_mean
from test_flow_history import write_csv,sha
from test_capture import packet2,checksum


def sine_mean(t,dt,w,phase):
    return (np.cos(w*(t-dt+phase))-np.cos(w*(t+phase)))/(w*dt)


def cosine_mean(t,dt,w,phase):
    return (np.sin(w*(t+phase))-np.sin(w*(t-dt+phase)))/(w*dt)


def fixture(phase,*,image_delay=72,gyro_delay=24,seconds=10,constant_translation=False):
    dt=np.resize([.008,.016,.032,.048],600);t=.3+np.cumsum(dt);keep=t<seconds;t=t[keep];dt=dt[keep]
    rtime=np.arange(0,seconds+.004,.002);h=.65+.15*np.sin(1.7*(rtime+phase))
    u=.9*np.sin(7*(rtime+phase))+.4*np.cos(3*(rtime+phase));v=.7*np.cos(5*(rtime+phase))+.2*np.sin(11*(rtime+phase))
    ti=t-image_delay*.001
    tm=np.c_[.9*sine_mean(ti,dt,7,phase)+.4*cosine_mean(ti,dt,3,phase),
             .7*cosine_mean(ti,dt,5,phase)+.2*sine_mean(ti,dt,11,phase)]
    if constant_translation:u[:]=.5;v[:]=.3;tm[:]=[.5,.3]
    # A known synthetic IMU timestamp delay separates the two fitted delays.
    imu_lag=(image_delay-gyro_delay)*.001;gyro_phase=phase-imu_lag
    gyro=dict(t=rtime,gx_rad_s=.6*np.sin(17*(rtime+gyro_phase)),gy_rad_s=.5*np.cos(19*(rtime+gyro_phase)),gz_rad_s=np.zeros(len(rtime)))
    tg=t-gyro_delay*.001
    rotation=np.c_[.5*cosine_mean(tg,dt,19,gyro_phase),-.6*sine_mean(tg,dt,17,gyro_phase)]
    count=np.rint(-(tm+1.3*rotation)*dt[:,None]/.0018)
    flow=dict(t=t,dt=dt,dx=count[:,0],dy=count[:,1],quality=np.full(len(t),100),motion=np.full(len(t),128),
              observation=np.full(len(t),63),shutter=np.full(len(t),100))
    ref=dict(t=rtime,forward_mps=u*h,right_mps=v*h,height_m=h,reference_valid=np.ones(len(rtime)))
    return flow,gyro,ref


def fit(train,valid,**kwargs):
    return identify(train[0],valid[0],training_imu=train[1],validation_imu=valid[1],training_reference=train[2],validation_reference=valid[2],**kwargs)


class FlowDelayTests(unittest.TestCase):
    def test_separates_two_delays_and_uses_validation_only_for_evaluation(self):
        train,valid=fixture(0),fixture(23);r=fit(train,valid)
        self.assertTrue(r['identified'],r['reasons']);self.assertFalse(r['deployable'])
        self.assertEqual((r['model']['image_delay_ms'],r['model']['gyro_alignment_ms']),(72,24))
        self.assertAlmostEqual(r['model']['radians_per_count'],.0018,delta=.00002)
        self.assertAlmostEqual(r['model']['rotation_scale'],1.3,delta=.02)
        self.assertLess(r['validation']['counts']['rms'],.35)
        bad=copy.deepcopy(valid);bad[0]['dx']+=100
        rejected=fit(train,bad);self.assertFalse(rejected['identified']);self.assertEqual(rejected['model'],r['model'])
        self.assertFalse(rejected['validation_passed'])
        with self.assertRaisesRegex(ValueError,'schema'):validate_report(r)

    def test_constant_translation_and_missing_excitation_not_identified(self):
        train,valid=fixture(0,constant_translation=True),fixture(23,constant_translation=True)
        r=fit(train,valid);self.assertFalse(r['identified']);self.assertFalse(r['profiles']['image_delay_ms']['identifiable'])
        for data in (train,valid):data[2]['forward_mps'][:]=0;data[2]['right_mps'][:]=0
        r=fit(train,valid);self.assertFalse(r['identified']);self.assertIsNone(r['model'])
        self.assertTrue(all(not c['usable'] for c in r['candidates']))

    def test_upper_bound_is_not_claimed_identified(self):
        train,valid=fixture(0,image_delay=80),fixture(23,image_delay=80)
        limited=fit(train,valid,image_delays=tuple(range(0,81,8)))
        self.assertEqual(limited['model']['image_delay_ms'],80);self.assertFalse(limited['identified'])
        self.assertTrue(any('upper search bound' in s for s in limited['reasons']))
        self.assertTrue(fit(train,valid)['identified'])
        zero=fit(fixture(0,gyro_delay=0),fixture(23,gyro_delay=0))
        self.assertEqual(zero['model']['gyro_alignment_ms'],0);self.assertFalse(zero['identified'])
        self.assertTrue(any('lower search bound' in s for s in zero['reasons']))

    def test_missing_reference_values_are_barriers_only_when_explicitly_invalid(self):
        f,g,r=fixture(0);r['reference_valid'][2000:2020]=0
        for name in ('forward_mps','right_mps','height_m'):r[name][2000:2020]=np.nan
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'ref.csv';write_csv(path,r)
            # Most tracking tools write empty cells for lost targets.
            path.write_text(path.read_text(encoding='utf-8-sig').replace('nan',''),encoding='utf-8')
            loaded=load_reference(path);p=prepare(f,g,loaded,IMAGE_GRID,GYRO_GRID)
            self.assertEqual(p['info']['reference_invalid_samples'],20)
            self.assertGreater(p['info']['reference_uncovered_quality_rows'],0)
            loaded['reference_valid'][:]=1
            with self.assertRaisesRegex(ValueError,'finite'):prepare(f,g,loaded,IMAGE_GRID,GYRO_GRID)

    def test_common_reference_and_imu_holes_and_quality_masks(self):
        f,g,r=fixture(0);baseline=prepare(f,g,r,IMAGE_GRID,GYRO_GRID)
        keep=(g['t']<2)|(g['t']>2.024);gapped={k:v[keep] for k,v in g.items()}
        ref=copy.deepcopy(r);ref['reference_valid'][(ref['t']>4)&(ref['t']<4.05)]=0
        raw=copy.deepcopy(f);raw['quality'][10:15]=0
        result=prepare(raw,gapped,ref,IMAGE_GRID,GYRO_GRID)
        self.assertLess(result['info']['retained_rows'],baseline['info']['retained_rows']-5)
        self.assertEqual(result['info']['quality_rejected'],5)
        self.assertGreater(result['info']['reference_uncovered_quality_rows'],0)
        self.assertGreater(result['info']['gyro_uncovered_quality_rows'],0)
        with self.assertRaisesRegex(ValueError,'jointly covered'):
            prepare(f,{k:v[::10] for k,v in g.items()},r,IMAGE_GRID,GYRO_GRID)
        bad=copy.deepcopy(g);bad['t'][4]=bad['t'][3]
        with self.assertRaisesRegex(ValueError,'increase'):prepare(f,bad,r,IMAGE_GRID,GYRO_GRID)
        with self.assertRaisesRegex(ValueError,'grid'):fit(fixture(0),fixture(23),image_delays=(0,8,8))

    def test_reference_integral_never_bridges_invalid_points_or_extrapolates(self):
        t=np.arange(0,.202,.002);values=np.c_[t,2*t,1+0*t]
        good=np.ones(len(t),dtype=bool);good[40]=False
        mean=linear_window_mean(t,values,[.07,.08,.088,.1,.201],[.008]*5,maximum_gap=.02,sample_valid=good)
        np.testing.assert_allclose(mean[[0,3],:2],[[.066,.132],[.096,.192]],atol=1e-12)
        self.assertTrue(np.isnan(mean[[1,2,4]]).all())

    def test_raw_export_and_full_cli_pairing_with_independent_reference(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);paths={}
            for name,phase in (('training',0),('validation',23)):
                flow,imu,reference=fixture(phase,seconds=8);stamps=np.rint(flow['t']*1000).astype(int)
                raw=root/(name+'.g9cap');packets=[]
                for i,now in enumerate(range(0,8002,2)):
                    j=np.searchsorted(stamps,now,side='right')-1
                    p=bytearray(packet2(i,now,flow=int(stamps[j]) if j>=0 else 0,interval=round(flow['dt'][j]*1000) if j>=0 else 65535,seen=31 if j>=0 else 27))
                    struct.pack_into('<3h',p,42,round(imu['gy_rad_s'][i]*16*180/np.pi),round(imu['gx_rad_s'][i]*16*180/np.pi),0)
                    if j>=0:
                        struct.pack_into('<2h',p,54,int(flow['dx'][j]),int(flow['dy'][j]))
                        if j%19==0:p[58]=10 # retained by raw export, rejected in fitting
                    packets.append(checksum(p))
                raw.write_bytes(b''.join(packets));f=root/(name+'-flow.csv');im=root/(name+'-imu.csv');ref=root/(name+'-reference.csv');meta=root/(name+'-reference.json')
                export(raw,f,'flow_raw');export(raw,im,'imu');write_csv(ref,reference)
                meta.write_text(json.dumps(dict(source='synthetic independent analytic reference',time_alignment_record='same synthetic clock',
                    shared_clock=True,independent_reference=True,velocity_frame='body_forward_right',flow_sha256=sha(f),reference_sha256=sha(ref))))
                paths[name]=(f,im,ref,meta)
            out=root/'report.json';args=[str(paths['training'][0]),str(paths['validation'][0]),'--output',str(out)]
            for name in ('training','validation'):
                for key,path in zip(('imu','reference','reference-metadata'),paths[name][1:]):args+=['--'+name+'-'+key,str(path)]
            self.assertEqual(main(args),0);report=json.loads(out.read_text())
            self.assertEqual(report['model']['image_delay_ms'],72);self.assertEqual(report['model']['gyro_alignment_ms'],24)
            self.assertGreater(report['coverage']['training']['quality_rejected'],10)
            with self.assertRaises(ValueError):validate_report(report)
            bad_args=list(args);bad_args[bad_args.index('--output')+1]=str(paths['training'][2])
            with self.assertRaisesRegex(ValueError,'overwrite'):main(bad_args)
            paths['training'][2].write_bytes(paths['training'][2].read_bytes()+b'\n')
            with self.assertRaisesRegex(ValueError,'hashes'):main(args)


if __name__=='__main__':unittest.main()
