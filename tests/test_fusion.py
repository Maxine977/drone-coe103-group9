import copy
import csv
import json
import math
from pathlib import Path
import tempfile
import unittest
import numpy as np
from research.fusion import compare,FIELDS,main
from research.fusion_capture import export
from test_capture import packet

def stationary(seconds=8,gyro_bias=0):
    rows=[]
    for i in range(round(seconds/.008)):
        t=round(1+i*.008,6)
        row=dict(t=t,ax_g=0,ay_g=0,az_g=1,gx_rad_s=0,gy_rad_s=0,gz_rad_s=gyro_bias,
                 flow_t=t,dx=0,dy=0,quality=100,observation=63,motion=0,shutter=100,flow_dt=.008,
                 ref_x=0,ref_y=0,ref_h=.477,ref_vx=0,ref_vy=0,ref_climb=0,reference_valid=1,
                 ref_roll_deg=0,ref_pitch_deg=0,ref_yaw_deg=0)
        if i%5==0:row.update(range_t=t,range_m=.477,mag_t=t,mx=50,my=0,mz=0)
        if i%4==0:row.update(baro_t=t,baro_height_m=.02*math.sin(t))
        rows.append(row)
    return rows

class FusionTests(unittest.TestCase):
    def test_stationary_and_explicit_optional_reference(self):
        rows=stationary();_,out,r=compare(rows)
        for name,value in out.items():
            self.assertLess(abs(value[-1,2]-.477),.02);self.assertLess(np.linalg.norm(value[-1,:2]),.001)
            self.assertLess(r['errors'][name]['position_norm_m']['rmse'],.02)
        self.assertEqual(r['observations']['external'],0);self.assertGreater(r['magnetic_accepted_samples'],100)
        no_ref=[{k:v for k,v in row.items() if not k.startswith('ref_') and k!='reference_valid'} for row in rows]
        self.assertIsNone(compare(no_ref)[2]['errors'])
    def test_dropout_and_recovery_freshness(self):
        rows=stationary(10)
        for row in rows:
            if 4<=row['t']<=6:
                for key in ('flow_t','dx','dy','quality','observation','motion','shutter','flow_dt','range_t','range_m','baro_t','baro_height_m'):
                    row.pop(key,None)
        t,out,_=compare(rows)
        for name in ('flight_six_axis','flight_magnetic'):
            late=(t>4.3)&(t<5.9);self.assertFalse(out[name][late,9:11].any());self.assertTrue(out[name][-1,9:11].all())
            self.assertLess(abs(out[name][-1,2]-.477),.02)
    def test_tilt_projection_and_rotating_field_velocity(self):
        rows=stationary(8);counts=np.zeros(2);scale=.002131944
        for row in rows:
            elapsed=row['t']-1;yaw=.3*elapsed;c,s=math.cos(yaw),math.sin(yaw)
            body=np.array([c*.1+s*.05,-s*.1+c*.05]);counts-=body*.008/(.477*scale)
            delta=np.trunc(counts);counts-=delta
            row.update(gz_rad_s=.3,dx=int(delta[0]),dy=int(delta[1]),motion=128 if delta.any() else 0,
                       ref_x=.1*elapsed,ref_y=.05*elapsed,ref_vx=.1,ref_vy=.05,ref_yaw_deg=math.degrees(yaw))
            if 'mx' in row:row.update(mx=50*c,my=-50*s)
        _,out,report=compare(rows,delay_ms=0)
        for name in ('flight_six_axis','flight_magnetic'):
            self.assertLess(report['errors'][name]['position_norm_m']['rmse'],.1)
            self.assertLess(abs(out[name][-1,8]-.3*(rows[-1]['t']-1)),.03)
        tilted=stationary(4);roll=.25
        for row in tilted:
            row.update(ay_g=math.sin(roll),az_g=math.cos(roll))
            if 'range_m' in row:row['range_m']=.477/math.cos(roll)
        _,out,_=compare(tilted)
        self.assertAlmostEqual(out['flight_six_axis'][-1,2],.477,delta=.01)
    def test_duplicate_observation_not_reused(self):
        rows=stationary(4)
        for row in rows:
            row.update(range_t=1,range_m=.477,baro_t=1,baro_height_m=0,flow_t=1)
        _,out,r=compare(rows,delay_ms=0)
        self.assertFalse(out['flight_six_axis'][-1,9:11].any())
        self.assertGreater(r['native']['pipelines'][0]['time_rejected'],500)
    def test_quality_outlier_and_time_gates(self):
        rows=stationary(4)
        for i,row in enumerate(rows):
            if 2<row['t']<3:
                row['quality']=0
                if 'range_m' in row:row['range_m']=3.5
            if i%20==0:row.update(external_t=row['t']+.04,external_x=0,external_y=0,external_h=.477,external_variance=.01)
        _,_,report=compare(rows)
        for stats in report['native']['pipelines']:
            self.assertGreater(stats['flow_rejected'],50);self.assertGreater(stats['range_rejected'],10);self.assertGreater(stats['external_rejected'],10)
        bad=copy.deepcopy(rows);bad[3]['range_t']=2
        with self.assertRaisesRegex(ValueError,'Incomplete'):compare(bad)
        with self.assertRaisesRegex(ValueError,'1..20ms'):compare([rows[0],dict(rows[1],t=1.2)])
    def test_magnetic_bias_and_interference_limits(self):
        rows=stationary(30,gyro_bias=.02);_,out,report=compare(rows)
        six=abs(out['flight_six_axis'][-1,8]);mag=abs(out['flight_magnetic'][-1,8]);self.assertGreater(six,.5);self.assertLess(mag,six/3)
        bad=stationary(6)
        for row in bad:
            if 'mx' in row:
                if row['t']<3:row['mx']=100 # magnitude anomaly
                else:row.update(mx=0,my=50) # same magnitude, >60-degree innovation
        _,_,r=compare(bad);self.assertGreater(r['native']['pipelines'][1]['magnetic_rejected'],100)
        plausible=stationary(20)
        for row in plausible:
            if 'mx' in row:row.update(mx=50*math.cos(.3),my=50*math.sin(.3))
        _,out,r=compare(plausible)
        self.assertGreater(abs(out['flight_magnetic'][-1,8]),.2) # real limitation: plausible constant field rotation passes
        self.assertGreater(r['magnetic_accepted_samples'],400)
    def test_external_correction_and_reference_not_assimilated(self):
        rows=stationary(8)
        for i,row in enumerate(rows):
            row['ref_x']=10 # Evaluation only, must not move either estimate.
            if i%10==0:row.update(external_t=row['t'],external_x=.1,external_y=0,external_h=.477,external_variance=.01)
        _,out,r=compare(rows)
        self.assertAlmostEqual(out['flight_six_axis'][-1,0],.1,delta=.02)
        self.assertGreater(r['errors']['flight_six_axis']['fields']['x']['rmse'],9)
    def test_gyro_window_rejects_holes_and_accepts_variable_intervals(self):
        rows=stationary(3)
        # Remove 24ms of IMU history while retaining later optical events. The
        # delayed window will encounter that gap after gyro readings recover.
        rows=[r for r in rows if not 1.4<r['t']<1.432]
        # 32ms IMU gap exceeds this replay's input contract; a 16ms gap is
        # accepted as input but exceeds the 8ms compensation interpolation bound.
        with self.assertRaises(ValueError):compare(rows)
        rows=stationary(3)
        for r in rows:r['flow_dt']=.032
        baseline=compare(rows)[2]['native']['pipelines'][0]['time_rejected']
        rows=[r for r in rows if abs(r['t']-1.416)>.0001]
        _,out,report=compare(rows)
        self.assertGreater(report['native']['pipelines'][0]['time_rejected'],baseline)
        self.assertTrue(out['flight_six_axis'][-1,9])
        self.assertLess(abs(out['flight_six_axis'][-1,0]),.001)

    def test_cli_and_capture_event_export(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);raw=root/'capture.bin';csvpath=root/'fusion.csv'
            raw.write_bytes(b''.join(packet(i,i*2) for i in range(501) if i not in range(80,88)))
            report=export(raw,csvpath);self.assertTrue(report['magnetic_omitted_without_calibration']);self.assertGreater(report['flow_gaps_rejected'],0)
            with csvpath.open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
            self.assertTrue(all(not r['mag_t'] for r in rows));self.assertTrue(all(float(r['flow_dt'])==.008 for r in rows if r['flow_t']))
            out=root/'out';self.assertEqual(main([str(csvpath),'--output',str(out)]),0)
            r=json.loads((out/'report.json').read_text());self.assertEqual(len(r['input_sha256']),64);self.assertIsNone(r['errors'])

if __name__=='__main__':unittest.main()
