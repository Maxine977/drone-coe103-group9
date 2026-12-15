import copy
import hashlib
import math
import unittest
import tempfile
import csv
import json
import struct
from pathlib import Path
import numpy as np
from research.calibration import accelerometer,gyroscope,magnetometer,optical_flow
from groundstation.calibration import validate_report
from groundstation.client import Client,Command
from groundstation.transport import NativeTransport

def sources(report,train,valid):
    report['sources']={k:hashlib.sha256(v.tobytes()).hexdigest() for k,v in (('training_sha256',train),('validation_sha256',valid))}
    return report

class CalibrationTests(unittest.TestCase):
    def setUp(self):self.rng=np.random.default_rng(103)
    def accel(self):
        matrix=np.array([[1.03,.02,-.01],[.01,.97,.02],[.00,-.01,1.02]]);bias=np.array([.04,-.03,.02])
        target=np.repeat(np.r_[np.eye(3),-np.eye(3)],40,axis=0);valid_target=np.repeat(np.r_[np.eye(3),-np.eye(3)],12,axis=0)
        train=target@np.linalg.inv(matrix).T+bias+self.rng.normal(0,.002,target.shape)
        valid=valid_target@np.linalg.inv(matrix).T+bias+self.rng.normal(0,.002,valid_target.shape)
        return sources(accelerometer(train,target,valid,valid_target),train,valid),matrix,bias
    def test_full_accelerometer_matrix_heldout_and_firmware_apply(self):
        report,matrix,bias=self.accel();self.assertTrue(report['accepted']);patch=validate_report(report)
        np.testing.assert_allclose(report['details']['matrix'],matrix,atol=.002)
        np.testing.assert_allclose(report['details']['bias'],bias,atol=.002)
        native=NativeTransport(realtime=False)
        try:
            client=Client(native,clock=lambda:native.lib.Sim_Time()/1000);client.hello();client.synchronize()
            self.assertEqual(client.stage_calibration(report)['staged'],13)
            self.assertEqual(client.read_parameter(35),1)
            client.command(Command.APPLY)
            self.assertAlmostEqual(client.read_parameter(35),matrix[0,0],delta=.002)
            self.assertEqual(client.read_parameter(19),0)
        finally:native.close()
    def test_accelerometer_missing_face_and_validation_failure(self):
        train=np.repeat(np.eye(3),40,axis=0)
        with self.assertRaisesRegex(ValueError,'six'):accelerometer(train,train,train,train)
        target=np.repeat(np.r_[np.eye(3),-np.eye(3)],20,axis=0)
        report=accelerometer(target,target,target+.2,target)
        self.assertFalse(report['accepted'])
    def test_gyro_bias_and_stationarity(self):
        bias=np.array([.012,-.009,.015]);train=self.rng.normal(bias,.001,(500,3));valid=self.rng.normal(bias,.001,(150,3))
        down=np.tile([0,0,1.],(500,1));vd=np.tile([0,0,1.],(150,1))
        report=gyroscope(train,down,valid,vd);self.assertTrue(report['accepted']);np.testing.assert_allclose(report['details']['bias'],bias,atol=.0002)
        vd[0]=[.2,0,1]
        with self.assertRaisesRegex(ValueError,'stationary'):gyroscope(train,down,valid,vd)
    def test_magnetic_ellipsoid_and_explicit_rotation(self):
        def sphere(n):
            p=self.rng.normal(size=(n,3));return p/np.linalg.norm(p,axis=1)[:,None]
        soft=np.array([[.012,.001,.0004],[.001,.009,-.0003],[.0004,-.0003,.011]])
        bias=np.array([500,-300,200]);rotation=np.array([[0,-1,0],[1,0,0],[0,0,1]])
        train=sphere(1200)*50@np.linalg.inv(soft).T+bias;valid=sphere(500)*50@np.linalg.inv(soft).T+bias
        report=magnetometer(train,valid,body_rotation=rotation,field_magnitude=50,declination=.02)
        self.assertTrue(report['accepted']);self.assertFalse(report['details']['heading_validated'])
        np.testing.assert_allclose(report['details']['matrix'],rotation@soft,atol=1e-7)
        np.testing.assert_allclose(report['details']['bias'],bias,atol=1e-6)
        self.assertEqual(report['parameters']['11'],0)
        angle=np.linspace(0,2*np.pi,300);flat=np.c_[np.cos(angle),np.sin(angle),np.zeros(300)]
        with self.assertRaises(ValueError):magnetometer(flat,valid,body_rotation=rotation,field_magnitude=50,declination=0)
        with self.assertRaises(ValueError):magnetometer(train,valid,body_rotation=np.diag([1,1,-1]),field_magnitude=50,declination=0)
    def test_flow_scale_rotation_delay_and_unobservable_motion(self):
        def capture(start):
            t=np.arange(0,12,.008);phase=t+start;delay=.048;scale=.0022;rotation=1.4;height=np.full(len(t),.4)
            gx=.8*np.sin(20*phase);gy=.7*np.cos(17*phase)
            delayed_x=.8*(np.cos(20*(phase-delay-.008))-np.cos(20*(phase-delay)))/(20*.008)
            delayed_y=.7*(np.sin(17*(phase-delay))-np.sin(17*(phase-delay-.008)))/(17*.008)
            forward=.15*np.sin(.8*phase);right=.12*np.cos(.7*phase)
            dx=np.round(-(forward/height+delayed_y*rotation)*.008/scale)
            dy=np.round(-(right/height-delayed_x*rotation)*.008/scale)
            return dict(t=t,dt=np.full(len(t),.008),dx=dx,dy=dy,height_m=height,gyro_x_rad_s=gx,gyro_y_rad_s=gy,
                        forward_mps=forward,right_mps=right,quality=np.full(len(t),100))
        train,valid=capture(0),capture(23);report=optical_flow(train,valid)
        self.assertTrue(report['accepted'],report);self.assertEqual(report['parameters']['18'],48)
        self.assertAlmostEqual(report['parameters']['7'],.0022,delta=.00004);self.assertAlmostEqual(report['parameters']['8'],1.4,delta=.03)
        gapped={k:np.delete(v,500) for k,v in train.items()}
        gap_report=optical_flow(gapped,valid);self.assertTrue(gap_report['accepted']);self.assertEqual(gap_report['parameters']['18'],48)
        self.assertLess(gap_report['details']['retained_training_rows'],report['details']['retained_training_rows']-1)
        sources(report,train['dx'],valid['dx']);self.assertTrue(validate_report(report))
        old=copy.deepcopy(report);old['details'].pop('gyro_alignment')
        with self.assertRaisesRegex(ValueError,'Regenerate'):validate_report(old)
        train['gyro_x_rad_s'][:]=0;train['gyro_y_rad_s'][:]=0
        with self.assertRaisesRegex(ValueError,'excite'):optical_flow(train,valid)
    def test_artifact_rejects_activation_and_unrelated_pid(self):
        report,_,_=self.accel();bad=copy.deepcopy(report);bad['parameters']['19']=1
        with self.assertRaisesRegex(ValueError,'activation'):validate_report(bad)
        bad=copy.deepcopy(report);bad['parameters']['96']=10
        with self.assertRaisesRegex(ValueError,'unrelated'):validate_report(bad)
        bad=copy.deepcopy(report);bad['sources']['validation_sha256']=bad['sources']['training_sha256']
        with self.assertRaisesRegex(ValueError,'Distinct'):validate_report(bad)
        bad=copy.deepcopy(report);bad['accepted']=False
        with self.assertRaisesRegex(ValueError,'validation'):validate_report(bad)
    def test_cli_capture_hashes_and_raw_imu_extraction(self):
        from research.calibration import main,extract_recording
        from groundstation.recording import Recorder
        from groundstation.protocol import Frame,TELEMETRY
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);target=np.repeat(np.r_[np.eye(3),-np.eye(3)],20,axis=0)
            for name in ('train','validation'):
                raw=target+np.array([.02,-.01,.03])+self.rng.normal(0,.001,target.shape)
                with (root/(name+'.csv')).open('w',newline='') as f:
                    w=csv.writer(f);w.writerow(('ax_g','ay_g','az_g','ref_x','ref_y','ref_z'));w.writerows(np.c_[raw,target])
            args=['accelerometer',str(root/'train.csv'),str(root/'validation.csv'),'--output',str(root/'cal.json')]
            self.assertEqual(main(args),0);report=json.loads((root/'cal.json').read_text())
            self.assertTrue(validate_report(report));self.assertNotEqual(report['sources']['training_sha256'],report['sources']['validation_sha256'])
            log=Recorder(root/'logs',{'simulation':True})
            payload=struct.pack('<6h3H',-100,-200,2048,16,32,-48,1000,0,0)
            for seq,ms in enumerate((1000,1000,1008)):log('rx',Frame(TELEMETRY,34,seq,ms,42,payload).encode())
            log.close();extract_recording(log.path,root/'extracted.csv','imu')
            with (root/'extracted.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
            self.assertEqual(len(rows),2);self.assertEqual(float(rows[1]['t']),.008)
            self.assertAlmostEqual(float(rows[0]['ax_g']),200/2048)
            self.assertAlmostEqual(float(rows[0]['gx_rad_s']),2*math.pi/180)

if __name__=='__main__':unittest.main()
