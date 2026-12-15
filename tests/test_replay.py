import math
from pathlib import Path
import tempfile
import unittest
import numpy as np
from research.attitude_ekf import AttitudeEkf,matrix,from_euler,euler
from research.replay import compare,main

class ReplayTests(unittest.TestCase):
    def test_identical_rotation_input_and_cpp_reproduction(self):
        dt=.004;t=np.arange(0,4,dt);rate=.2
        # Every sample denotes the end of the interval, matching the declared replay convention.
        angle=(t+dt)*rate
        down=np.c_[np.zeros(len(t)),np.sin(angle),np.cos(angle)]
        gyro=np.tile([rate,0,0],(len(t),1));samples=np.c_[down,gyro]
        reference=np.c_[np.rad2deg(angle),np.zeros((len(t),2))]
        result,report,_=compare(samples,t,reference)
        self.assertLess(report['reproduction_max_abs_deg'],.001)
        self.assertEqual(report['reproduction_invalid_samples'],0)
        self.assertLess(report['errors']['mekf_candidate']['rmse_deg'],.1)
        self.assertLess(report['errors']['improved_complementary']['rmse_deg'],.1)
        self.assertFalse(report['hardware_tested'])
    def test_ekf_bias_covariance_and_unobservable_yaw(self):
        ekf=AttitudeEkf([0,0,1])
        for _ in range(2000):ekf.update([0,0,1],[.01,-.008,.01],.004)
        self.assertAlmostEqual(ekf.bias[0],.01,delta=.001)
        self.assertAlmostEqual(ekf.bias[1],-.008,delta=.001)
        self.assertAlmostEqual(np.linalg.norm(ekf.q),1,places=10)
        self.assertGreater(np.min(np.linalg.eigvalsh(ekf.P)),-1e-12)
        self.assertGreater(euler(ekf.q)[2],.06) # gravity cannot correct gyro-z bias
        self.assertGreater(ekf.P[2,2],ekf.P[0,0])
    def test_bad_acceleration_and_gyro_are_reported_not_hidden(self):
        t=np.arange(0,2,.004);samples=np.tile([0,0,1,0,0,0],(len(t),1)).astype(float)
        samples[10:400,:3]=[.4,0,1.5];samples[50,3]=50
        result,report,weight=compare(samples,t)
        self.assertGreater(report['mekf_rejected_acceleration'],300)
        self.assertEqual(report['mekf_rejected_gyro'],1)
        self.assertEqual(weight[11],0)
        self.assertLess(report['reproduction_max_abs_deg'],.001)
        self.assertIsNone(report['errors'])
    def test_zero_acceleration_preserves_original_output_semantics(self):
        t=np.arange(0,1,.004);samples=np.tile([0,0,1,.1,0,0],(len(t),1)).astype(float)
        samples[100:120,:3]=0
        _,report,_=compare(samples,t)
        self.assertLess(report['reproduction_max_abs_deg'],.001)
    def test_cli_artifacts_and_low_rate_rejection(self):
        t=np.arange(0,.4,.004);samples=np.tile([0,0,1,0,0,0],(len(t),1))
        with self.assertRaisesRegex(ValueError,'low-rate'):compare(samples,np.arange(len(t))*.5)
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'input.csv';out=Path(directory)/'out'
            path.write_text('t,ax_g,ay_g,az_g,gx_rad_s,gy_rad_s,gz_rad_s\n'+''.join(f'{v},0,0,1,0,0,0\n' for v in t),encoding='utf-8')
            self.assertEqual(main([str(path),'--output',str(out)]),0)
            self.assertTrue((out/'report.json').is_file());self.assertTrue((out/'estimates.csv').is_file())

if __name__=='__main__':unittest.main()
