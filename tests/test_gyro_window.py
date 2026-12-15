import unittest
import subprocess
import sys
from pathlib import Path
import numpy as np
from research.gyro_window import interval_mean

class GyroWindowTests(unittest.TestCase):
    def test_analytic_ramp_and_bounded_tail(self):
        t=np.arange(0,.202,.002);v=np.c_[t,2-2*t]
        end=np.array([.150,.151,.201,.203]);duration=np.array([.008,.032,.008,.008])
        result=interval_mean(t,v,end,duration)
        expected=end-duration/2;expected[2]-=.0000625
        np.testing.assert_allclose(result[:3,0],expected[:3],atol=1e-12)
        np.testing.assert_allclose(result[:3,1],2-2*expected[:3],atol=1e-12)
        self.assertTrue(np.isnan(result[3]).all())

    def test_python_calibration_matches_firmware_window_boundaries(self):
        exe=Path(__file__).resolve().parents[1]/'build/host'/('test_gyro_window.exe' if sys.platform=='win32' else 'test_gyro_window')
        text=subprocess.check_output([str(exe),'--vectors'],text=True)
        rows=np.array([[float(v) for v in line.split()] for line in text.splitlines()])
        t=np.arange(0,251,2);t=t[(t<150)|(t>162)]*.001
        values=np.c_[np.sin(t*17),1-t*.5]
        result=interval_mean(t,values,(rows[:,0]-rows[:,2])*.001,rows[:,1]*.001)
        np.testing.assert_array_equal(np.isfinite(result).all(axis=1),rows[:,3].astype(bool))
        valid=rows[:,3].astype(bool)
        np.testing.assert_allclose(result[valid],rows[valid,4:6],atol=2e-6,rtol=0)

    def test_missing_and_duplicate_history_not_fabricated(self):
        t=np.arange(0,.202,.002);keep=(t<.08)|(t>.09);t=t[keep];v=np.c_[t,t]
        result=interval_mean(t,v,[.07,.084,.098,.10,.15],[.008]*5)
        self.assertTrue(np.isfinite(result[[0,3,4]]).all());self.assertTrue(np.isnan(result[[1,2]]).all())
        self.assertTrue(np.isnan(interval_mean(t,v,[.002],[.008])).all())
        with self.assertRaises(ValueError):interval_mean([0,0],np.zeros((2,2)),[0],[.008])

    def test_available_history_matches_each_causal_prefix(self):
        t=np.arange(0,.302,.002);t=t[(t<=.15)|(t>=.174)];v=np.c_[np.sin(t*23),np.cos(t*19)]
        cutoff=np.arange(.13,.251,.001)
        for delay in (0,.008,.048,.08):
            dt=np.resize([.002,.008,.032,.05],len(cutoff));end=cutoff-delay
            got=interval_mean(t,v,end,dt,available_at=cutoff)
            expected=np.array([interval_mean(t[t<=c+1e-9],v[t<=c+1e-9],[e],[d])[0] for c,e,d in zip(cutoff,end,dt)])
            np.testing.assert_allclose(got,expected,atol=1e-12,equal_nan=True)
        # New data beyond the query cutoff cannot affect a causal window.
        tail=interval_mean(t,v,[.151],[.008],available_at=[.151])
        changed=v.copy();changed[t>.151]=1000
        np.testing.assert_allclose(tail,interval_mean(t,changed,[.151],[.008],available_at=[.151]),atol=1e-12)
        self.assertTrue(np.isfinite(tail).all())
        self.assertTrue(np.isnan(interval_mean(t,v,[.153],[.008],available_at=[.153])).all())

if __name__=='__main__':unittest.main()
