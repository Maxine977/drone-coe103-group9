import csv
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from research.navigation_reproduction import compare,main,INPUTS,OUTPUTS,ROOT


def fixture(n=6000):
    t=np.arange(n)*4+3;data=np.zeros((n,18));data[:,0]=t%8;data[:,1]=2;data[:,2]=2
    data[:,7]=1;data[:,10]=101325;data[:,11]=477;data[:,17]=0;data[0,17]=3
    return t,data


class NavigationReproductionTests(unittest.TestCase):
    def test_original_body_is_verbatim_and_long_mixed_input_agrees(self):
        manifest=json.loads((ROOT/'build/host/inputs/factory/factory_navigation_body.json').read_text())
        raw=(ROOT/'work/四轴飞行器程序-V1.0/User/main.c').read_bytes()
        body=(ROOT/'build/host/inputs/factory/factory_navigation_body.inc').read_bytes()
        self.assertEqual(body,raw[manifest['byte_start']:manifest['byte_end']])
        self.assertEqual(hashlib.sha256(raw).hexdigest(),manifest['source_sha256'])
        t,data=fixture(30000);rng=np.random.default_rng(103)
        data[:,3:5]=rng.normal(0,8,(len(t),2));data[:,5:7]=rng.normal(0,.04,(len(t),2))
        data[:,7]+=rng.normal(0,.02,len(t));data[:,8:10]=rng.normal(0,20,(len(t),2))
        data[:,10]+=rng.normal(0,10,len(t));data[:,11]+=rng.normal(0,20,len(t))
        data[:,12:14]=rng.integers(-10,11,(len(t),2));data[:,14]=np.sin(t*.0005)*20
        data[:,15:17]=rng.normal(0,20,(len(t),2))
        data[2000:2500,1]=0;data[5000:9000,1]=1;data[5000,17]=3;data[9000,17]=2
        data[11000:12000,2]=0;data[13000:14500,11]=-1
        c,cpp,report=compare(t,data)
        self.assertTrue(report['exact_equal'],report['maximum_absolute_difference'])
        np.testing.assert_array_equal(c,cpp)
        # Separate objects/processes reset the accumulated filters and controllers.
        c2,cpp2,_=compare(t[:100],data[:100]);np.testing.assert_array_equal(c2,c[:100]);np.testing.assert_array_equal(cpp2,cpp[:100])

    def test_original_stale_range_and_five_call_delay_are_preserved(self):
        t,data=fixture(100);data[30:,11]=-1;data[21,9]=100
        c,cpp,report=compare(t,data);self.assertTrue(report['exact_equal'])
        laser=c[:,OUTPUTS.index('laser_height_cm')]
        self.assertAlmostEqual(laser[28],47.7,places=4)
        self.assertTrue(np.all(laser[30:]==laser[28]))
        # Phase7 index21 injects a gyro impulse. Original N=6 shifts before
        # returning slot0: five later phase7 calls, i.e. row31, NOT row33.
        forward=c[:,OUTPUTS.index('forward_velocity_units')]
        self.assertTrue(np.all(forward[:31]==0));self.assertNotEqual(forward[31],0)

    def test_reject_gaps_nonfinite_fractional_modes_and_write_evidence(self):
        t,data=fixture(20)
        with self.assertRaises(ValueError):compare(t+np.arange(len(t)),data)
        for index,value in ((5,float('nan')),(1,.5),(11,-.5),(12,32768)):
            bad=data.copy();bad[4,index]=value
            with self.assertRaises(ValueError):compare(t,bad)
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);src=root/'input.csv'
            with src.open('w',newline='') as f:
                w=csv.writer(f);w.writerow(['t_ms',*INPUTS]);w.writerows([[time,*row] for time,row in zip(t,data)])
            self.assertEqual(main([str(src),'--output',str(root/'out')]),0)
            report=json.loads((root/'out/report.json').read_text())
            self.assertTrue(report['exact_equal']);self.assertFalse(report['hardware_tested'])
            self.assertEqual(report['input_sha256'],hashlib.sha256(src.read_bytes()).hexdigest())

if __name__=='__main__':unittest.main()
