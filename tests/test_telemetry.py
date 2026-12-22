import subprocess
import sys
import unittest
from pathlib import Path
from groundstation.freshness import annotate
from groundstation.protocol import Frame, STREAM
from groundstation.telemetry import decode

class TelemetryGolden(unittest.TestCase):
    def test_flight_snapshot_is_independently_timed(self):
        # The first event can precede the first background status sample.
        current = {'sample_ms':4294967290, 'received_age_ms':12}
        annotate({'flight':current})
        self.assertEqual(current['sample_state'], 'current')
        current['received_age_ms']=3010
        annotate({'flight':current, 'status':{'sample_ms':3000,'received_age_ms':4}})
        self.assertEqual(current['sample_state'], 'stale')
        with self.assertRaisesRegex(ValueError, 'Unsupported flight'):
            decode(Frame(STREAM,60,1,0,1,bytes([2])+bytes(17)))
        with self.assertRaisesRegex(ValueError, 'Unsupported controller'):
            decode(Frame(STREAM,61,1,0,1,bytes([2])+bytes(17)))

    def test_firmware_packer_python_schema(self):
        exe=Path(__file__).resolve().parents[1]/'build/host'/('test_telemetry.exe' if sys.platform=='win32' else 'test_telemetry')
        data={}
        for line in subprocess.check_output([str(exe)],text=True).splitlines():
            group,hex_=line.split();frame=Frame.decode(bytes.fromhex(hex_));self.assertEqual(frame.type,int(group));data[int(group)]=decode(frame)
        expected={
            32:[2,1,3,4,5,6,0xabcd,3.756,None,34,80,90],
            33:[5.73,-11.46,17.19,1.5,3,4.5,-1,-4,-7],
            34:[-32768,32767,2048,-10,20,-30,.75,34,0xabcd],
            35:[-1.234,5.678,.477,.123,-.456,.078,.05],
            36:[2.345,-6.789,.9,.2,-.1,.15,-28.65],
            37:[0,100,50,None,3,6,9,None,33],
            38:[-25,17,120,127,128,0x123456,.5,-.321,.654,80],
            39:[20,100,5,6,7,8,9],
            40:list(range(1,10)),41:[n*.01 for n in range(1,10)],
            42:[100,101,102,10.5,21,31.5,50,5.73,3],
            43:[101234,23.45,-.12,.477,.078,.5,100,0xabcd],
            44:list(range(-1,-10,-1)),45:[17,18,19,8,10,9],
            46:[1,2,.04,-28.65,12500,2],47:[.1,.2,.3,1.5,3,4.5,34,.75,0xabcd],
            50:[31,23,0,34,32,None,1250,8,None,12],
            48:[500,245,247,1024,3072,769],49:[100,200,300,400,500,600,700,None,2000],
            51:[1,0,2,13,125,300,4,60],58:[70001,3,9,70002,65535],
            60:[1,7,2,1,5,7,255,3,0xffffff90,-100,75,-5,10,30,3],
            61:[1,1,.015,.001,0,3,.015,.001,0,3],
            59:[-1.5,.5,-105,-28,-186,8,23,4,3,1841],
        }
        timestamps={33:1201,34:1200,35:1206,36:1206,37:1203,38:1202,40:1203,41:1204,42:1205,44:1201,47:1200,61:1204}
        for group,values in expected.items():
            with self.subTest(group=group):
                self.assertEqual(len(values),len(data[group]['values']))
                for actual,target in zip(data[group]['values'].values(),values):
                    if target is None:self.assertIsNone(actual)
                    else:self.assertAlmostEqual(actual,target,places=5)
                self.assertEqual(data[group]['sample_ms'],timestamps.get(group,1234))

if __name__=='__main__':unittest.main()
