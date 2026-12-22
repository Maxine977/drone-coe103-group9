import csv
import struct
import tempfile
import unittest
from pathlib import Path
from groundstation.protocol import Frame, STREAM, USB_V2, wire_frame
from research.carry100 import Route, Sample, ROUTE, record


class CarryTest(unittest.TestCase):
    def test_radio_recording(self):
        class Link:
            radio = profile = USB_V2
            seq = 0
            def write(self, data):
                self.request = Frame.decode(data)

            def read(self, timeout):
                self.seq += 1
                idx = 0 if self.seq <= 160 else 1+(self.seq-161)//510
                x,y = ROUTE[idx]
                data = struct.pack('<hhHHHhhhBB',int(x*1000),int(y*1000),980,1,2,0,0,0,25,103)
                f = Frame(STREAM,62,self.seq,self.seq*10,self.request.session,data)
                return wire_frame(f.encode(),USB_V2)

        tones = []
        link = Link()
        with tempfile.TemporaryDirectory() as tmp:
            result = record(link,Path(tmp),tones.append)
            self.assertEqual(tones,[0,1,2,3,4])
            self.assertEqual(result['received_hz'],100)
            self.assertEqual(link.request.payload,bytes([0,0]))
            with (Path(tmp)/'samples.csv').open() as f:
                self.assertEqual(len(list(csv.reader(f))),result['received']+1)

    def setUp(self):
        self.route = Route()
        self.n = 0

    def send(self, x=0, y=0, age=10):
        self.n += 1
        return self.route.push(Sample(10*self.n, (65500+self.n) % 65536, x, y, 1020,
                                      0, 0, .1, -.1, 0, age, 100, True, True))

    def test_gates_and_route(self):
        for _ in range(200):
            self.assertIsNone(self.send(age=200))
        for _ in range(200):
            self.send(500,-500)
        self.assertEqual(len(self.route.points),1)
        for i, (x,y) in enumerate(ROUTE[1:],1):
            for _ in range(520):
                if self.send(x*1000+500+i*10, y*1000-500):
                    break
            self.assertEqual(len(self.route.points),i+1)
            self.assertEqual(self.route.points[-1]['estimate_minus_marker_mm'],[10*i,0])
        self.assertTrue(self.route.summary()['complete'])
        self.assertEqual(self.route.summary()['received_hz'],100)

    def test_loss_and_clock(self):
        for _ in range(200):
            self.n+=1
            self.assertIsNone(self.send())
        self.assertEqual(self.route.summary()['lost'],199)
        self.n=0
        with self.assertRaises(RuntimeError):
            self.send()

    def test_partial_radio_window_reports_actual_rate(self):
        for i in range(115):
            if i%3==0:
                self.n+=1
            self.send()
        self.assertEqual(len(self.route.points),1)
        self.assertAlmostEqual(self.route.points[0]['window_hz'],75,delta=1)

    def test_resubscribe_breaks_dwell(self):
        for _ in range(140):
            self.send()
        s = self.route.previous._replace(sequence=1,time_ms=2016)
        self.assertIsNone(self.route.push(s))
        self.assertEqual(len(self.route.window),1)
        self.assertEqual(self.route.lost,61)
        self.assertEqual(self.route.gaps[0]['before'],1400)

    def test_short_renewal_keeps_hold_but_151_ms_breaks_it(self):
        for _ in range(140):
            self.send()
        s = self.route.previous._replace(sequence=1,time_ms=1538)
        self.assertEqual(self.route.push(s)['index'],0)
        self.assertEqual(len(self.route.gaps),1)
        self.route = Route()
        for _ in range(140):
            self.send()
        s = self.route.previous._replace(sequence=1,time_ms=self.route.previous.time_ms+151)
        self.assertIsNone(self.route.push(s))
        self.assertEqual(len(self.route.window),1)

    def test_short_measured_leg_is_opt_in_and_does_not_scale_positions(self):
        for threshold, count in ((.6,2),(.25,3)):
            self.route = Route(threshold)
            for x,y in [(0,0),(4300,-60),(4200,1060)]:
                for _ in range(520):
                    self.send(x,y)
            self.assertEqual(len(self.route.points),count)
        self.assertEqual(self.route.points[-1]['xy_mm'],(4200,1060))

    def test_face_legs_wrap_and_wait(self):
        route = Route(face_legs=True)
        for i,(x,y) in enumerate(ROUTE):
            for j in range(600):
                self.n += 1
                yaw = (179 + max(0,i-1)*90 + 180)%360-180
                if i==2 and j<30:
                    yaw=179
                pt=route.push(Sample(10*self.n,self.n,x*1000,y*1000,980,
                                    0,0,0,0,yaw,12,100,True,True))
                if i==2 and j==29:
                    self.assertEqual(len(route.turns),1)
                if pt:
                    break
        self.assertTrue(route.summary()['complete'])
        self.assertEqual([r['yaw_deg'] for r in route.turns],[179,-91,-1,89])
