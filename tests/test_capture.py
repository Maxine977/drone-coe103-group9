import csv
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest
from unittest import mock
from types import SimpleNamespace
from groundstation.protocol import crc16
from research.capture import Decoder,decode,export,Reference,record
from research.fusion_capture import export as fusion_export

ROOT=Path(__file__).resolve().parents[1]
def packet(seq,now,flow=None):
    p=bytearray(80);p[:8]=b'G9CP\x01\x0f\x50\x00'
    flow=now-now%8-1 if flow is None else flow
    struct.pack_into('<7I',p,8,seq,now,now,max(0,flow),now-now%40,now-now%40,now-now%32)
    struct.pack_into('<11h',p,36,100,-200,2048,32,-64,16,1,2,3,4,5)
    p[58:62]=bytes([100,128,63,0]);struct.pack_into('<ffII',p,62,.477,101325.,100,0)
    struct.pack_into('<H',p,78,crc16(p[:78]));return bytes(p)

def checksum(p):
    struct.pack_into('<H',p,len(p)-2,crc16(p[:-2]));return bytes(p)

def packet2(seq,now,*,flow=None,imu=None,interval=8,ready=31,seen=31):
    p=bytearray(packet(seq,now,flow)[:78]+bytes(18));p[4]=2;p[5]=1|((ready&7)<<1)
    struct.pack_into('<H',p,6,96)
    if imu is not None:struct.pack_into('<I',p,16,imu)
    struct.pack_into('<HBBIII',p,78,interval,ready,seen,0x12345678,0x87654321,0xfedcba98)
    return checksum(p)

class CaptureTests(unittest.TestCase):
    def test_native_packet_and_motor_lock(self):
        exe=ROOT/'build/host/test_bench_capture.exe'
        if not exe.exists():exe=ROOT/'build/host/test_bench_capture'
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'native.bin';subprocess.run([str(exe),str(path)],check=True,capture_output=True)
            row=decode(path.read_bytes());self.assertEqual(row['ax'],100);self.assertEqual(row['ay'],-200)
            self.assertEqual(row['gx'],32);self.assertEqual(row['gy'],-64);self.assertGreaterEqual(row['dropped'],43)
            self.assertEqual(row['version'],2);self.assertEqual(row['flow_interval_ms'],32)
            self.assertEqual((row['ready_mask'],row['seen_mask']),(14,31))
            self.assertEqual([row[k] for k in ('flow_resyncs','imu_misses','bus_errors')],[0x12345678,0x87654321,0xfedcba98])

    def test_both_versions_every_split_and_bounded_resync(self):
        v1,v2=packet(0,0,0),packet2(1,2,flow=0,interval=32)
        self.assertIsNone(decode(v1)['flow_interval_ms']);self.assertIsNone(decode(v1)['seen_mask'])
        self.assertEqual(decode(v2)['flow_interval_ms'],32)
        malformed=[]
        for version,size in ((0,80),(3,96),(2,80),(1,96),(2,65535),(2,0)):
            p=bytearray(v2);p[4]=version;struct.pack_into('<H',p,6,size);malformed.append(checksum(p))
        p=bytearray(v2);p[80]|=128;malformed.append(checksum(p))
        p=bytearray(v2);p[81]|=128;malformed.append(checksum(p))
        p=bytearray(v2);p[5]^=2;malformed.append(checksum(p))
        p=bytearray(v2);p[30]^=1;malformed.append(bytes(p))
        for bad in malformed:
            with self.assertRaises(ValueError):decode(bad)
        stream=b'garbage'*13+b''.join(malformed)+v1+v2+b'G9CP\x02'
        for split in range(len(stream)+1):
            d=Decoder();rows=d.feed(stream[:split])+d.feed(stream[split:])
            self.assertEqual([r['version'] for r in rows],[1,2]);self.assertEqual(d.versions,{'1':1,'2':1})
            self.assertEqual(bytes(d.buffer),b'G9CP\x02');self.assertGreaterEqual(d.bad,len(malformed))
        d=Decoder()
        for byte in b''.join(malformed)*10:
            d.feed(bytes([byte]));self.assertLess(len(d.buffer),96)

    def test_diagnostics_unseen_zero_stamp_and_held_imu(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);src=root/'raw.bin';dst=root/'out.csv'
            # Zero is a valid published stamp in v2, distinct from not-yet-seen.
            src.write_bytes(packet2(0,0,flow=0,ready=0,seen=0,interval=65535)+
                            packet2(1,2,flow=0,imu=0)+packet2(2,4,flow=0,imu=0)+packet2(3,6,flow=0,imu=6))
            r=export(src,dst,'imu');self.assertEqual((r['rows'],r['imu_held_frames'],r['imu_unavailable_frames']),(2,1,1))
            self.assertAlmostEqual(r['maximum_imu_gap_s'],.006);self.assertAlmostEqual(r['maximum_snapshot_gap_s'],.002)
            with dst.open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
            self.assertEqual([float(x['t']) for x in rows],[0,.006])
            r=fusion_export(src,dst)
            with dst.open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
            self.assertEqual([float(x['t']) for x in rows],[0,.006]);self.assertEqual(float(rows[0]['flow_t']),0)
            self.assertEqual(float(rows[0]['flow_dt']),.008)
            r=export(src,dst,'diagnostics');self.assertEqual(r['rows'],4)
            with dst.open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
            self.assertEqual(rows[0]['imu_age_ms'],'');self.assertEqual(rows[1]['imu_age_ms'],'2')
            self.assertEqual(rows[0]['flow_interval_ms'],'65535');self.assertEqual(rows[0]['bus_errors'],str(0xfedcba98))
            src.write_bytes(packet(0,0,0));export(src,dst,'diagnostics')
            with dst.open(encoding='utf-8-sig') as f:row=next(csv.DictReader(f))
            self.assertEqual(row['seen_mask'],'');self.assertEqual(row['flow_interval_ms'],'')

    def test_failed_initialization_retains_diagnostics_and_error_report(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);src=root/'raw.bin';dst=root/'out.csv'
            src.write_bytes(b''.join(packet2(i,i*2,ready=0,seen=0,interval=65535) for i in range(10)))
            self.assertEqual(export(src,dst,'diagnostics')['rows'],10)
            for run in (lambda:export(src,dst,'imu'),lambda:fusion_export(src,dst)):
                with self.assertRaises(ValueError):run()
                r=json.loads(dst.with_suffix('.csv.json').read_text())
                self.assertFalse(r['complete']);self.assertEqual(r['imu_unavailable_frames'],10)
                self.assertEqual(r['input_sha256'],hashlib.sha256(src.read_bytes()).hexdigest())

    def test_readiness_freshness_and_invalid_windows_are_independent(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);src=root/'raw.bin';dst=root/'out.csv'
            src.write_bytes(packet2(0,0,flow=0,interval=0)+packet2(1,2,flow=1,interval=1)+
                            packet2(2,4,flow=3,interval=51)+packet2(3,6,flow=5,interval=65535)+
                            packet2(4,8,flow=7,ready=27))
            self.assertEqual(export(src,dst,'imu')['rows'],5)
            r=fusion_export(src,dst);self.assertEqual(r['rows'],5);self.assertEqual(r['flow_gaps_rejected'],4)
            with dst.open(encoding='utf-8-sig') as f:self.assertTrue(all(not x['flow_t'] for x in csv.DictReader(f)))
            # Even with seen=true, a failed initialization is never a valid sample.
            src.write_bytes(packet2(0,0,ready=15)+packet2(1,2,ready=31))
            self.assertEqual(export(src,dst,'magnetic')['rows'],1)
            src.write_bytes(packet2(0,100,imu=0)+packet2(1,102,imu=102)+packet2(2,104,imu=104))
            r=export(src,dst,'imu');self.assertEqual(r['rows'],2);self.assertEqual(r['imu_unavailable_frames'],1)
            # Snapshot clock remains regular even when acquisitions stop for 24ms.
            src.write_bytes(packet2(0,0)+b''.join(packet2(i,i*2,imu=0) for i in range(1,12))+packet2(12,24))
            for run in (lambda:export(src,dst,'imu'),lambda:fusion_export(src,dst)):
                r=run();self.assertEqual(r['rows'],2);self.assertEqual(r['imu_held_frames'],11)
                self.assertEqual(r['maximum_imu_gap_s'],.024);self.assertEqual(r['maximum_snapshot_gap_s'],.002)

    def test_variable_interval_and_packet_loss_never_define_window(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);src=root/'raw.bin';dst=root/'out.csv';ref=root/'reference.csv';meta=root/'reference.json'
            meta.write_text(json.dumps(dict(source='synthetic',time_alignment_record='same fixture clock')))
            with ref.open('w',newline='') as f:
                w=csv.writer(f);w.writerow(('t','forward_mps','right_mps','height_m'))
                for i in range(51):w.writerow((i*.002,.2,.1,.477))
            # Fresh IMU bracket [22,24] covers the recovered 23ms flow endpoint.
            src.write_bytes(packet2(0,0,flow=0,seen=1)+packet2(1,2,flow=1,interval=2)+
                            packet2(11,22,flow=1,interval=2)+packet2(12,24,flow=23,interval=32)+
                            packet2(13,26,flow=25,interval=65535)+packet2(14,28,flow=27,interval=50))
            r=export(src,dst,'flow',Reference(ref,meta));self.assertEqual(r['sequence_gaps'],9)
            with dst.open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
            self.assertEqual([float(x['dt']) for x in rows],[.002,.032,.05]);self.assertEqual(r['rejected_sensor_rows'],1)
            r=fusion_export(src,dst)
            with dst.open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
            self.assertEqual([float(x['flow_dt']) for x in rows if x['flow_dt']],[.002,.032,.05])
            self.assertEqual(r['flow_gaps_rejected'],1)

    def test_reset_transition_duplicate_and_partial_integrity(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);src=root/'raw.bin';dst=root/'out.csv'
            cases=(packet2(100,100)+packet2(0,2),packet2(0,0)+packet(1,2),
                   packet2(0,0)+packet2(0,2),packet2(0,100,imu=100)+packet2(1,102,imu=99))
            for data in cases:
                src.write_bytes(data+b'not-parsed-tail'*2000)
                for run in (lambda:export(src,dst,'imu'),lambda:fusion_export(src,dst)):
                    with self.assertRaises(ValueError):run()
                    r=json.loads(dst.with_suffix('.csv.json').read_text())
                    self.assertFalse(r['complete']);self.assertFalse(r['decode_complete']);self.assertIn('error',r)
                    self.assertEqual(r['input_sha256'],hashlib.sha256(src.read_bytes()).hexdigest())
            src.write_bytes(packet2(0xfffffffe,0xfffffffe,flow=0,seen=1)+
                            packet2(0xffffffff,0,flow=0,seen=1)*2+packet2(0,2,flow=0,seen=1))
            for run in (lambda:export(src,dst,'imu'),lambda:fusion_export(src,dst)):
                r=run();self.assertEqual(r['rows'],3);self.assertEqual(r['duplicates'],1);self.assertTrue(r['complete'])
            original=src.read_bytes()
            with self.assertRaises(ValueError):export(src,src,'imu')
            with self.assertRaises(ValueError):fusion_export(src,src)
            self.assertEqual(src.read_bytes(),original)
            sidecar=root/'out.csv.json';sidecar.write_bytes(original)
            with self.assertRaises(ValueError):export(sidecar,dst,'imu')
            self.assertEqual(sidecar.read_bytes(),original)

    def test_record_manifest_mismatch_is_not_hardware_identity(self):
        class Link:
            in_waiting=96
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def read(self,n):return packet2(0,0)
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);manifest=root/'manifest.json'
            for version in (1,2,None):
                m=dict(build_mode='bench_capture_motors_disabled')
                if version:m['capture_format']=dict(magic='G9CP',version=version,packet_bytes=80 if version==1 else 96,baud=921600)
                manifest.write_text(json.dumps(m));dst=root/f'{version}.bin'
                with mock.patch.dict('sys.modules',serial=SimpleNamespace(Serial=lambda *a,**kw:Link())), \
                     mock.patch('research.capture.time.monotonic',side_effect=[0,0,0,2,2]):
                    r=record('synthetic',dst,1,manifest)
                self.assertEqual(r['manifest_format_matches'],None if version is None else version==2)
                self.assertFalse(r['hardware_identity_verified']);self.assertEqual(r['observed_versions'],{'2':1})
                self.assertTrue(r['complete']);self.assertEqual(dst.read_bytes(),packet2(0,0))
    def test_resync_gaps_and_reset(self):
        decoder=Decoder();bad=bytearray(packet(0,100));bad[30]^=1
        data=b'noise'+bytes(bad)+packet(1,102)+packet(3,106);rows=[]
        for i in range(0,len(data),7):rows.extend(decoder.feed(data[i:i+7]))
        self.assertEqual(len(rows),2);self.assertGreater(decoder.bad,0);self.assertLess(len(decoder.buffer),80)
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);src=root/'raw.bin';dst=root/'imu.csv';src.write_bytes(data+b'G9')
            report=export(src,dst,'imu');self.assertEqual(report['sequence_gaps'],1);self.assertEqual(report['trailing_bytes'],2)
            with dst.open(encoding='utf-8-sig',newline='') as f:r=list(csv.DictReader(f))
            self.assertAlmostEqual(float(r[0]['ax_g']),200/2048);self.assertAlmostEqual(float(r[1]['t']),.004)
            src.write_bytes(packet(500,1000)+packet(0,2))
            with self.assertRaisesRegex(ValueError,'reset'):export(src,dst,'imu')
            src.write_bytes(packet(0xfffffffe,0xfffffffe,0)+packet(0xffffffff,0,0)+packet(0,2,0))
            self.assertEqual(export(src,dst,'imu')['rows'],3)
    def test_flow_reference_and_gyro_alignment(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);src=root/'raw.bin';ref=root/'ref.csv';meta=root/'ref.json';dst=root/'flow.csv'
            src.write_bytes(b''.join(packet(i,i*2) for i in range(501)))
            meta.write_text(json.dumps({'source':'synthetic fixture','time_alignment_record':'same synthetic clock'}))
            with ref.open('w',newline='') as f:
                w=csv.writer(f);w.writerow(('t','forward_mps','right_mps','height_m'))
                for i in range(501):w.writerow((i*.002,.2,.1,.477))
            report=export(src,dst,'flow',Reference(ref,meta));self.assertGreater(report['rows'],100)
            self.assertLess(report['maximum_sensor_gap_s'],.009)
            with dst.open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
            self.assertAlmostEqual(float(rows[0]['dt']),.008);self.assertAlmostEqual(float(rows[0]['forward_mps']),.2)
            self.assertAlmostEqual(float(rows[0]['gyro_x_rad_s']),-4*3.141592653589793/180)
            # Lost intermediate packets must not divide the next 8ms count
            # burst by 16/24ms and fabricate a smaller reference velocity.
            src.write_bytes(b''.join(packet(i,i*2) for i in range(501) if i not in range(80,88)))
            report=export(src,dst,'flow',Reference(ref,meta))
            with dst.open(encoding='utf-8-sig',newline='') as f:after_loss=list(csv.DictReader(f))
            self.assertTrue(all(abs(float(r['dt'])-.008)<1e-6 for r in after_loss))
            self.assertGreater(report['maximum_sensor_gap_s'],.02)
            meta.write_text('{}')
            with self.assertRaises(ValueError):Reference(ref,meta)

if __name__=='__main__':unittest.main()
