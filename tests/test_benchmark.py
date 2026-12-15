import unittest
from unittest.mock import patch
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
from groundstation.benchmark import run_stage,distribution
from groundstation.benchmark import main as benchmark_main
from groundstation.transport import NativeTransport
from groundstation.protocol import Frame,POLL

class Clock:
    def __init__(self): self.t=0
    def __call__(self): return self.t
    def sleep(self,seconds): self.t+=seconds

class Client:
    def __init__(self,clock,delay=.01,fail=False):
        self.clock=clock;self.delay=delay;self.fail=fail;self.sent=0;self.retries=0
        self.transport=SimpleNamespace(tx_bytes=0,rx_bytes=0)
    def poll(self,group):
        self.sent+=1;self.transport.tx_bytes+=32;self.clock.t+=self.delay
        if self.fail: raise TimeoutError('injected loss')
        self.transport.rx_bytes+=32
        return dict(name='resources',sample_ms=round(self.clock.t*1000),sequence=self.sent,values={'stack_free_bytes':None})

class BenchmarkTests(unittest.TestCase):
    def test_native_read_only_frames_and_report_survives_close_failure(self):
        native=NativeTransport(realtime=False); original=native.close
        def close(): original(); raise OSError('injected close failure')
        native.close=close
        with tempfile.TemporaryDirectory() as directory, patch('groundstation.benchmark.NativeTransport',return_value=native):
            output=Path(directory)/'out'
            result=benchmark_main(['--simulate','--rates','10','--duration','.1','--output',str(output)])
            self.assertEqual(result,1);self.assertTrue(native.closed)
            report=json.loads((output/'report.json').read_text(encoding='utf-8'))
            self.assertIn('close failure',report['close_error']);self.assertFalse(report['hardware_tested'])
            requests=[]
            for path in (output/'raw').glob('*.jsonl'):
                for line in path.read_text(encoding='utf-8').splitlines():
                    row=json.loads(line)
                    if row.get('direction')=='tx': requests.append(Frame.decode(bytes.fromhex(row['hex'])))
            self.assertTrue(requests);self.assertTrue(all(frame.type==POLL for frame in requests))
    def test_regular_schedule_counts_and_missing_values(self):
        clock=Clock();client=Client(clock)
        result=run_stage(client,10,1,[48],clock=clock,sleep=clock.sleep)
        self.assertEqual(result['successful'],10);self.assertEqual(result['skipped_slots'],0)
        self.assertEqual(result['counts']['tx_bytes'],320)
        self.assertAlmostEqual(result['completion_ms']['p95'],10)
        self.assertAlmostEqual(result['elapsed_seconds'],1)
        self.assertAlmostEqual(result['valid_frame_bytes_per_second'],320)
        self.assertAlmostEqual(result['successful_reply_gap_ms']['maximum'],100)
        self.assertIsNone(result['latest']['resources']['values']['stack_free_bytes'])
    def test_slow_failed_queries_do_not_burst_or_count_as_replies(self):
        clock=Clock();client=Client(clock,delay=.26,fail=True)
        result=run_stage(client,10,1,[32,48],clock=clock,sleep=clock.sleep)
        self.assertEqual(result['requests'],4);self.assertEqual(result['skipped_slots'],6)
        self.assertEqual(result['successful'],0);self.assertEqual(result['failed'],4)
        self.assertEqual(result['successful_completion_ms']['count'],0)
        self.assertIsNone(result['successful_reply_gap_ms']['maximum'])
        self.assertEqual([row['slot'] for row in result['requests_detail']],[0,3,6,9])
        self.assertEqual([row['group'] for row in result['requests_detail']],[32,48,32,48])
    def test_distribution_and_bounds(self):
        self.assertIsNone(distribution([])['p95'])
        self.assertEqual(distribution(range(1,101))['p95'],95)
        for rate,duration,groups in ((0,1,[32]),(61,1,[32]),(10,0,[32]),(10,1,[]),(10,1,[255])):
            with self.assertRaises(ValueError): run_stage(Client(Clock()),rate,duration,groups)

if __name__=='__main__': unittest.main()
