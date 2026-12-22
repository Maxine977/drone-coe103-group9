import csv
import io
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
import zipfile
from unittest.mock import Mock, patch
from urllib.request import Request, urlopen
from urllib.error import HTTPError
from groundstation.station import Station
from groundstation.server import make_server
from groundstation.recording import Recorder, QueuedRecorder, samples, export_csv, export_file, recording_parts
from groundstation.protocol import Frame, TELEMETRY
from groundstation.client import UncertainResult
from groundstation.transport import NativeTransport

def rotated(directory):
    recorder=Recorder(Path(directory),{'simulation':True},max_bytes=1)
    frame=Frame(TELEMETRY,35,7,123,5,bytes(18)).encode()
    recorder.event('mission',{'waypoints':[[1,2,3]]})
    recorder('rx',frame[:14])
    recorder('rx',frame[14:])
    recorder.event('parameter_read','完成')
    recorder.event('mission',{'waypoints':[[4,5,6]]})
    recorder('rx',Frame(TELEMETRY,35,8,133,5,bytes(18)).encode())
    recorder.close()
    return recording_parts(recorder.path)

class RecordingTests(unittest.TestCase):
    def test_any_part_replays_same_stream_and_mission(self):
        with tempfile.TemporaryDirectory() as directory:
            parts=rotated(directory)
            self.assertEqual(len(parts),6)
            other=rotated(directory)
            self.assertNotEqual(parts,other)
            for path in parts:
                rows=list(samples(path))
                self.assertEqual([r['sequence'] for r in rows],[7,8])
                self.assertEqual([r['mission']['waypoints'][0][0] for r in rows],[1,4])
                self.assertTrue(all(r['simulation'] for r in rows))

    def test_transport_reset_drops_partial_frame_and_mission(self):
        with tempfile.TemporaryDirectory() as directory:
            log=Recorder(Path(directory),{},max_bytes=1)
            frame=Frame(TELEMETRY,35,1,10,3,bytes(18)).encode()
            log.event('mission',{'waypoints':[]})
            log('rx',frame[:15]); log.event('transport_reset','reopen')
            log('rx',frame[15:]); log('rx',frame); log.close()
            rows=list(samples(log.path))
            self.assertEqual(len(rows),1)
            self.assertIsNone(rows[0]['mission'])

    def test_missing_parts_preserve_previous_export(self):
        for index in (0,2,5):
            with self.subTest(index=index), tempfile.TemporaryDirectory() as directory:
                parts=rotated(directory)
                parts[index].unlink()
                destination=Path(directory)/'previous.csv'
                destination.write_bytes(b'previous')
                with self.assertRaisesRegex(ValueError,'part|recording_end'):
                    export_file(parts[1],destination)
                self.assertEqual(destination.read_bytes(),b'previous')
                self.assertEqual(len(list(Path(directory).iterdir())),6)
                with self.assertRaises(ValueError): export_file(parts[1],parts[3])

    def test_corrupt_part_identity_count_row_and_clock(self):
        for line,key,value,reason in (
                (0,'recording','different','identity'),(0,'first_row',13,'cumulative'),
                (0,'simulation',False,'simulation'),(1,'direction','bad','direction'),
                (1,'hex','xx','row 2'),(1,'t',0,'nonmonotonic'),(1,None,None,'JSON object')):
            with self.subTest(key=key), tempfile.TemporaryDirectory() as directory:
                parts=rotated(directory)
                part=parts[2]
                rows=[json.loads(row) for row in part.read_bytes().splitlines()]
                if key: rows[line][key]=value
                else: rows[line]=[]
                part.write_bytes(b''.join(json.dumps(row).encode()+b'\n' for row in rows))
                with self.assertRaisesRegex(ValueError,reason): list(samples(parts[0]))

    def test_terminal_failure_and_truncated_intermediate_part(self):
        with tempfile.TemporaryDirectory() as directory:
            parts=rotated(directory)
            parts[-1].write_bytes(parts[-1].read_bytes().replace(b'"dropped":0',b'"dropped":1'))
            with self.assertRaisesRegex(ValueError,'Incomplete'): list(samples(parts[0]))
            parts[2].write_bytes(parts[2].read_bytes()[:-1])
            with self.assertRaisesRegex(ValueError,'Truncated'): list(samples(parts[0]))

    def test_legacy_v1_is_independent_and_recovers_truncated_tail(self):
        with tempfile.TemporaryDirectory() as directory:
            for i in range(2):
                part=Path(directory)/f'20261010T101010Z-abcdef-{i:03d}.jsonl'
                frame=Frame(TELEMETRY,35,i,111,1,bytes(18)).encode()
                part.write_bytes(b'{"schema":"g9.raw.v1"}\n'+
                                 json.dumps(dict(t=1,direction='rx',hex=frame.hex())).encode()+b'\n{"t":\xe6')
                self.assertEqual([r['sequence'] for r in samples(part)],[i])
    def test_queue_drain_timestamps_and_terminal_evidence(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder=QueuedRecorder(Path(directory),{})
            recorder('tx',b'abc'); recorder.event('mission',{'waypoints':[]}); recorder.close()
            status=recorder.status(); self.assertIsNone(status['error']); self.assertEqual(status['written'],2)
            rows=[json.loads(line) for line in recorder.path.read_text(encoding='utf-8').splitlines()]
            self.assertEqual(rows[1]['hex'],'616263')
            self.assertEqual(rows[-1]['event'],'recording_end')
            self.assertIsNone(rows[-1]['result']['error'])
            self.assertLessEqual(rows[1]['t'],rows[2]['t'])
    def test_stalled_disk_bounded_queue_and_close(self):
        entered=threading.Event(); release=threading.Event(); rows=[]
        class Stalled:
            path=Path('stalled.jsonl')
            def __init__(self,*args): pass
            def append(self,row): entered.set(); release.wait(2); rows.append(row)
            def close(self): pass
        recorder=QueuedRecorder(Path('.'),{},capacity=2,factory=Stalled)
        try:
            recorder('tx',b'a'); self.assertTrue(entered.wait(1))
            recorder('rx',b'b'); recorder('tx',b'c'); recorder('rx',b'd')
            status=recorder.status(); self.assertIn('overflow',status['error']); self.assertEqual(status['queued'],2)
            recorder.close(timeout=.01); self.assertTrue(recorder.thread.is_alive())
        finally: release.set(); recorder.close()
        self.assertEqual(recorder.status()['dropped'],3)
        self.assertIn('overflow',rows[-1]['result']['error'])
    def test_failed_header_closes_open_file(self):
        class BadFile(io.StringIO):
            def write(self,s): raise OSError('disk full')
        stream=BadFile()
        with tempfile.TemporaryDirectory() as directory, patch.object(Path,'open',return_value=stream):
            with self.assertRaises(OSError): Recorder(Path(directory),{})
        self.assertTrue(stream.closed)
    def test_chunk_reassembly_csv_missing_and_truncated_tail(self):
        with tempfile.TemporaryDirectory() as directory:
            log=Recorder(Path(directory),{'simulation':True})
            frame=Frame(TELEMETRY,35,1,0xfffffff0,3,b'\0'*16+b'\xff\xff').encode()
            log('tx',frame); log('rx',b'noise'+frame[:17]); log('rx',frame[17:]); log.close()
            with log.path.open('a',encoding='utf-8') as f:f.write('{"t":')
            rows=list(samples(log.path)); self.assertEqual(len(rows),1)
            self.assertEqual(rows[0]['sample_ms'],0xfffffff0)
            self.assertEqual(rows[0]['values']['height_m'],0)
            self.assertIsNone(rows[0]['values']['position_sigma_m'])
            out=io.StringIO(); export_csv(log.path,out); out.seek(0); values=list(csv.DictReader(out))
            self.assertEqual(values[-1]['value'],''); self.assertEqual(values[2]['value'],'0.0')
    def test_rotation_and_corrupt_complete_row(self):
        with tempfile.TemporaryDirectory() as directory:
            log=Recorder(Path(directory),{},max_bytes=100)
            for _ in range(5):log('rx',b'0'*32)
            log.close(); self.assertGreater(len(list(Path(directory).glob('*.jsonl'))),1)
            with log.path.open('a',encoding='utf-8') as f:f.write('{broken}\n')
            with self.assertRaisesRegex(ValueError,'row'):list(samples(log.path))

class StationTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(); self.station=Station(Path(self.tmp.name))
    def tearDown(self): self.station.close();self.tmp.cleanup()
    def job(self, action, args=None, key=None):
        id_=self.station.submit(action,args or {},key)
        end=time.monotonic()+5
        while time.monotonic()<end:
            result=self.station.result(id_)
            if result['state']!='queued':return result
            time.sleep(.005)
        self.fail('Station job did not complete')
    def connect(self):self.assertEqual(self.job('connect',{'profile':'simulation'})['state'],'done')

    def test_default_observation_rate_is_50_hz(self):
        self.assertEqual(self.station.poll_rate,50)

    def test_negotiated_catalogue_and_navigation_polling(self):
        self.connect()
        self.assertEqual(len(self.station.parameter_catalog()),87)
        end=time.monotonic()+2
        while 'navigation_health' not in self.station.snapshot()['latest'] and time.monotonic()<end: time.sleep(.02)
        self.assertIn('navigation_health',self.station.snapshot()['latest'])
        self.station.client.parameter_count=83
        self.assertEqual(len(self.station.parameter_catalog()),83)
        result=self.job('parameter_read');self.assertEqual(result['state'],'done')
        self.assertEqual(len(result['value']),83)
        result=self.job('parameter_stage',{'values':{'1':1.2,'21':1}})
        self.assertEqual(result['state'],'error')
        result=self.job('parameter_read',{'ids':[1]})
        self.assertAlmostEqual(result['value']['1']['pending'],.8)

    def test_history_cursor_minute_wrap_and_new_session(self):
        st=self.station
        with st.lock:
            # Cross the 32-bit millisecond wrap at 500 samples/s.
            def emit(t):
                st._receive(dict(name='scope_accel',group=56,sample_ms=(t-5000)&0xffffffff,
                                 values={'ax':t,'ay':0,'az':0}))
            for t in range(0,64000,2): emit(t)
            initial=st.snapshot(0)
            rows=initial['history']
            self.assertLessEqual(rows[0]['values']['ax'],4000)
            self.assertGreater(rows[0]['values']['ax'],0)
            self.assertEqual(len(st.snapshot()['history']),1500)
            cursor=(initial['sequence'],initial['epoch'])
            self.assertEqual(st.snapshot(*cursor)['history'],[])
            emit(64000); emit(64002)
            self.assertEqual([r['values']['ax'] for r in st.snapshot(*cursor)['history']],[64000,64002])
            st._play(dict(event='transport_reset'))
            emit(2)
            reset=st.snapshot(*cursor)
            self.assertNotEqual(reset['epoch'],cursor[1])
            self.assertEqual([r['values']['ax'] for r in reset['history']],[2])

    def test_replay_ages_use_recorded_time_and_do_not_mutate_evidence(self):
        with self.station.lock:
            self.station.mode='replay'; self.station.replay_clock=12
            self.station._receive(dict(name='status',group=32,sample_ms=1000,received_s=10,values={'flags':3}))
            self.station._receive(dict(name='navigation',group=35,sample_ms=800,received_s=10.1,values={'height_m':0}))
            snapshot=self.station.snapshot()['latest']
            self.assertEqual(snapshot['navigation']['received_age_ms'],1900)
            self.assertEqual(snapshot['navigation']['sample_age_ms'],2200)
            self.assertNotIn('sample_state',self.station.history[-1])
            self.assertNotIn('sample_state',self.station.latest['navigation'])
            self.station.replay_clock=13
            self.assertEqual(self.station.snapshot()['latest']['navigation']['sample_state'],'unknown')

    def test_unwritable_recording_does_not_block_commands(self):
        # A real invalid filesystem target; no serial transport mock involved.
        blocked=Path(self.tmp.name)/'file'; blocked.write_text('not a directory')
        self.station.log_directory=blocked
        self.connect()
        end=time.monotonic()+1
        while not self.station.snapshot()['recording']['error'] and time.monotonic()<end: time.sleep(.005)
        self.assertTrue(self.station.snapshot()['recording']['error'])
        self.assertTrue(self.station.snapshot()['connected'])
        self.assertEqual(self.job('command',{'command':1})['state'],'done')
        self.assertEqual(self.job('command',{'command':0})['state'],'done')
        self.assertEqual(self.job('mission_read')['state'],'done')
        self.assertEqual(self.job('disconnect')['state'],'done')
        self.assertTrue(self.station.snapshot()['recording']['error'])
    def test_stalled_recording_does_not_block_stop(self):
        self.connect(); self.assertEqual(self.job('command',{'command':1})['state'],'done')
        entered=threading.Event(); release=threading.Event(); original=Recorder.append
        def blocked(recorder,row):
            entered.set(); release.wait(2); return original(recorder,row)
        try:
            with patch.object(Recorder,'append',blocked):
                self.station.recorder.event('test','stall'); self.assertTrue(entered.wait(1))
                stop=self.station.submit('command',{'command':0})
                end=time.monotonic()+.5
                while self.station.result(stop)['state']=='queued' and time.monotonic()<end:time.sleep(.005)
                self.assertEqual(self.station.result(stop)['state'],'done')
        finally: release.set()
    def test_disconnect_cleans_recorder_despite_transport_close_error(self):
        self.connect(); recorder=self.station.recorder; original=self.station.client.close
        def close(): original(); raise OSError('device removed')
        self.station.client.close=close
        self.assertEqual(self.job('disconnect')['state'],'done')
        self.assertIsNone(self.station.client); self.assertIsNone(self.station.recorder)
        self.assertFalse(recorder.thread.is_alive()); self.assertFalse(self.station.connected)
        self.assertIn('device removed',self.station.snapshot()['error'])
    def test_handshake_failure_retains_owned_transport_for_cleanup(self):
        with patch('groundstation.station.Client.hello',side_effect=OSError('handshake failed')):
            self.assertEqual(self.job('connect',{'profile':'simulation'})['state'],'error')
        transport=self.station.client.transport
        self.assertFalse(transport.closed); self.assertFalse(self.station.connected)
        self.assertEqual(self.job('disconnect')['state'],'done'); self.assertTrue(transport.closed)
        self.connect()

    def test_missing_renewal_ack_with_continuing_frames(self):
        # Exercise only the scheduler, without a second reader on the transport.
        station=Station.__new__(Station)
        station.streaming=True
        station.poll_schedule,station.poll_rate='imu',100
        station.stream_start=station.next_renew=time.monotonic()
        client=station.client=Mock(stream_frames=30,stream_received=station.stream_start)
        timeout=UncertainResult(Frame(0x90,13,1,0,7))
        def lost_ack(*args):
            client.stream_frames+=8
            raise timeout
        client.subscribe.side_effect=lost_ack
        station._stream_step(station.next_renew)
        self.assertTrue(station.streaming and station.stream_warning)
        self.assertGreater(station.next_renew,station.stream_start)
        client.subscribe.side_effect=None
        station._stream_step(station.next_renew)
        self.assertFalse(station.stream_warning)
        client.stream_received=station.next_renew
        client.subscribe.side_effect=timeout
        with self.assertRaises(UncertainResult):station._stream_step(station.next_renew)

    def test_stream_reconnect_and_recorded_scope(self):
        links=[]
        def serial(*args,**kwargs):
            links.append(NativeTransport())
            return links[-1]
        with patch('groundstation.station.SerialTransport',side_effect=serial):
            self.job('schedule',{'name':'accel','rate':250})
            self.assertEqual(self.job('connect',{'profile':'nrf-raw32','port':'TEST'})['state'],'done')
            first=self.station.client
            self.assertTrue(self.station.streaming)
            links[0].close()
            end=time.monotonic()+3
            while time.monotonic()<end:
                d=self.station.snapshot()
                if len(links)==2 and d['samples_per_second'].get('scope_accel',0)>60:break
                time.sleep(.01)
            self.assertEqual(len(links),2)
            self.assertIs(first,self.station.client)
            self.assertTrue(d['streaming'])
            self.assertGreater(d['distinct_per_second']['scope_accel'],50)
            self.job('disconnect')
            logged=list(samples(self.station.log_path(d['log'])))
            self.assertTrue(any(item['name']=='scope_accel' for item in logged))

    def test_reconnect_retries_handshake_before_poll_and_preserves_session(self):
        transports=[]
        def serial(*args,**kwargs):
            link=NativeTransport()
            transports.append(link)
            if len(transports)==2:
                def fail(data): raise OSError('handshake interrupted')
                link.write=fail
            return link
        self.job('schedule',{'name':'overview','rate':25})
        with patch('groundstation.station.SerialTransport',side_effect=serial):
            self.assertEqual(self.job('connect',{'profile':'nrf-raw32','port':'TEST'})['state'],'done')
            client=self.station.client
            session=client.session
            poll=client.poll
            failures=[UncertainResult(Frame(0x90,2,1,0,session)),OSError('removed')]
            seen=[]
            def interrupted(group):
                seen.append(len(transports))
                if failures: raise failures.pop(0)
                return poll(group)
            with patch.object(client,'poll',side_effect=interrupted):
                end=time.monotonic()+4
                while len(seen)<3 and time.monotonic()<end: time.sleep(.01)
            self.assertEqual(seen[:3],[1,1,3])
            self.assertEqual(client.session,session)
            self.assertEqual(client.mutation_seq,0)
            self.assertFalse(self.station.recovering)
            self.assertTrue(self.station.snapshot()['mission'])
            self.assertTrue(all(t.closed for t in transports[:2]))
            self.job('disconnect')
            self.assertTrue(transports[-1].closed)

    def test_api_job_dedup_staging_and_record_replay(self):
        self.connect()
        result=self.job('parameter_stage',{'values':{'1':1.3}},'unique-operation')
        self.assertEqual(result['state'],'done'); seq=self.station.client.mutation_seq
        self.assertEqual(self.job('parameter_stage',{'values':{'1':1.3}},'unique-operation'),result)
        self.assertEqual(self.station.client.mutation_seq,seq)
        with self.assertRaises(ValueError):self.station.submit('parameter_stage',{'values':{'1':1.4}},'unique-operation')
        end=time.monotonic()+2
        while not self.station.snapshot()['latest'].get('navigation') and time.monotonic()<end:time.sleep(.02)
        snapshot=self.station.snapshot(); self.assertTrue(snapshot['mission']);name=snapshot['log']
        version=snapshot['firmware_version']
        self.assertIsNotNone(version)
        self.assertTrue(self.station.log_path(name).is_file())
        self.assertEqual(self.job('replay',{'file':name,'speed':10})['state'],'done')
        time.sleep(.05); snapshot=self.station.snapshot()
        self.assertEqual(snapshot['firmware_version'],version)
        self.assertEqual(snapshot['mode'],'replay');self.assertFalse(snapshot['connected']);self.assertTrue(snapshot['mission'])
        self.assertEqual(self.job('command',{'command':1})['state'],'error')
        with self.assertRaises(ValueError):self.station.log_path('../secret.jsonl')
        # STOP while disconnected must not poison the next connection's cancellation flag.
        self.job('command',{'command':0});self.connect()

    def test_stop_cancels_queued_arm_and_start(self):
        self.connect();entered=threading.Event();release=threading.Event();original=self.station._execute
        def execute(action,args):
            if action=='block': entered.set();release.wait(2);return {}
            return original(action,args)
        self.station._execute=execute
        self.station.submit('block',{});self.assertTrue(entered.wait(1))
        arm=self.station.submit('command',{'command':1});start=self.station.submit('command',{'command':2})
        stop=self.station.submit('command',{'command':0});release.set()
        end=time.monotonic()+2
        while self.station.result(stop)['state']=='queued' and time.monotonic()<end:time.sleep(.005)
        self.assertEqual(self.station.result(arm)['state'],'error');self.assertEqual(self.station.result(start)['state'],'error')
        self.assertEqual(self.station.result(stop)['state'],'done')
        self.assertEqual(self.station.client.poll(32)['values']['run_state'],0)

    def test_http_local_token_and_payload_validation(self):
        server=make_server(self.station,0);thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
        base=f'http://127.0.0.1:{server.server_port}'
        try:
            with urlopen(base+'/api/state') as r: token=json.load(r)['token']
            body=json.dumps({'action':'connect','args':{'profile':'simulation'}}).encode()
            def post(headers):return urlopen(Request(base+'/api/action',data=body,headers=headers),timeout=3)
            with self.assertRaises(HTTPError) as e:post({})
            self.assertEqual(e.exception.code,403)
            with self.assertRaises(HTTPError) as e:post({'X-G9-Token':token,'Origin':'https://external.invalid'})
            self.assertEqual(e.exception.code,403)
            with post({'X-G9-Token':token,'Origin':base}) as r:self.assertEqual(r.status,202)
            with self.assertRaises(HTTPError) as e:urlopen(Request(base+'/api/state',headers={'Host':'external.invalid'}))
            self.assertEqual(e.exception.code,403)
        finally:server.shutdown();server.server_close();thread.join(2)

    def test_multipart_http_replay_raw_and_cli_agree(self):
        parts=rotated(self.tmp.name)
        server=make_server(self.station,0)
        thread=threading.Thread(target=server.serve_forever,daemon=True); thread.start()
        base=f'http://127.0.0.1:{server.server_port}/api/'
        try:
            with urlopen(base+'logs') as response: logs=json.load(response)
            self.assertEqual(logs,[dict(name=parts[0].name,parts=len(parts),bytes=sum(p.stat().st_size for p in parts))])
            with urlopen(base+'log/'+parts[1].name) as response:
                self.assertEqual(response.headers.get_content_type(),'application/zip')
                with zipfile.ZipFile(io.BytesIO(response.read())) as archive:
                    self.assertEqual(archive.namelist(),[p.name for p in parts])
                    for p in parts: self.assertEqual(archive.read(p.name),p.read_bytes())
            destination=Path(self.tmp.name)/'flight.csv'
            export_file(parts[-1],destination)
            with urlopen(base+'csv/'+parts[0].name) as response:
                self.assertEqual(response.read(),destination.read_bytes())
            values=list(csv.DictReader(io.StringIO(destination.read_text(encoding='utf-8-sig'))))
            self.assertEqual({row['sequence'] for row in values},{'7','8'})
            self.station._event('unrelated','old')
            self.assertEqual(self.job('replay',{'file':parts[3].name,'speed':10})['state'],'done')
            end=time.monotonic()+1
            while self.station.replay and time.monotonic()<end: time.sleep(.005)
            state=self.station.snapshot()
            self.assertEqual([r['sequence'] for r in state['history']],[7,8])
            self.assertEqual(state['mission']['waypoints'],[[4,5,6]])
            self.assertIn('parameter_read',[e['action'] for e in state['events']])
            self.assertNotIn('unrelated',[e['action'] for e in state['events']])
            parts[2].unlink()
            with self.assertRaises(HTTPError) as error: urlopen(base+'csv/'+parts[0].name)
            self.assertEqual(error.exception.code,400)
            self.assertEqual(self.job('replay',{'file':parts[0].name})['state'],'error')
        finally:server.shutdown();server.server_close();thread.join(2)

if __name__=='__main__':unittest.main()
