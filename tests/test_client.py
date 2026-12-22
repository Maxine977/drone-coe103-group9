import json
import math
from pathlib import Path
import struct
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from groundstation.client import Client, Command, Result, Rejected, UncertainResult
from groundstation.transport import NativeTransport
from groundstation.mission import Mission
from groundstation.protocol import Frame, REQUEST, COMMAND, HELLO, OPERATION_STATUS
from groundstation.telemetry import GROUPS, MISSION_STATES

class Lossy:
    def __init__(self, inner): self.inner=inner; self.drop=0; self.writes=[]; self.stale=b''
    def write(self,b): self.writes.append(b); self.inner.write(b)
    def read(self,timeout):
        b=self.inner.read(timeout)
        if self.drop and b: self.drop-=1; return b''
        if self.stale: b,self.stale=self.stale+b,b''
        return b
    def close(self): self.inner.close()

class ClientIntegration(unittest.TestCase):
    def setUp(self):
        self.native=NativeTransport(realtime=False); self.transport=Lossy(self.native)
        self.client=Client(self.transport,session=42,timeout=.002,clock=lambda:self.native.lib.Sim_Time()/1000)
        self.assertTrue(self.client.hello()['owner']); self.client.synchronize()
    def tearDown(self): self.client.close()

    def test_default_course_matches_firmware_and_example(self):
        expected=((5,0,1),(5,3.5,1),(0,3.5,1),(0,0,1))
        plan=Mission()
        self.assertEqual((plan.waypoints,plan.cruise_height,plan.speed),(expected,1,.4))
        self.assertEqual((plan.arrival_radius,plan.arrival_speed,plan.dwell),(.25,.12,2))
        self.assertEqual(self.client.read_mission().canonical(),plan.canonical())
        example=Path(__file__).resolve().parents[1]/'examples/indoor-5x3.5.json'
        self.assertEqual(Mission.from_dict(json.loads(example.read_text(encoding='utf8'))).canonical(),plan.canonical())

    def test_arrival_settings_roundtrip_and_replace(self):
        for radius,speed,dwell in [(.18,.08,1.25),(1,.4,10),(.01,.01,.5),(.4,.1,3),(.3,.1,3),(.25,.12,2)]:
            plan=Mission(arrival_radius=radius,arrival_speed=speed,dwell=dwell)
            self.assertEqual(self.client.upload_mission(plan),plan)
            self.assertEqual(self.client.read_mission(),plan)
        old=Mission.from_dict(dict(waypoints=[[1,0,1]],dwell=2))
        self.assertEqual((old.arrival_radius,old.arrival_speed,old.dwell),(.25,.12,2))
        for options in (dict(arrival_radius=0),dict(arrival_radius=1.01),dict(arrival_speed=.41),
                        dict(arrival_radius=.125),dict(arrival_speed=math.nan),dict(dwell=0)):
            with self.assertRaises(ValueError):
                self.client.upload_mission(Mission(**options))
        self.assertEqual(self.client.read_mission(),Mission())

    def test_fixed_arrival_firmware_keeps_legacy_plan(self):
        self.client.firmware_version='1.0.15'
        plan=self.client.read_mission()
        self.assertEqual((plan.arrival_radius,plan.arrival_speed),(.4,.05))
        self.assertEqual(self.client.upload_mission(plan),plan)
        with self.assertRaises(ValueError):
            self.client.upload_mission(Mission(arrival_radius=.25))

    def test_speed_cap_applies_before_wire_rounding(self):
        plan=Mission(speed=.25,cruise_height=.8)
        self.assertEqual(self.client.upload_mission(plan).canonical(),plan.canonical())
        with self.assertRaises(ValueError):
            self.client.upload_mission(Mission(speed=.4001))
        self.assertEqual(self.client.read_mission().canonical(),plan.canonical())

    def test_push_is_separate_from_reply_and_does_not_claim_control(self):
        from groundstation.protocol import STREAM, Frame
        seen=[]
        self.client.on_sample=seen.append
        self.client.subscribe('gyro',250)
        self.native.advance(120)
        before=self.client.mutation_seq
        self.assertEqual(self.client.poll(35)['group'],35)
        self.assertEqual(self.client.stream_frames,30)
        self.assertEqual(sum(row['name']=='scope_gyro' for row in seen),60)
        self.client.subscribe('gyro',250)
        self.native.advance(60); self.client.receive_stream()
        self.assertEqual(self.client.stream_frames,45)
        self.assertEqual(self.client.stream_lost,0)
        self.assertEqual(self.client.mutation_seq,before)
        self.client.subscribe('overview',0)
        self.native.advance(100); self.client.receive_stream()
        self.assertEqual(self.client.stream_frames,45)
        self.client.stream_sequence=65534
        for seq in (65535,0,0,2):
            list(self.client._frames(Frame(STREAM,35,seq,2000,42,bytes(18)).encode()))
        self.assertEqual((self.client.stream_duplicates,self.client.stream_lost),(1,1))

    def test_default_subscription_rate_is_50_hz(self):
        self.client.subscribe()
        self.assertEqual(self.client.stream_config,bytes([0,20]))

    def test_all_telemetry_groups_and_missing(self):
        for group in GROUPS:
            d=self.client.poll(group); self.assertEqual(d['group'],group)
            self.assertTrue(all(v is None or math.isfinite(v) for v in d['values'].values()))
        self.assertEqual(self.client.poll(34)['values']['az'],2048)
        self.assertEqual(self.client.poll(47)['values']['az_g'],1)
        self.assertIsNone(self.client.poll(37)['values']['pwm1_percent'])
        self.assertIsNone(self.client.poll(40)['values']['roll_target'])
        self.assertAlmostEqual(self.client.poll(35)['values']['height_m'],.04,delta=.005)
        self.assertIsNone(self.client.poll(48)['values']['stack_free_bytes'])
        self.assertIsNone(self.client.poll(48)['values']['rc_rx_gap_max_ms'])
        self.assertIsNone(self.client.poll(49)['values']['isr_interval_max_us'])

    def test_delayed_navigation_parameters_and_telemetry(self):
        self.assertEqual(self.client.parameter_count,87)
        self.assertEqual(len(self.client.parameter_catalog()),87)
        defaults={21:0,22:0,23:100,24:40}
        for id_,value in defaults.items(): self.assertEqual(self.client.read_parameter(id_),value)
        self.assertEqual(self.client.poll(51)['values']['delayed_enabled'],0)
        self.client.stage_parameter(21,1)
        self.assertEqual(self.client.poll(51)['values']['delayed_enabled'],0)
        self.client.command(Command.APPLY)
        self.native.advance(400)
        self.assertEqual(self.client.poll(51)['values']['delayed_enabled'],1)
        self.client.stage_parameter(21,0);self.client.command(Command.APPLY)
        self.assertEqual(self.client.poll(51)['values']['delayed_enabled'],0)

    def test_older_catalogue_negotiation_rejects_unsupported_ids_locally(self):
        original=self.client.query
        def legacy_hello(kind,payload=b''):
            response=original(kind,payload)
            if kind==HELLO:
                data=bytearray(response.payload);data[3]=83;data[6:8]=b'\0\0'
                return Frame(response.kind,response.type,response.sequence,response.time_ms,response.session,bytes(data))
            return response
        self.client.query=legacy_hello
        self.assertIsNotNone(self.client.firmware_version)
        self.assertEqual(self.client.hello()['parameters'],83)
        self.assertIsNone(self.client.firmware_version)
        self.assertEqual(len(self.client.parameter_catalog()),83)
        self.transport.writes.clear()
        for id_ in (21,22,23,24):
            with self.assertRaisesRegex(ValueError,'unsupported'): self.client.read_parameter(id_)
            with self.assertRaisesRegex(ValueError,'unsupported'): self.client.stage_parameter(id_,0)
        self.assertEqual(self.transport.writes,[])
        self.assertEqual(self.client.read_parameter(18),48)

    def test_recording_failure_cannot_prevent_stop_or_lose_reply(self):
        for direction in ('tx','rx'):
            with self.subTest(direction=direction):
                self.client.logger=None; self.client.recording_error=None
                self.client.command(Command.ARM)
                calls=[]
                def fail(kind,data):
                    calls.append(kind)
                    if kind==direction: raise OSError('disk full')
                self.client.logger=fail
                result=self.client.command(Command.STOP)
                self.assertEqual(result.payload[0],Result.OK)
                self.assertIsNone(self.client.pending)
                self.assertIn('disk full',self.client.recording_error)
                self.assertEqual(self.client.poll(32)['values']['run_state'],0)
                self.assertEqual(calls,['tx'] if direction=='tx' else ['tx','rx'])

    def test_reconnect_owns_new_transport_even_if_old_close_fails(self):
        class FailedClose:
            def close(self): raise OSError('removed device')
        self.client.transport=FailedClose()
        self.assertTrue(self.client.reconnect(self.transport)['owner'])
        self.assertIs(self.client.transport,self.transport)

    def test_staged_apply_discard_and_async_save(self):
        self.client.stage_parameter(1,1.25)
        self.assertAlmostEqual(self.client.read_parameter(1),.8)
        self.assertEqual(self.client.read_parameter(1,True),1.25)
        self.client.command(Command.DISCARD)
        self.assertAlmostEqual(self.client.read_parameter(1,True),.8)
        self.client.stage_parameter(1,1.25); self.client.command(Command.APPLY)
        self.assertEqual(self.client.read_parameter(1),1.25)
        self.assertEqual(self.client.poll(45)['values']['revision'],1)
        self.client.command(Command.SAVE)
        self.assertEqual(self.client.operation_status(),Result.QUEUED)
        with self.assertRaises(RuntimeError): self.client.stage_parameter(1,1)
        self.native.advance(40)
        self.assertEqual(self.client.operation_status(),Result.OK)
        self.native.lib.Sim_SetFaults(32); self.client.command(Command.SAVE); self.native.advance(40)
        with self.assertRaises(Rejected) as e: self.client.operation_status()
        self.assertEqual(e.exception.result,Result.IO_ERROR)

    def test_exact_retries_unknown_outcome_and_recovery(self):
        self.transport.drop=2; self.transport.writes=[]
        self.client.stage_parameter(1,1.1)
        self.assertEqual(len(self.transport.writes),3)
        self.assertEqual(len(set(self.transport.writes)),1)
        self.transport.drop=3
        with self.assertRaises(UncertainResult): self.client.command(Command.APPLY)
        self.assertIsNotNone(self.client.pending)
        with self.assertRaises(RuntimeError): self.client.command(Command.ARM)
        self.native.advance(1500) # replay must bypass original timestamp age
        self.client.retry_pending()
        self.assertEqual(self.client.poll(45)['values']['revision'],1) # apply only once
        self.assertIsNone(self.client.pending)

    def test_mutation_counter_independent_of_polling_and_wrap(self):
        self.client.mutation_seq=65534
        self.client.stage_parameter(1,1)
        self.client.query_seq=40000
        for _ in range(20): self.client.poll(32)
        self.client.stage_parameter(1,1.2)
        self.assertEqual(self.client.mutation_seq,0)
        self.assertAlmostEqual(self.client.read_parameter(1,True),1.2)

    def test_altitude_priority_requires_stop(self):
        self.client.command(Command.BARO_PRIMARY)
        self.assertEqual(self.client.poll(32)['values']['flags'] & 0xc00, 0xc00)
        self.client.command(Command.ARM)
        with self.assertRaises(Rejected):
            self.client.command(Command.LASER_PRIMARY)
        self.client.command(Command.STOP)
        self.client.command(Command.LASER_PRIMARY)
        self.assertEqual(self.client.poll(32)['values']['flags'] & 0xc00, 0x400)

    def test_mission_upload_readback_and_full_run(self):
        plan=Mission(waypoints=((.5,0,.3),(.5,.5,.3),(0,0,.3)),cruise_height=.3,dwell=.5,timeout=60)
        self.assertEqual(self.client.upload_mission(plan).canonical(),plan.canonical())
        self.client.command(Command.ARM); self.client.command(Command.START)
        states=set()
        for _ in range(600):
            self.native.advance(100)
            s=self.client.poll(32)['values']; states.add(MISSION_STATES[s['mission_state']])
            if s['mission_state']==5: break
        self.assertEqual(s['mission_state'],5,(s,self.native.truth(),states))
        self.assertEqual(s['completed'],3)
        self.assertEqual(s['mission_reason'],0)
        self.assertEqual(s['run_state'],0)
        self.assertTrue({'TAKEOFF','TRACK','DWELL','LAND','DONE'}<=states)
        self.assertLess(math.hypot(self.native.truth()['x_m'],self.native.truth()['y_m']),.18)

    def test_monitor_cannot_take_over_airborne(self):
        self.client.command(Command.ARM)
        observer=Client(self.transport,session=43,timeout=.002,clock=self.client.clock)
        reply=observer.hello()
        self.assertFalse(reply['owner'])
        self.assertEqual(reply['version'],1)
        self.assertRegex(reply['firmware_version'],r'^\d+\.\d+\.\d+$')
        self.assertEqual(reply['firmware_version'],self.client.firmware_version)
        self.assertTrue(reply['capabilities']&0x1000)
        self.assertEqual(observer.poll(32)['values']['run_state'],1)
        with self.assertRaises(RuntimeError): observer.command(Command.START)
        self.client.command(Command.STOP)
        self.assertTrue(observer.hello()['owner'])

    def test_queued_operation_survives_stop_flood_and_session_takeover(self):
        self.client.command(Command.SAVE); seq=self.client.async_sequence
        # Exercise firmware invariant directly, bypassing client serialization guard.
        for index in range(2,30):
            q=Frame(REQUEST,COMMAND,index,self.native.lib.Sim_Time(),42,bytes([Command.STOP]))
            self.native.write(q.encode()); self.assertEqual(Frame.decode(self.native.read(0)).payload[0],0)
        q=Frame(REQUEST,HELLO,100,self.native.lib.Sim_Time(),43)
        self.native.write(q.encode()); self.assertEqual(Frame.decode(self.native.read(0)).payload[0],Result.BUSY)
        self.native.advance(50)
        self.assertEqual(self.client.operation_status(),Result.OK)

    def test_invalid_configuration_and_failed_upload_preserve_active(self):
        self.client.stage_parameter(35,0)
        with self.assertRaises(Rejected): self.client.command(Command.APPLY)
        self.assertEqual(self.client.read_parameter(35),1)
        before=self.client.read_mission()
        with self.assertRaises(ValueError): self.client.upload_mission(Mission(waypoints=((0,0,.477),)))
        self.assertEqual(self.client.read_mission().canonical(),before.canonical())

    def test_external_observation_age_and_fault_recovery(self):
        self.client.external_position(0,0,.04,sample_ms=self.native.lib.Sim_Time())
        self.native.advance(200)
        with self.assertRaises(Rejected) as e: self.client.external_position(0,0,.04,sample_ms=self.native.lib.Sim_Time()-150)
        self.assertEqual(e.exception.result,Result.STALE)
        self.native.lib.Sim_SetFaults(6); self.native.advance(1500)
        self.assertFalse(self.client.poll(32)['values']['flags']&2)
        with self.assertRaises(Rejected): self.client.command(Command.ARM)

if __name__=='__main__': unittest.main()
