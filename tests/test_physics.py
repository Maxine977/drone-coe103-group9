import csv
from dataclasses import replace
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import numpy as np
from sim.rigid_body import Parameters,RigidBody,G,from_euler,euler
from research.model_validation import REFERENCE,validate

ROOT=Path(__file__).resolve().parents[1]
class PhysicsTests(unittest.TestCase):
    def test_alt_takeoff_with_pressure_step_and_blind_range(self):
        # Use a separate board instance per process. The first real range
        # depends on rotor thrust, so a controller stuck at 30% cannot pass.
        script = """
import sys
import numpy as np
from dataclasses import replace
from sim.physics import Board, Sensors
from sim.rigid_body import Parameters, RigidBody

wash, stick, worker, bias, voltage = map(float, sys.argv[1:])

class LaunchBoard(Board):
    def step(self, now, values, missing):
        if values[6] < .080:
            values[6] = 0.
        if now > 1020 and values[6] < .14:
            values[7] += wash
        return super().step(now, values, missing)

model = replace(Parameters(), accel_bias_g=(0., 0., bias))
plant = RigidBody(model)
board = LaunchBoard()
board.configure(5, .477, patch={21:int(worker)})
sensors = Sensors(model, 9)
pwm = np.zeros(4)
blind = fixed = False
for ms in range(1, 3201):
    plant.step(pwm, .001, voltage)
    if ms % 100 == 0:
        board.lib.Board_Remote(int(stick) if 1000 <= ms < 2500 else 0, 0, 0, int(ms == 800))
    out = sensors.step(board, plant, ms, voltage)
    pwm = out[4:8]
    if ms < 1000:
        continue
    lift = -plant.position[2] - model.ground_clearance_m
    assert out[0] == 2 and board.lib.Board_Mode() == 1 and not out[37], (ms, out)
    if not out[31]:
        assert not fixed and out[29] <= 80, (ms, out)
        blind = True
    elif blind:
        assert lift >= .05 and board.input[6] >= .080, (ms, lift, out)
        fixed = True
    assert lift < .5
assert blind and fixed and lift > .05 and out[31], (lift, out)
"""
        for case in [(28, 55, 0, 0, 3.55), (30, 76, 1, 0, 3.55), (40, 75, 0, -.02, 3.55)]:
            with self.subTest(case=case):
                subprocess.run([sys.executable, '-X', 'utf8', '-c', script, *map(str, case)],
                               cwd=ROOT, check=True, timeout=30)

    def test_laser_handover_after_slow_pos_and_automatic_launch(self):
        script = """
from sim.physics import Board, Sensors
from sim.rigid_body import Parameters, RigidBody
import numpy as np
import sys

auto, worker, disturbance = map(int, sys.argv[1:])
class Start(Board):
    def step(self, t, v, missing):
        # Short vertical vibration with zero net impulse before liftoff.
        if disturbance == 2 and 1030 <= t < 1094:
            v[2] += .65 if t < 1062 else -.65
        if v[6] < .080:
            v[6] = .018
        if t > 1120 and v[6] < .14:
            v[7] += 32
        return super().step(t, v, missing)

plant = RigidBody(Parameters())
board = Start()
board.configure(5, 1. if auto else .477, patch={21:worker, 4:.15 if disturbance == 2 else .4})
sensors = Sensors(plant.p, 9)
pwm = np.zeros(4)
lost = fixed = False
peak = 0
for ms in range(1, 4801):
    # A lost RC frame and 2 ms of jitter on the next frame during blind climb.
    tick = ms % 100 == 0
    if disturbance == 1 and 1100 < ms <= 1302:
        tick = ms == 1302
    if tick:
        lv = min(100, 14+((ms-1000)//100)*13) if not auto and 1000 <= ms < 2400 else 0
        board.lib.Board_Remote(lv, 0, 0, 4 if ms == 700 else int(ms == 800))
    plant.step(pwm, .001, 3.55)
    out = sensors.step(board, plant, ms, 3.55)
    if ms == 1000 and auto:
        assert board.lib.Board_Command(2) == 0
    pwm = out[4:8]
    if ms < 1010:
        continue
    assert out[0] == 2 and board.lib.Board_Mode() == 2, (ms, out)
    assert out[37] == auto and out[10] >= -.1, (ms, out)
    if not out[31]:
        assert not fixed and out[29] <= (100 if auto else 80) and not any(out[20:22]), (ms, out)
        lost = True
    elif lost and not fixed:
        assert board.input[6] >= .08, (ms, out)
        if auto:
            target = .15 if disturbance == 2 else .4
            assert target-.05 < out[22] <= target+.00001 and -plant.position[2] >= .08, (ms, out)
            # A vibration before motor loading must not cancel boost.
            if disturbance != 2:
                assert ms < 2000, (ms, out)
        fixed = True
    if auto:
        assert np.linalg.norm(out[20:23]) <= .40001, (ms,out)
        if out[1] == 1:
            assert out[29] <= 100, (ms, out)
            peak = max(peak, out[29])
        if fixed and out[10] >= .15:
            assert out[29] <= 90, (ms,out)
assert lost and fixed, out
if auto:
    assert 90 < peak <= 100, peak
if disturbance == 2:
    assert .4 < -plant.position[2] < .65, out
else:
    assert (.65 < -plant.position[2] < 1.1 if auto else .12 < -plant.position[2] < .55), out
"""
        for auto, worker, disturbance in [(0, 0, 0), (1, 0, 0), (1, 1, 0), (1, 0, 1), (1, 1, 2)]:
            with self.subTest(auto=auto, worker=worker, disturbance=disturbance):
                subprocess.run([sys.executable, '-X', 'utf8', '-c', script, str(auto), str(worker), str(disturbance)],
                               cwd=ROOT, check=True, timeout=30)

    def test_launch_with_diagonal_load(self):
        # A sloped pad and opposite payload offsets exercise both signs.
        # Measure the plant directly, including before optical lock.
        script = """
from dataclasses import replace
import sys
import numpy as np
from sim.physics import Board, Sensors
from sim.rigid_body import Parameters, RigidBody, from_euler

class Pad(Board):
    def step(self, t, values, missing):
        if values[6] < .08:
            values[6] = .018
        if t > 1100 and values[6] < .14:
            values[7] += 32
        return super().step(t, values, missing)

p = Parameters()
slow = int(sys.argv[2])
if slow:
    p = replace(p, inertia_kg_m2=3*np.array(p.inertia_kg_m2), motor_tau_s=(.085,)*4)
offset = int(sys.argv[1]) * (.002 if slow else .004) * np.array([-1., 1., 0.])
p = replace(p, rotor_positions_m=np.asarray(p.rotor_positions_m)-offset,
            imu_position_m=np.asarray(p.imu_position_m)-offset)
plant, board, sensors = RigidBody(p), Pad(), Sensors(p, 9)
board.configure(5, 1., width=3.5, patch={21:0})
pwm = np.zeros(4)
drift = speed = 0.
for t in range(1, 3201):
    if t % 100 == 0:
        board.lib.Board_Remote(0, 0, 0, 4 if t == 700 else int(t == 800))
    plant.step(pwm, .001, 3.55)
    if -plant.position[2] <= p.ground_clearance_m:
        plant.q = from_euler(.016, -.025, 0.)
    out = sensors.step(board, plant, t, 3.55)
    if t == 1000:
        assert board.lib.Board_Command(2) == 0
    pwm = out[4:8]
    if t > 1000:
        drift = max(drift, np.linalg.norm(plant.position[:2]))
        speed = max(speed, np.linalg.norm(plant.velocity[:2]))
assert out[37] and -plant.position[2] > .4, out
assert drift < 1., drift
assert speed < .6, speed
"""
        for sign, slow in ((-1, 0), (1, 0), (-1, 1), (1, 1)):
            with self.subTest(sign=sign, slow=slow):
                subprocess.run([sys.executable, '-X', 'utf8', '-c', script, str(sign), str(slow)],
                               cwd=ROOT, check=True, timeout=30)

    def test_physical_validation_and_wrench_signs(self):
        p=Parameters();body=RigidBody(p)
        base=np.ones(4)*2000
        thrust,tau=body.wrench(base);self.assertGreater(thrust,0);np.testing.assert_allclose(tau,0,atol=1e-12)
        for axis,signs in enumerate(((1,-1,1,-1),(1,1,-1,-1),(1,-1,-1,1))):
            _,torque=body.wrench(base+np.array(signs)*100);self.assertGreater(torque[axis],0)
            np.testing.assert_allclose(np.delete(torque,axis),0,atol=1e-12)
        for kwargs in ({'mass_kg':0},{'inertia_kg_m2':((1,0,0),(0,1,0),(0,0,4))},
                       {'rotor_positions_m':((0,0,0),)*4},{'motor_tau_s':(0,)*4},{'reaction_signs':(1,1,1,1)}):
            with self.assertRaises(ValueError):replace(p,**kwargs).validate()
    def test_rotor_axis_and_offset_torques(self):
        from research.offset_study import model
        equal=np.full(4,3000.)
        thrust,moment=RigidBody(model('tilt')).body_wrench(equal)
        self.assertAlmostEqual(thrust[1]/-thrust[2],math.tan(math.radians(1)))
        np.testing.assert_allclose(moment,0,atol=1e-12)
        thrust,moment=RigidBody(model('cg')).body_wrench(equal)
        self.assertAlmostEqual(moment[0],-.001*thrust[2])
        for axis in [(0.,0.,1.),(0.,1.,-1.)]:
            with self.assertRaises(ValueError):
                replace(Parameters(),thrust_axes=(axis,)*4).validate()

    def test_hover_freefall_motor_lag_and_voltage(self):
        p=replace(Parameters(),linear_drag_kg_s=(0,0,0),angular_drag_nms=(0,0,0));body=RigidBody(p);body.position[2]=-2
        for _ in range(100):body.step([0]*4)
        self.assertAlmostEqual(body.position[2],-2+.5*G*.1**2,places=8);np.testing.assert_allclose(body.down(),0,atol=1e-10)
        body=RigidBody(p);body.position[2]=-2
        speed=math.sqrt(p.mass_kg*G/(4*p.thrust_coefficients[0]));body.rotor_speed[:]=speed
        duty=100*(p.duty_deadband[0]+(1-p.duty_deadband[0])*speed/p.maximum_speed_rad_s[0])
        for _ in range(200):body.step([duty]*4)
        self.assertAlmostEqual(body.position[2],-2,places=8);np.testing.assert_allclose(body.down(),[0,0,1],atol=1e-10)
        body=RigidBody(p);target=body.rotor_target([50]*4,p.nominal_voltage)
        for _ in range(25):body.step([50]*4)
        np.testing.assert_allclose(body.rotor_speed,target*(1-math.exp(-1)),rtol=1e-10)
        np.testing.assert_allclose(body.rotor_target([50]*4,p.nominal_voltage/2),target/2,rtol=1e-12)
    def test_small_angle_acceleration_and_convergence(self):
        p=replace(Parameters(),linear_drag_kg_s=(0,0,0),angular_drag_nms=(0,0,0))
        def evolve(dt,roll,pitch):
            b=RigidBody(p);b.position[2]=-10;b.q=from_euler(roll,pitch,0);b.omega=np.array([.2,-.3,.1])
            speed=math.sqrt(p.mass_kg*G/(4*p.thrust_coefficients[0]));b.rotor_speed[:]=speed
            duty=100*(p.duty_deadband[0]+(1-p.duty_deadband[0])*speed/p.maximum_speed_rad_s[0])
            for _ in range(round(.1/dt)):b.step([duty]*4,dt)
            return b
        a=evolve(.001,.03,-.03);b=evolve(.0005,.03,-.03)
        self.assertGreater(a.velocity[0],0);self.assertGreater(a.velocity[1],0)
        np.testing.assert_allclose(a.position,b.position,atol=1e-6);np.testing.assert_allclose(a.q,b.q,atol=1e-7)
    def test_free_rigid_body_energy_and_quaternion_norm(self):
        p=replace(Parameters(),linear_drag_kg_s=(0,0,0),angular_drag_nms=(0,0,0))
        b=RigidBody(p);b.position[2]=-20;b.omega=np.array([1.,2.,.3]);b.velocity=np.array([.5,-.2,0.])
        energy=b.mechanical_energy()
        for _ in range(500):b.step([0]*4)
        self.assertAlmostEqual(np.linalg.norm(b.q),1,places=12)
        self.assertAlmostEqual(b.mechanical_energy(),energy,places=8)
    def test_reference_prediction_does_not_assimilate_later_truth(self):
        p=Parameters();b=RigidBody(p);b.position[2]=-2
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);src=root/'measured.csv';meta=root/'reference.json'
            meta.write_text(json.dumps({k:'synthetic fixture' for k in ('source','time_alignment_record','reference_validation_record','initial_state_record')}))
            with src.open('w',newline='') as f:
                w=csv.writer(f);w.writerow(['t','pwm1','pwm2','pwm3','pwm4','voltage',*REFERENCE])
                for i in range(101):
                    state=[*b.position[:2],-b.position[2],*b.velocity[:2],-b.velocity[2],*np.degrees(euler(b.q)),*b.omega]
                    if i>0:state[0]+=.1 # Deliberate reference offset must remain an error.
                    w.writerow([i*.002,0,0,0,0,p.nominal_voltage,*state]);b.step([0]*4);b.step([0]*4)
            report=validate(p,src,[0]*4,meta,root/'result')
            self.assertAlmostEqual(report['field_errors']['x']['rmse'],.1,places=8)
            self.assertLess(report['field_errors']['height']['maximum'],1e-5)
    def _run(self,root,name,*args):
        out=root/name
        subprocess.run([sys.executable,'-X','utf8','-m','sim.physics','--model','examples/rigid-body-hypothetical.json',
                        '--output',str(out),*args],cwd=ROOT,check=True,capture_output=True,timeout=100)
        return json.loads((out/'report.json').read_text(encoding='utf-8'))
    def test_default_five_by_three_and_half_metre_course(self):
        with tempfile.TemporaryDirectory() as td:
            result=self._run(Path(td),'default-course','--seconds','4')
            self.assertEqual(result['scenario']['side'],5.)
            self.assertEqual(result['scenario']['width'],3.5)

    def test_actual_main_route_with_conservative_defaults_and_candidate(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            original=self._run(root,'original','--seconds','50','--side','.3')
            self.assertTrue(original['mission_done']);self.assertEqual(original['completed_nodes'],4)
            self.assertLess(original['final_return_error_m'],.15)
            candidate=self._run(root,'candidate','--seconds','50','--side','.3','--parameter-patch','examples/physics-controller-candidate.json')
            self.assertTrue(candidate['mission_done']);self.assertEqual(candidate['completed_nodes'],4)
            self.assertLess(candidate['final_return_error_m'],.15);self.assertGreater(candidate['maximum_tilt_deg'],.1)
            self.assertAlmostEqual(candidate['final_truth'][2],.04,places=5)
    def _check_flow_loss_on_first_leg(self, invalid):
        # This leg points forward in the launch frame, also for a 90-degree
        # initial world heading. A positive pitch should arrest forward motion.
        hold = []
        for row in invalid:
            self.assertIn(row['state'], ('HOLD', 'LAND'))
            self.assertEqual(row['vertical_valid'], '1')
            self.assertEqual(float(row['command_forward']), 0)
            self.assertEqual(float(row['command_right']), 0)
            roll = float(row['roll_target_deg'])
            pitch = float(row['pitch_target_deg'])
            if row['state'] == 'LAND':
                self.assertEqual(roll, 0)
                self.assertEqual(pitch, 0)
            else:
                # Braking follows the measured vector. Tiny lateral velocity
                # in the rotated run gives a sub-telemetry-unit roll command.
                self.assertLess(abs(roll), .01)
                self.assertLessEqual(abs(pitch), 15)
                self.assertGreater(float(row['est_vx']), 0)
                hold.append(pitch)
        self.assertGreater(len(hold), 2)
        self.assertLessEqual(max(abs(b-a) for a,b in zip(hold,hold[1:])), .48001)
        self.assertGreater(hold[-1], 0)
        self.assertLess(hold[-1], max(hold))
        self.assertLess(sum(hold) * -.008, 0)
        self.assertEqual(invalid[-1]['state'], 'LAND')

    def test_actual_main_flow_loss_disables_horizontal_feedback(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            # Inject on the real first leg, well before waypoint dwell.
            # Near-floor height drift can delay DONE after all motors stop.
            # Keep the original deadline for zero PWM and observe the state separately.
            result=self._run(root,'flow-loss','--seconds','23','--side','5','--fault','flow','--fault-at','9.5',
                             '--parameter-patch','examples/physics-controller-candidate.json')
            self.assertFalse(result['mission_done']);self.assertEqual(result['completed_nodes'],0)
            self.assertIn('HOLD',result['visited_states']);self.assertIn('LAND',result['visited_states'])
            self.assertIsNotNone(result['board_stop_s'])
            with (root/'flow-loss/trajectory.csv').open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
            self.assertLess(max(float(r['t']) for r in rows
                                if any(float(r['pwm'+str(i)]) for i in range(1,5))),18)
            self.assertTrue(any(r['state']=='TRACK' and float(r['t'])<9.5 for r in rows))
            invalid=[r for r in rows if float(r['t'])>9.5 and r['horizontal_valid']=='0' and r['run_state']=='2']
            self.assertGreater(len(invalid),100)
            self._check_flow_loss_on_first_leg(invalid)
            # With no horizontal feedback it can drift while descending. The
            # model must not turn a controlled stop into a precision success.
            self.assertGreater(result['final_return_error_m'],.15)

    def test_delayed_actual_main_flow_loss_at_rotated_initial_heading(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);patch=root/'delayed.json'
            patch.write_text(json.dumps({'21':1,'22':48,'23':100}),encoding='utf-8')
            result=self._run(root,'delayed-loss','--seconds','18','--side','5','--fault','flow','--fault-at','9.5',
                             '--yaw-deg','90','--seed','17','--parameter-patch',str(patch))
            self.assertFalse(result['mission_done']);self.assertFalse(result['model_is_measured'])
            self.assertIn('HOLD',result['visited_states']);self.assertIn('LAND',result['visited_states'])
            self.assertIsNotNone(result['board_stop_s'])
            with (root/'delayed-loss/trajectory.csv').open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
            healthy=[r for r in rows if 5<float(r['t'])<9.5 and r['horizontal_valid']=='1']
            self.assertTrue(any(r['state']=='TRACK' and float(r['t'])<9.5 for r in rows))
            invalid=[r for r in rows if float(r['t'])>9.5 and r['horizontal_valid']=='0' and r['run_state']=='2']
            self.assertGreater(len(healthy),100);self.assertGreater(len(invalid),80)
            self._check_flow_loss_on_first_leg(invalid)

    def test_external_reference_options_reject_ambiguous_timing(self):
        from sim.reference_link import ReferenceOptions
        for patch in ({'jitter_ms':41},{'period_ms':0},{'sigma_m':float('nan')},
                      {'drop_start_s':2},{'drop_seconds':1},{'outlier_at_s':float('inf')}):
            with self.assertRaises(ValueError):ReferenceOptions(**patch).validate()
        self.assertEqual(ReferenceOptions(latency_ms=0).validate().latency_ms,0)

    def test_actual_main_external_wire_jitter_outlier_and_source_dropout(self):
        from groundstation.protocol import Frame,EXTERNAL_POSITION
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);patch=root/'delayed.json'
            patch.write_text(json.dumps({'21':1,'22':48,'23':100}),encoding='utf-8')
            result=self._run(root,'reference','--seconds','14','--side','.3','--yaw-deg','90',
                '--parameter-patch',str(patch),'--external-position','--external-latency-ms','40',
                '--external-jitter-ms','12','--external-drop-start','8','--external-drop-seconds','2','--external-outlier-at','6')
            ref=result['external_reference'];self.assertFalse(ref['source_is_measured'])
            self.assertGreater(ref['accepted'],200);self.assertEqual(ref['source_dropped'],50)
            self.assertEqual(ref['outliers'],1);self.assertEqual(ref['rejected'],{'DENIED':1})
            self.assertEqual(ref['queue_dropped'],0);self.assertEqual(ref['reply_timeouts'],0)
            self.assertLessEqual(ref['service_age_max_ms'],59);self.assertGreaterEqual(ref['service_age_min_ms'],28)
            evidence=[json.loads(l) for l in (root/'reference/external-wire.jsonl').read_text().splitlines()]
            outcomes=[r for r in evidence if r.get('event')=='external_result']
            self.assertEqual(sum(r['result']=='OK' for r in outcomes),ref['accepted'])
            self.assertEqual([r['result'] for r in outcomes if r['outlier']],['DENIED'])
            for row in evidence:
                if row.get('direction')=='tx' and row.get('observation'):
                    q=Frame.decode(bytes.fromhex(row['hex']));self.assertEqual(q.type,EXTERNAL_POSITION)
                    self.assertEqual(q.time_ms,row['observation']['sample_ms'])
                    self.assertGreaterEqual(row['tick_ms'],row['observation']['release_ms'])
            with (root/'reference/trajectory.csv').open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
            during=[r for r in rows if 8<float(r['t'])<10]
            self.assertTrue(all(r['horizontal_valid']=='1' for r in during))
            self.assertGreater(ref['last_navigation']['values']['accepted_external'],200)

    def test_actual_main_stale_external_samples_are_never_retimestamped(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);patch=root/'delayed.json'
            patch.write_text(json.dumps({'21':1,'22':48,'23':100}),encoding='utf-8')
            result=self._run(root,'stale','--seconds','5','--side','.3','--parameter-patch',str(patch),
                             '--external-position','--external-latency-ms','150')
            ref=result['external_reference'];self.assertEqual(ref['accepted'],0)
            self.assertGreater(ref['rejected']['STALE'],80);self.assertEqual(ref['reply_timeouts'],0)
            self.assertGreaterEqual(ref['service_age_min_ms'],150)
            self.assertEqual(ref['last_navigation']['values']['accepted_external'],0)

    def test_actual_main_sensor_failure_stops_route(self):
        with tempfile.TemporaryDirectory() as td:
            result=self._run(Path(td),'imu-failure','--seconds','12','--side','.3','--fault','imu','--fault-at','8')
            self.assertFalse(result['mission_done']);self.assertLess(result['board_stop_s'],8.025)
            self.assertEqual(result['completed_nodes'],0)

if __name__=='__main__':unittest.main()
