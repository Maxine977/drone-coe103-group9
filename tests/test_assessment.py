import copy
from dataclasses import replace
import math
import hashlib
import tempfile
import csv
import json
from pathlib import Path
import unittest
from sim.assessment import Conditions, evaluate, batch, ratio, percentile95

CONDITIONS=Conditions(nodes=((.5,0,.477),(.5,.5,.477),(0,0,.477)))
def reference(id_='one'):
    return dict(kind='independent',source='surveyed camera B',control_position_source='flow',uncertainty_m=.02,
                validation_record='reference-check.json',time_alignment_record='sync.json',firmware_sha256='a'*64,
                parameters_sha256='b'*64,input_csv_sha256=hashlib.sha256(id_.encode()).hexdigest(),batch_id='batch-1',attempt_id=id_,uploaded_plan_record='mission-readback.json')
def ideal(c=CONDITIONS):
    rows=[]
    def row(state,j,x,y,z):rows.append(dict(t=round(len(rows)*.1,8),state=state,wp=j,x=x,y=y,z=z,autonomous=True,reference_valid=True))
    row('TAKEOFF',0,0,0,.477);previous=c.start
    for j,p in enumerate(c.nodes):
        for k in range(26):
            f=k/25;row('TRACK',j,previous[0]+(p[0]-previous[0])*f,previous[1]+(p[1]-previous[1])*f,p[2])
        for _ in range(22):row('DWELL',j,*p)
        previous=p[:2]
    row('DONE',len(c.nodes),0,0,.04)
    return rows
def evidence(rows):
    return {name:dict(completed=True,time_s=rows[-1]['t'] if name in ('landing','motor_stop','return') else 0,record='video.mp4#frame')
            for name in ('takeoff','hover','landing','motor_stop','return')}

class AssessmentTests(unittest.TestCase):
    def test_path_rms_and_waypoint_tolerance(self):
        example=Path(__file__).resolve().parents[1]/'examples/assessment-conditions.json'
        for defaults in (Conditions(),Conditions.from_dict(json.loads(example.read_text(encoding='utf-8')))):
            c=replace(defaults,nodes=((.5,0,.477),(0,0,.477)))
            rows=ideal(c)
            for r in rows:
                if r['state']=='TRACK':r['y']=.10
                if r['state']=='DWELL':r['y']=.25
            result=evaluate(rows,c)
            self.assertAlmostEqual(result['precision_score'],10)
            self.assertAlmostEqual(result['e_xy'],.25)
            for r in rows:
                if r['state']=='TRACK':r['y']=.20
            self.assertAlmostEqual(evaluate(rows,c)['precision_score'],6+4*2/3)
            for r in rows:
                if r['state']=='DWELL':r['y']=.251
            self.assertEqual(evaluate(rows,c)['c_n'],0)

    def test_revised_twenty_point_polygon_and_batch(self):
        rows=ideal();results=[evaluate(rows,CONDITIONS,formal=True,reference=reference(str(i)),evidence=evidence(rows)) for i in range(3)]
        self.assertAlmostEqual(results[0]['precision_score'],10)
        self.assertEqual(results[0]['action_score'],6);self.assertEqual(results[0]['task_score'],4)
        self.assertTrue(results[0]['complete']);self.assertEqual(len(results[0]['nodes']),3)
        summary=batch(results,challenge=True)
        self.assertAlmostEqual(summary['flight_mean'],20);self.assertAlmostEqual(summary['challenge_score'],10)
        self.assertEqual(summary['success_rate'],1)
    def test_p95_and_continuous_ratio(self):
        self.assertEqual(percentile95(list(range(1,21))),19)
        for factor,expected in ((1,1),(2,2/3),(4,1/3),(8,0)):
            self.assertAlmostEqual(ratio(.2*factor,.2),expected)
        with self.assertRaises(ValueError):ratio(-1,.2)
    def test_manual_takeover_latches_and_aborted_attempt_stays(self):
        rows=ideal()
        for i in range(20,len(rows)):rows[i]['autonomous']=i!=20 # true again must NOT resume counting
        r=evaluate(rows,CONDITIONS,formal=True,reference=reference('aborted'),evidence=evidence(rows))
        self.assertTrue(r['aborted']);self.assertLess(r['precision_score'],4)
        self.assertAlmostEqual(r['task_score'],2/3);self.assertEqual(r['action_score'],3) # one arrival, no dwell; only pre-takeover actions
        good=ideal();a=evaluate(good,CONDITIONS,formal=True,reference=reference('2'),evidence=evidence(good))
        b=evaluate(good,CONDITIONS,formal=True,reference=reference('3'),evidence=evidence(good))
        summary=batch([r,a,b]);self.assertAlmostEqual(summary['flight_mean'],(r['flight_score']+40)/3)
        self.assertEqual(summary['success_rate'],2/3)
    def test_dwell_must_be_contiguous_and_in_tolerance(self):
        rows=ideal()
        dwell=[r for r in rows if r['state']=='DWELL' and r['wp']==0]
        dwell[10]['x']+=.6
        result=evaluate(rows,CONDITIONS)
        self.assertFalse(result['nodes'][0]['valid']);self.assertEqual(result['c_n'],2/3)
        # Same endpoints with a hole cannot prove two seconds of continuous dwell.
        rows=ideal();rows=[r for r in rows if not (r['wp']==0 and r['state']=='DWELL' and 3.3<=r['t']<=4.1)]
        self.assertFalse(evaluate(rows,CONDITIONS)['nodes'][0]['valid'])
    def test_missing_segment_and_index_jump_do_not_create_progress(self):
        rows=[r for r in ideal() if r['wp']!=0]
        result=evaluate(rows,CONDITIONS)
        self.assertEqual(result['c_l'],0);self.assertEqual(result['c_n'],0);self.assertEqual(result['task_score'],0)
        rows=ideal();rows=[r for r in rows if not(r['wp']==0 and r['state']=='TRACK' and 1<r['t']<2)]
        self.assertLess(evaluate(rows,CONDITIONS)['c_l'],1)
    def test_repeat_travel_not_double_counted_and_bad_excursion_not_hidden(self):
        rows=ideal();base=evaluate(rows,CONDITIONS)
        rows[4]['y']=3
        bad=evaluate(rows,CONDITIONS)
        self.assertGreater(bad['e_path'],base['e_path']);self.assertGreater(bad['reference_jump_warnings'],0)
        self.assertLessEqual(bad['c_l'],1)
    def test_formal_reference_provenance_and_time_grid_required(self):
        rows=ideal()
        with self.assertRaisesRegex(ValueError,'independent'):evaluate(rows,CONDITIONS,formal=True)
        ref=reference();ref['control_position_source']=ref['source']
        with self.assertRaisesRegex(ValueError,'control'):evaluate(rows,CONDITIONS,reference=ref,formal=True)
        ref=reference();ref['uncertainty_m']=.2
        with self.assertRaisesRegex(ValueError,'uncertainty'):evaluate(rows,CONDITIONS,reference=ref,formal=True)
        rows[1]['t']+=.03
        with self.assertRaisesRegex(ValueError,'grid'):evaluate(rows,CONDITIONS,reference=reference(),formal=True)
        rows[1]['t']=rows[0]['t']
        with self.assertRaisesRegex(ValueError,'timestamp'):evaluate(rows,CONDITIONS)
    def test_no_state_label_is_action_evidence(self):
        r=evaluate(ideal(),CONDITIONS)
        self.assertEqual(r['action_score'],0);self.assertEqual(r['task_score'],3)
        self.assertFalse(r['complete']);self.assertEqual(r['assessment'],'diagnostic')
    def test_batch_rejects_cherry_picking_mixed_conditions_and_missing_upload(self):
        rows=ideal();attempts=[evaluate(rows,CONDITIONS,reference=reference(str(i)),formal=True) for i in range(3)]
        with self.assertRaises(ValueError):batch(attempts[:2])
        with self.assertRaises(ValueError):batch(attempts+attempts[:1])
        bad=copy.deepcopy(attempts);bad[1]['fingerprint']='different'
        with self.assertRaises(ValueError):batch(bad)
        bad=copy.deepcopy(attempts);bad[1]['reference'].pop('uploaded_plan_record')
        with self.assertRaises(ValueError):batch(bad,challenge=True)
        summary=batch([dict(measurement_failure=True,reason='Camera storage failed',attempt_id='failed'),*attempts])
        self.assertEqual(len(summary['excluded_measurement_failures']),1)
    def test_cli_csv_manifest_and_input_hash(self):
        from sim.assessment import main
        from dataclasses import asdict
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder);rows=ideal()
            with (p/'flight.csv').open('w',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
            (p/'conditions.json').write_text(json.dumps(asdict(CONDITIONS)))
            (p/'reference.json').write_text(json.dumps(reference()))
            (p/'evidence.json').write_text(json.dumps(evidence(rows)))
            args=['attempt',str(p/'flight.csv'),'--conditions',str(p/'conditions.json'),'--reference',str(p/'reference.json'),
                  '--evidence',str(p/'evidence.json'),'--output',str(p/'result.json')]
            self.assertEqual(main(args),0)
            result=json.loads((p/'result.json').read_text())
            self.assertAlmostEqual(result['flight_score'],20)
            self.assertEqual(result['reference']['input_csv_sha256'],hashlib.sha256((p/'flight.csv').read_bytes()).hexdigest())

if __name__=='__main__':unittest.main()
