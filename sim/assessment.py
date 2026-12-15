"""Revised proposal: action 6 + task 4 + precision 10; challenge mean / 2.

Coordinates MUST be an independent reference for formal assessments. Flight-state
labels only assign the current segment: they never prove arrival or completion.
The diagnostic mode also accepts simulator truth and legacy logs, clearly labelled.
"""
from __future__ import annotations
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from statistics import median

@dataclass(frozen=True)
class Conditions:
    nodes: tuple = ((5.,0.,.477),(5.,5.,.477),(0.,5.,.477),(0.,0.,.477))
    start: tuple = (0.,0.)
    dwell_s: float = 2.
    window_s: float = 1.
    arrival_xy_m: float = .4
    arrival_h_m: float = .15
    arrival_confirm_s: float = .5
    sample_period_s: float = .1
    max_gap_periods: float = 1.5
    max_reference_speed_mps: float = 2.
    reference_jump_allowance_m: float = .1
    path_full_m: float = .2
    xy_full_m: float = .4
    height_full_m: float = .15
    max_reference_uncertainty_m: float = .05

    def validate(self):
        if not 1<=len(self.nodes)<=16 or len(self.start)!=2: raise ValueError('Expected 1..16 nodes and a 2-D start')
        for key,value in asdict(self).items():
            if key not in ('nodes','start') and (isinstance(value,bool) or not math.isfinite(value) or value<=0): raise ValueError(f'Invalid condition: {key}')
        if self.window_s>self.dwell_s or self.sample_period_s>self.window_s/2: raise ValueError('Insufficient samples for dwell window')
        previous=self.start
        for p in self.nodes:
            if len(p)!=3 or not all(math.isfinite(v) for v in p) or p[2]<=0: raise ValueError('Invalid scoring node')
            if math.dist(p[:2],previous)<.001: raise ValueError('Zero-length segment')
            previous=p[:2]
        if math.dist(self.nodes[-1][:2],self.start)>1e-6: raise ValueError('Scored polygon must close at the start')

    @classmethod
    def from_dict(cls, value):
        value=dict(value)
        if 'nodes' in value:value['nodes']=tuple(tuple(p) for p in value['nodes'])
        if 'start' in value:value['start']=tuple(value['start'])
        result=cls(**value);result.validate();return result

def projection(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]; length=math.hypot(dx,dy)
    if length<=0:raise ValueError('Zero-length segment')
    fraction=min(1.,max(0.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(length*length)))
    return fraction*length,math.hypot(p[0]-a[0]-fraction*dx,p[1]-a[1]-fraction*dy)

def percentile95(values):
    if not values:raise ValueError('Empty percentile input')
    v=sorted(values);return v[math.ceil(.95*len(v))-1]

def ratio(error,threshold):
    if error is None:return 0.
    if not math.isfinite(error) or error<0 or not math.isfinite(threshold) or threshold<=0:raise ValueError('Invalid scoring error/threshold')
    return max(0.,1-math.log(max(1.,error/threshold))/math.log(8))

def covered_length(intervals):
    total=0.;end=-math.inf
    for lo,hi in sorted(intervals):
        total+=max(0.,hi-max(lo,end));end=max(end,hi)
    return total

def _reference_errors(reference,c):
    errors=[]
    if reference.get('kind')!='independent':errors.append('Reference is not independent measurement')
    for key in ('source','validation_record','time_alignment_record','firmware_sha256','parameters_sha256','input_csv_sha256','batch_id','attempt_id'):
        if not isinstance(reference.get(key),str) or not reference[key].strip():errors.append(f'Missing {key}')
    uncertainty=reference.get('uncertainty_m')
    if isinstance(uncertainty,bool) or not isinstance(uncertainty,(int,float)) or not math.isfinite(uncertainty) or not 0<=uncertainty<=c.max_reference_uncertainty_m:
        errors.append('Reference uncertainty exceeds the agreed limit or is missing')
    for key in ('firmware_sha256','parameters_sha256','input_csv_sha256'):
        value=reference.get(key,'')
        if not isinstance(value,str) or len(value)!=64 or any(ch not in '0123456789abcdef' for ch in value):errors.append(f'Invalid SHA256: {key}')
    if reference.get('source')==reference.get('control_position_source'):
        errors.append('Position used for control cannot also be its independent scoring reference')
    return errors

def evaluate(rows,conditions=None,*,reference=None,evidence=None,formal=False):
    c=conditions or Conditions();c.validate();reference=reference or {};evidence=evidence or {}
    rows=list(rows)
    if not rows:raise ValueError('No measurement rows')
    if formal:
        errors=_reference_errors(reference,c)
        if errors:raise ValueError('; '.join(errors))
    normalized=[];last_t=-math.inf;cutoff=None;cutoff_reason=None
    for index,r in enumerate(rows):
        if formal and ('autonomous' not in r or 'reference_valid' not in r):
            raise ValueError('Formal rows require explicit autonomous and reference_valid flags')
        t=float(r['t'])
        if not math.isfinite(t) or t<0 or t<=last_t:raise ValueError(f'Nonmonotonic/nonfinite timestamp at row {index}')
        if formal and last_t!=-math.inf:
            steps=(t-last_t)/c.sample_period_s
            if abs(steps-round(steps))>.02:raise ValueError('Reference samples must lie on the agreed equal-time grid; resample with declared method first')
        last_t=t
        auto=r.get('autonomous',True)
        valid=r.get('reference_valid',True)
        if not isinstance(auto,bool) or not isinstance(valid,bool):raise ValueError('autonomous/reference_valid must be booleans')
        if not auto and cutoff is None:cutoff=t;cutoff_reason=r.get('reason','manual takeover')
        if valid:
            xyz=tuple(float(r[k]) for k in ('x','y','z'))
            if not all(math.isfinite(v) for v in xyz):raise ValueError('Nonfinite reference position')
        else:xyz=(0.,0.,0.)
        wp=r['wp']
        if isinstance(wp,bool) or int(wp)!=wp:raise ValueError('Waypoint index must be an integer')
        normalized.append(dict(t=t,xyz=xyz,state=str(r['state']),wp=int(wp),valid=valid,auto=cutoff is None))
    n=len(c.nodes);gap=c.sample_period_s*c.max_gap_periods;intervals=[[] for _ in range(n)];errors=[]
    arrived=[False]*n;arrival_since=None;arrival_index=-1;phase=0;previous=None;run=[];completed=[None]*n;rejected=0
    def finish_run():
        if not run:return
        j=run[0]['wp']
        if completed[j] is not None or not arrived[j] or run[-1]['t']-run[0]['t']+1e-8<c.dwell_s:return
        win=[r for r in run if r['t']>run[-1]['t']-c.window_s+1e-8]
        if len(win)<2:return
        target=c.nodes[j];xy=[math.dist(r['xyz'][:2],target[:2]) for r in win];h=[abs(r['xyz'][2]-target[2]) for r in win]
        completed[j]=dict(n=len(win),xy_p95=percentile95(xy),xy_mean=sum(xy)/len(xy),xy_max=max(xy),
                          h_p95=percentile95(h),h_mean=sum(h)/len(h),h_max=max(h),window_start=win[0]['t'],window_end=win[-1]['t'])
    for r in normalized:
        if not r['auto']:finish_run();run=[];previous=None;break
        if not r['valid']:
            finish_run();run=[];previous=None;arrival_since=None;continue
        suspect=bool(previous and r['t']-previous['t']<=gap and math.dist(r['xyz'],previous['xyz'])>c.max_reference_speed_mps*(r['t']-previous['t'])+c.reference_jump_allowance_m)
        # A fast excursion can be a real control failure. Keep its error in the
        # score; do not silently censor it as a sensor outlier. Unresolved jumps
        # cannot establish covered distance between their endpoints.
        if suspect:rejected+=1
        j=r['wp']
        active=r['state'] in ('TRACK','DWELL') and 0<=j<n
        if active and j==phase+1 and arrived[phase]:phase=j
        active=active and j==phase
        if active:
            a=c.start if j==0 else c.nodes[j-1][:2];b=c.nodes[j][:2]
            progress,error=projection(r['xyz'],a,b)
            if r['state']=='TRACK':errors.append(error*error)
            if previous and not suspect and r['t']-previous['t']<=gap and previous['wp'] in (j,j-1):
                start,_=projection(previous['xyz'],a,b);intervals[j].append((min(start,progress),max(start,progress)))
            near=math.dist(r['xyz'][:2],b)<=c.arrival_xy_m and abs(r['xyz'][2]-c.nodes[j][2])<=c.arrival_h_m
            continuous=previous is not None and r['t']-previous['t']<=gap and arrival_index==j
            if near:
                if arrival_since is None or not continuous:arrival_since=r['t']
                arrival_index=j
                if r['t']-arrival_since+1e-8>=c.arrival_confirm_s:arrived[j]=True
            else:arrival_since=None
            in_dwell=near and r['state']=='DWELL'
        else:in_dwell=False;arrival_since=None
        if not in_dwell or (run and (run[-1]['wp']!=j or r['t']-run[-1]['t']>gap)):
            finish_run();run=[]
        if in_dwell:run.append(r)
        previous=r
    finish_run()
    nodes=[]
    for j,p in enumerate(c.nodes):
        nodes.append(dict(index=j+1,target=p[:2],height=p[2],arrived=arrived[j],valid=completed[j] is not None,**(completed[j] or {})))
    lengths=[math.dist((c.start if j==0 else c.nodes[j-1][:2]),p[:2]) for j,p in enumerate(c.nodes)]
    coverage=[min(lengths[j],covered_length(intervals[j])) for j in range(n)]
    valid=[v for v in nodes if v['valid']];cl=sum(coverage)/sum(lengths);cn=len(valid)/n
    ep=math.sqrt(sum(errors)/len(errors)) if errors else None
    ex=max(v['xy_p95'] for v in valid) if valid else None;eh=max(v['h_p95'] for v in valid) if valid else None
    sp,sx,sh=4*cl*ratio(ep,c.path_full_m),3*cn*ratio(ex,c.xy_full_m),3*cn*ratio(eh,c.height_full_m)
    last_auto=max((r['t'] for r in normalized if r['auto']),default=0)
    def judged(name):
        v=evidence.get(name,{})
        return isinstance(v,dict) and v.get('completed') is True and isinstance(v.get('time_s'),(int,float)) and \
            normalized[0]['t']<=v['time_s']<=last_auto and (cutoff is None or v['time_s']<cutoff) and isinstance(v.get('record'),str) and bool(v['record'].strip())
    action=sum(weight for name,weight in (('takeoff',2),('hover',1),('landing',2),('motor_stop',1)) if judged(name))
    returned=all(arrived) and judged('return')
    task=2*sum(arrived)/n+cn+int(returned)
    precision=sp+sx+sh;success=all(arrived) and len(valid)==n and returned and all(judged(k) for k in ('takeoff','hover','landing','motor_stop'))
    fingerprint=hashlib.sha256(json.dumps(dict(conditions=asdict(c),firmware=reference.get('firmware_sha256'),parameters=reference.get('parameters_sha256')),
        sort_keys=True,separators=(',',':')).encode()).hexdigest()
    return dict(schema='g9.assessment.v1',assessment='independent' if formal else 'diagnostic',reference=reference,
        conditions=asdict(c),fingerprint=fingerprint,e_path=ep,e_xy=ex,e_h=eh,nodes=nodes,c_l=cl,c_n=cn,
        covered_m=coverage,score_path=sp,score_xy=sx,score_h=sh,total=precision,precision_score=precision,
        action_score=action,task_score=task,flight_score=action+task+precision,complete=success,
        aborted=cutoff is not None,autonomy_cutoff_s=cutoff,abort_reason=cutoff_reason,reference_jump_warnings=rejected,
        evidence=evidence,reference_grid_s=c.sample_period_s)

def batch(attempts,*,challenge=False):
    """Exactly three evaluable attempts; control failures remain in the denominator.

    An excluded measurement failure requires a reason and does not disappear from
    the output. Extra evaluable attempts are rejected instead of choosing the best.
    """
    included=[];excluded=[]
    for item in attempts:
        if item.get('measurement_failure'):
            if not item.get('reason'):raise ValueError('Measurement failure requires a recorded reason')
            excluded.append(item);continue
        if item.get('assessment')!='independent':raise ValueError('Formal batch requires independent-reference attempts')
        parts=[item.get(k) for k in ('action_score','task_score','precision_score','flight_score')]
        if any(not isinstance(v,(float,int)) or not math.isfinite(v) or v<0 for v in parts) or \
           any(v>maximum+1e-8 for v,maximum in zip(parts,(6,4,10,20))) or abs(sum(parts[:3])-parts[3])>1e-8:
            raise ValueError('Inconsistent or out-of-range attempt scores')
        included.append(item)
    if len(included)!=3:raise ValueError('Exactly three evaluable attempts required; aborted flights count')
    if len({v['fingerprint'] for v in included})!=1 or len({v['reference']['batch_id'] for v in included})!=1:
        raise ValueError('Firmware, parameters, conditions and batch must match')
    ids=[v['reference'].get('attempt_id') for v in included]
    if any(not i for i in ids) or len(set(ids))!=3:raise ValueError('Three distinct attempt IDs required')
    if len({v['reference'].get('input_csv_sha256') for v in included})!=3:raise ValueError('The same input recording cannot count as multiple attempts')
    if challenge and any(not v['reference'].get('uploaded_plan_record') for v in included):
        raise ValueError('Challenge requires upload/readback evidence for every attempt')
    mean=sum(v['flight_score'] for v in included)/3
    return dict(schema='g9.batch.v1',attempts=included,excluded_measurement_failures=excluded,
                flight_mean=mean,challenge_score=mean/2 if challenge else None,success_rate=sum(v['complete'] for v in included)/3)

def load_csv(path):
    import csv
    def boolean(value):
        if value in ('1','true','True'):return True
        if value in ('0','false','False'):return False
        raise ValueError('Boolean CSV fields must be 0/1 or true/false')
    rows=[]
    with open(path,newline='',encoding='utf-8-sig') as file:
        for row in csv.DictReader(file):
            result=dict(t=float(row['t']),state=row['state'],wp=int(row['wp']))
            for key in ('autonomous','reference_valid'):
                if key in row:result[key]=boolean(row[key])
            for key in ('x','y','z'):result[key]=float(row[key]) if row[key] else None
            if row.get('reason'):result['reason']=row['reason']
            rows.append(result)
    return rows

def main(argv=None):
    import argparse
    from pathlib import Path
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='command',required=True)
    attempt=sub.add_parser('attempt',help='Assess one attempt from independent positions and separately reviewed action evidence')
    attempt.add_argument('csv',type=Path);attempt.add_argument('--conditions',type=Path,required=True)
    attempt.add_argument('--reference',type=Path);attempt.add_argument('--evidence',type=Path)
    attempt.add_argument('--diagnostic',action='store_true');attempt.add_argument('--output',type=Path,required=True)
    aggregate=sub.add_parser('batch',help='Aggregate three attempts, retaining aborted attempts and excluded measurement failures')
    aggregate.add_argument('attempts',type=Path,nargs='+');aggregate.add_argument('--challenge',action='store_true')
    aggregate.add_argument('--output',type=Path,required=True)
    args=parser.parse_args(argv)
    read=lambda p:json.loads(p.read_text(encoding='utf-8-sig')) if p else {}
    if args.command=='attempt':
        ref=read(args.reference);ref['input_csv_sha256']=hashlib.sha256(args.csv.read_bytes()).hexdigest()
        result=evaluate(load_csv(args.csv),Conditions.from_dict(read(args.conditions)),reference=ref,evidence=read(args.evidence),formal=not args.diagnostic)
    else:result=batch([read(p) for p in args.attempts],challenge=args.challenge)
    args.output.write_text(json.dumps(result,ensure_ascii=False,allow_nan=False,indent=2),encoding='utf-8')
    print(args.output)
    return 0

if __name__=='__main__':raise SystemExit(main())
