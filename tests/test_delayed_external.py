"""Independent dense reference for positions arriving before delayed velocity.

The oracle rebuilds the full known timeline, without a bounded anchor, ring
buffer, retirement algorithm or replay of the C++ estimator's internal state.
"""
from functools import lru_cache
from pathlib import Path
import subprocess
import sys
import unittest
import numpy as np
from tests.test_delayed_velocity import transition

@lru_cache(None)
def model(dt,size):return transition(dt,size)

def predict_dense(x,p,a,dt):
    f,u,q=model(dt,len(x));return f@x+u*a,f@p@f.T+q

def correct_dense(x,p,value,variance,component,gate=None):
    h=np.eye(len(x))[component];residual=value-h@x;s=h@p@h+variance
    if gate is not None and residual*residual>gate*gate*s:return x,p,False
    k=p@h/s;a=np.eye(len(x))-np.outer(k,h)
    return x+k*residual,a@p@a.T+np.outer(k,k)*variance,True

def native(mode,commands,initial='0 0 0'):
    exe=Path('build/host')/('delayed_axis_native.exe' if sys.platform=='win32' else 'delayed_axis_native')
    run=subprocess.run([str(exe.resolve())],input=mode+'\n'+initial+'\n'+'\n'.join(commands)+'\n',
                       text=True,capture_output=True,check=True)
    return np.array([[float(v) for v in line.split()] for line in run.stdout.splitlines()])

def rebuild(now,segments,positions,flows):
    x=np.zeros(3);p=np.diag([.01,.04,.09]);starts={v[0]:v for v in flows};ends={v[1]:v for v in flows}
    points={v[0]:v for v in positions};events={0,now,*starts,*ends,*points}
    events.update(v[1] for v in segments);events=sorted(t for t in events if t<=now)
    last=0;segment=0
    for time in events:
        if time>last:
            while segments[segment][1]<=last:segment+=1
            x,p=predict_dense(x,p,segments[segment][2],(time-last)/1000)
        if time in points:
            _,value,variance=points[time];x,p,_=correct_dense(x,p,value,variance,0)
        if time in ends:
            start,end,value,variance=ends[time];duration=(end-start)/1000
            x,p,_=correct_dense(x,p,value*duration,variance*duration*duration,3)
            x=x[:3].copy();p=p[:3,:3].copy()
        if time in starts:
            x=np.r_[x,0.];aug=np.zeros((4,4));aug[:3,:3]=p;p=aug
        last=time
    return x[:3],p[:3,:3]


class DelayedExternalTests(unittest.TestCase):
    def test_position_corrects_window_displacement_cross_covariance(self):
        rng=np.random.default_rng(20);x=np.array([.3,.2,.04,0.]);p=np.zeros((4,4));root=rng.normal(size=(3,3))*.08
        p[:3,:3]=root@root.T+np.diag([.01,.04,.09]);initial=np.r_[x[:3],p[:3,:3].ravel()]
        commands=[];expected=[];elapsed=0;consumed=False;displacement_corrections=[]
        for window in range(70):
            if window:
                commands.append('B');x[3]=0;p[3,:]=p[:,3]=0;elapsed=0;consumed=False
                expected.append((True,x.copy(),p.copy(),elapsed,consumed))
            for dt in (.003,.007,.022):
                acceleration=.3*np.cos(window*.1);commands.append(f'P {acceleration:.10g} {dt}')
                x,p=predict_dense(x,p,acceleration,dt);elapsed+=dt
                expected.append((True,x.copy(),p.copy(),elapsed,consumed))
                value=float(x[0]+rng.normal(0,.01));gate=5
                if window%11==0 and dt==.007:value+=2;gate=.2
                commands.append(f'E {value:.10g} .0025 {gate}')
                before=x[3];x,p,ok=correct_dense(x,p,value,.0025,0,gate)
                displacement_corrections.append(abs(x[3]-before));expected.append((ok,x.copy(),p.copy(),elapsed,consumed))
            velocity=float(x[3]/elapsed+.005*np.sin(window));commands.append(f'O {velocity:.10g} .001 5')
            x,p,ok=correct_dense(x,p,velocity*elapsed,.001*elapsed*elapsed,3,5);self.assertTrue(ok);consumed=True
            expected.append((True,x.copy(),p.copy(),elapsed,consumed))
            commands.append(f'E {x[0]:.10g} .0025 5');expected.append((False,x.copy(),p.copy(),elapsed,consumed))
        rows=native('window',commands,' '.join(format(v,'.10g') for v in initial))
        self.assertEqual(len(rows),len(expected));self.assertGreater(max(displacement_corrections),1e-5)
        for row,(ok,mean,cov,dt,used) in zip(rows,expected):
            self.assertEqual(bool(row[0]),ok);self.assertEqual(bool(row[19]),used)
            actual=np.r_[row[1:4],row[13]];matrix=np.zeros((4,4));matrix[:3,:3]=row[4:13].reshape(3,3)
            matrix[:3,3]=matrix[3,:3]=row[14:17];matrix[3,3]=row[17]
            np.testing.assert_allclose(actual,mean,atol=4e-6,rtol=3e-5)
            np.testing.assert_allclose(matrix,cov,atol=2e-7,rtol=5e-5)
            self.assertGreaterEqual(np.linalg.eigvalsh(matrix).min(),-1e-8)
            self.assertAlmostEqual(row[18],dt,places=7)

    def test_bounded_history_against_unbounded_time_ordered_oracle(self):
        segments=[];positions=[];flows=[];commands=[];expected=[]
        for now in range(8,1601,8):
            acceleration=.1+.02*np.cos(now*.003);segments.append((now-8,now,acceleration))
            commands.append(f'P {now} {acceleration:.10g}');expected.append(rebuild(now,segments,positions,flows))
            if now%40==8 and now>=48:
                sample=now-25;position=.05*(sample*.001)**2+.003*np.sin(sample*.005)
                positions.append((sample,position,.0025));commands.append(f'E {sample} {position:.10g} .0025 5')
                expected.append(rebuild(now,segments,positions,flows))
            if now>=80 and (now-56)%24==0 and not 600<=now<1100:
                end=now-56;start=end-24;velocity=.1*(start+end)*.0005+.003*np.sin(end*.006)
                flows.append((start,end,velocity,.001));commands.append(f'O {end} 24 {velocity:.10g} .001 5')
                expected.append(rebuild(now,segments,positions,flows))
        rows=native('external',commands);self.assertEqual(len(rows),len(expected));self.assertTrue(rows[:,0].all())
        self.assertEqual(int(rows[-1,20]),len(positions));self.assertEqual(rows[-1,21],0)
        self.assertLessEqual(rows[:,22].max(),8);self.assertLessEqual(rows[:,7].max(),11)
        for row,(mean,cov) in zip(rows,expected):
            np.testing.assert_allclose(row[8:11],mean,atol=8e-6,rtol=5e-5)
            np.testing.assert_allclose(row[11:20].reshape(3,3),cov,atol=3e-7,rtol=8e-5)
            self.assertGreaterEqual(np.linalg.eigvalsh(row[11:20].reshape(3,3)).min(),-1e-8)

    def test_batched_replay_all_boundaries_and_long_variable_acceleration(self):
        # Forty 20ms inputs: the longest retained duration. Eight off-grid
        # position cuts plus two optical boundaries exercise the full bound.
        for seed in range(12):
            rng=np.random.default_rng(seed);segments=[];positions=[];commands=[];expected=[]
            for now in range(20,801,20):
                a=float(rng.uniform(-5,5));segments.append((now-20,now,a))
                commands.append(f'P {now} {a:.10g}');expected.append(rebuild(now,segments,[],[]))
            for stamp in (703,717,729,741,753,767,779,793):
                value=float(rebuild(stamp,segments,positions,[])[0][0]+rng.normal(0,.002))
                positions.append((stamp,value,.0025));commands.append(f'E {stamp} {value:.10g} .0025 5')
                expected.append(rebuild(800,segments,positions,[]))
            flow=(747,797,.1,.0025)
            commands.append('O 797 50 .1 .0025 100');expected.append(rebuild(800,segments,positions,[flow]))
            rows=native('external',commands)
            self.assertTrue(rows[:,0].all());self.assertEqual(rows[-1,6],11)
            self.assertLessEqual(rows[:,7].max(),11)
            for row,(mean,cov) in zip(rows,expected):
                np.testing.assert_allclose(row[8:11],mean,atol=4e-6,rtol=5e-5)
                matrix=row[11:20].reshape(3,3)
                np.testing.assert_allclose(matrix,cov,atol=3e-7,rtol=8e-5)
                self.assertGreaterEqual(np.linalg.eigvalsh(matrix).min(),-1e-8)
            # No positions: 550ms before, 50ms in, 200ms after the window.
            # Covariance runs are long, live prediction limits remain 20ms.
            commands=commands[:40]+['O 600 50 .1 .0025 100']
            row=native('external',commands)[-1];mean,cov=rebuild(800,segments,[],[(550,600,.1,.0025)])
            self.assertEqual(row[0],1);self.assertEqual(row[6],3)
            np.testing.assert_allclose(row[8:11],mean,atol=4e-6,rtol=5e-5)
            np.testing.assert_allclose(row[11:20].reshape(3,3),cov,atol=3e-7,rtol=8e-5)

    def test_rejected_stale_future_and_full_history_leave_state_unchanged(self):
        commands=['P 8 0','E 8 .01 .001 5']
        for t in range(16,65,8):commands.extend([f'P {t} 0',f'E {t} .01 .001 5'])
        commands+=['P 72 0','E 72 .01 .001 5','E 73 .01 .001 5','E 64 .01 .001 5','E 63 .01 .001 5',
                   'O 64 32 0 .001 5','E 64 .01 .001 5','E 65 .01 .001 5']
        rows=native('external',commands)
        baseline=rows[16,8:20]
        for row in rows[17:21]:self.assertFalse(row[0]);np.testing.assert_array_equal(row[8:20],baseline)
        self.assertEqual(rows[21,0],1);self.assertEqual(rows[21,22],0)
        self.assertEqual(rows[22,0],0);self.assertEqual(rows[23,0],1)


if __name__=='__main__':unittest.main()
