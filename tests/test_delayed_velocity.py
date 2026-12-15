import json
from pathlib import Path
import subprocess
import sys
import unittest
import numpy as np
from research.delayed_velocity import native,scenario


def transition(dt,size=4):
    # Independent dense continuous-time model, integrated using quadrature.
    a=np.zeros((size,size));a[0,1]=1;a[1,2]=-1
    if size==4:a[3,1]=1
    eye=np.eye(size)
    f=eye+a*dt+(a@a)*(dt*dt*.5)
    b=np.zeros(size);b[1]=1
    u=b*dt+(a@b)*(dt*dt*.5)
    diffusion=np.zeros((size,size));diffusion[1,1]=.002;diffusion[2,2]=.0001
    nodes,weights=np.polynomial.legendre.leggauss(5);q=np.zeros((size,size))
    for time,weight in zip((nodes+1)*dt*.5,weights*dt*.5):
        propagator=eye+a*time+(a@a)*(time*time*.5)
        q+=weight*(propagator@diffusion@propagator.T)
    return f,u,q


def predict(x,p,acceleration,dt):
    f,u,q=transition(dt,len(x));return f@x+u*acceleration,f@p@f.T+q


def observe(x,p,velocity,variance,duration,gate=5):
    h=np.array([0,0,0,1.]);noise=variance*duration*duration
    residual=velocity*duration-h@x;s=h@p@h+noise
    if residual*residual>gate*gate*s:return x,p,False
    gain=p@h/s;projection=np.eye(4)-np.outer(gain,h)
    return x+gain*residual,projection@p@projection.T+np.outer(gain,gain)*noise,True


class DelayedVelocityTests(unittest.TestCase):
    def test_rotated_ill_conditioned_covariances_and_gate_margins(self):
        # Dense double-precision congruence and quadrature Q; no expansion of
        # the firmware's factored scalar arithmetic. The gate margins stay
        # clear of float roundoff, while P spans five orders of magnitude.
        random=np.random.default_rng(270103)
        exe=Path('build/host')/('delayed_axis_native.exe' if sys.platform=='win32' else 'delayed_axis_native')
        accepted=0
        for trial in range(128):
            rotation,_=np.linalg.qr(random.normal(size=(3,3)))
            prior=(rotation@np.diag([1e-7,1e-4,.04])@rotation.T).astype(np.float32).astype(float)
            initial=random.uniform(-.1,.1,3).astype(np.float32).astype(float)
            dt=float(np.float32((2+trial%49)*.001));acc=float(np.float32(random.uniform(-2,2)))
            x=np.r_[initial,0.];p=np.zeros((4,4));p[:3,:3]=prior
            x,p=predict(x,p,acc,dt)
            variance=float(np.float32(.0001))
            sigma=np.sqrt(p[3,3]+variance*dt*dt)
            value=float(np.float32(x[3]/dt+(4.75 if trial%2==0 else 5.25)*sigma/dt))
            self.assertLess(abs(value),3)
            expected_mean,expected_cov,ok=observe(x,p,value,variance,dt)
            self.assertEqual(ok,trial%2==0);accepted+=ok
            payload='window\n'+' '.join(format(v,'.10g') for v in np.r_[initial,prior.ravel()])+f'\nP {acc:.10g} {dt:.10g}\nO {value:.10g} {variance:.10g} 5\n'
            run=subprocess.run([str(exe.resolve())],input=payload,text=True,capture_output=True,check=True)
            rows=np.array([[float(v) for v in line.split()] for line in run.stdout.splitlines()])
            self.assertEqual(len(rows),2);self.assertEqual(rows[0,0],1);self.assertEqual(bool(rows[1,0]),ok)
            for row,mean,cov in ((rows[0],x,p),(rows[1],expected_mean,expected_cov)):
                actual=np.r_[row[1:4],row[13]];actual_cov=np.zeros((4,4));actual_cov[:3,:3]=row[4:13].reshape(3,3)
                actual_cov[:3,3]=actual_cov[3,:3]=row[14:17];actual_cov[3,3]=row[17]
                np.testing.assert_allclose(actual,mean,atol=3e-6,rtol=2e-5)
                np.testing.assert_allclose(actual_cov,cov,atol=2e-7,rtol=4e-5)
                self.assertGreaterEqual(np.linalg.eigvalsh(actual_cov).min(),-1e-8)
        self.assertEqual(accepted,64)

    def test_augmented_window_against_independent_dense_joseph_filter(self):
        random=np.random.default_rng(103);initial=np.array([.4,.2,.03]);root=random.normal(size=(3,3))*.06
        covariance=root@root.T+np.diag([.01,.04,.09]);x=np.r_[initial,0.];p=np.zeros((4,4));p[:3,:3]=covariance
        commands=[];expected=[];duration=0;consumed=False
        for window in range(150):
            if window:
                commands.append('B');x[3]=0;p[3,:]=p[:,3]=0;duration=0;consumed=False
                expected.append((True,x.copy(),p.copy(),duration,consumed))
            for dt in (.003,.005,.012):
                acceleration=float(.3*np.sin(window*.1));commands.append(f'P {acceleration:.9g} {dt:.9g}')
                x,p=predict(x,p,acceleration,dt);duration+=dt
                expected.append((True,x.copy(),p.copy(),duration,consumed))
            measurement=float(x[3]/duration+random.normal(0,.015));gate=5
            if window%23==0:measurement=-2;gate=.1
            commands.append(f'O {measurement:.9g} .0004 {gate}')
            x,p,ok=observe(x,p,measurement,.0004,duration,gate);consumed=ok
            expected.append((ok,x.copy(),p.copy(),duration,consumed))
        exe=Path('build/host')/('delayed_axis_native.exe' if sys.platform=='win32' else 'delayed_axis_native')
        header='window\n'+' '.join(format(v,'.10g') for v in np.r_[initial,covariance.ravel()])+'\n'
        run=subprocess.run([str(exe.resolve())],input=header+'\n'.join(commands)+'\n',text=True,capture_output=True,check=True)
        rows=np.array([[float(v) for v in line.split()] for line in run.stdout.splitlines()]);self.assertEqual(len(rows),len(expected))
        for row,(ok,mean,cov,elapsed,used) in zip(rows,expected):
            self.assertEqual(bool(row[0]),ok);self.assertEqual(bool(row[19]),used)
            actual=np.r_[row[1:4],row[13]];actual_cov=np.zeros((4,4));actual_cov[:3,:3]=row[4:13].reshape(3,3)
            actual_cov[:3,3]=actual_cov[3,:3]=row[14:17];actual_cov[3,3]=row[17]
            np.testing.assert_allclose(actual,mean,atol=3e-6,rtol=2e-5)
            np.testing.assert_allclose(actual_cov,cov,atol=2e-7,rtol=4e-5)
            self.assertGreaterEqual(np.linalg.eigvalsh(actual_cov).min(),-1e-8)
            self.assertAlmostEqual(row[18],elapsed,places=7)

    def test_delayed_history_against_dense_time_ordered_reference(self):
        segments=[];ops=[];expected=[];anchor_x=np.zeros(3);anchor_p=np.diag([.01,.04,.09]);anchor_time=0
        current_x=anchor_x.copy();current_p=anchor_p.copy();next_end=24;observation=0
        def advance(x,p,start,end):
            for begin,finish,acceleration in segments:
                left,right=max(begin,start),min(finish,end)
                if right>left:x,p=predict(x,p,acceleration,(right-left)*.001)
            return x,p
        for now in range(8,2401,8):
            acceleration=.4*np.cos(now*.001*2)+.04;segments.append((now-8,now,acceleration));ops.append(('P',now,acceleration))
            current_x,current_p=predict(current_x,current_p,acceleration,.008);expected.append((current_x.copy(),current_p.copy()))
            if next_end+55<=now:
                width=(24,16,40)[observation%3];start=next_end-width
                x,p=advance(anchor_x.copy(),anchor_p.copy(),anchor_time,start)
                aug=np.r_[x,0.];cov=np.zeros((4,4));cov[:3,:3]=p
                aug,cov=advance(aug,cov,start,next_end)
                measurement=float(aug[3]/(width*.001)+.012*np.sin(observation))
                ops.append(('O',next_end,width,measurement,.0004,5))
                aug,cov,ok=observe(aug,cov,measurement,.0004,width*.001);self.assertTrue(ok)
                anchor_x,anchor_p,anchor_time=aug[:3].copy(),cov[:3,:3].copy(),next_end
                current_x,current_p=advance(anchor_x.copy(),anchor_p.copy(),anchor_time,now)
                expected.append((current_x.copy(),current_p.copy()))
                observation+=1;next_end+=(24,16,40)[observation%3]
        rows,report=native('delay',ops);self.assertTrue(rows[:,0].all());self.assertLessEqual(rows[:,7].max(),3)
        self.assertEqual(report['delayed_axis_bytes'],732)
        for row,(x,p) in zip(rows,expected):
            np.testing.assert_allclose(row[8:11],x,atol=1e-5,rtol=3e-5)
            np.testing.assert_allclose(row[11:].reshape(3,3),p,atol=2e-7,rtol=4e-5)

    def test_average_velocity_is_not_an_instantaneous_current_velocity(self):
        for delay,width in ((0,32),(72,32),(160,50)):
            report,_=scenario(delay,window_ms=width,seconds=8)
            candidate,point=report['metrics']['delay'],report['metrics']['point']
            self.assertLess(candidate['velocity_rmse_mps'],point['velocity_rmse_mps']*.55)
            self.assertLess(candidate['velocity_rmse_mps'],.025)
            self.assertGreaterEqual(candidate['covariance_min_eigenvalue'],-1e-8)
            self.assertEqual(candidate['rejected_observations'],0)

    def test_retirement_dropout_recovery_and_bounded_work(self):
        report,_=scenario(72,seconds=16,dropout=True);candidate=report['metrics']['delay']
        self.assertEqual(candidate['rejected_observations'],0);self.assertLessEqual(candidate['maximum_replay_steps'],3)
        self.assertLess(candidate['velocity_rmse_mps'],.03)
        self.assertAlmostEqual(candidate['final_bias'],.04,delta=.02)


if __name__=='__main__':unittest.main()
