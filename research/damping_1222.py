"""Reproduce the 081458Z log fit and the conditional small-signal comparison."""
from itertools import product
from pathlib import Path

import numpy as np

from .alt_1222 import samples
from .flight_1222 import decode


def fit(rows, start, end, axis):
    rate = 'gx_dps' if axis == 'roll' else 'gy_dps'
    data = samples(rows, 33, start, end, axis+'_deg', rate)
    t, angle, speed = data.T
    t = t - t[0]
    y = np.r_[angle, speed/7]

    def error(alpha, omega):
        pole = -alpha + 1j*omega
        x = np.exp(pole*t)
        v = pole*x
        design = np.vstack([np.c_[np.ones_like(t), x.real, x.imag],
                            np.c_[np.zeros_like(t), v.real, v.imag]/7])
        coef = np.linalg.lstsq(design, y, rcond=None)[0]
        return np.sum((y-design@coef)**2), alpha, omega

    residual, a, w = min(error(a, w) for a in np.arange(0, 5, .1) for w in np.arange(4, 11, .1))
    r2 = 1 - residual/np.sum((angle-angle.mean())**2 + (speed/7)**2)
    print(axis, start, end, 'alpha, omega, zeta, R2', np.round([a,w,a/np.hypot(a,w),r2], 4))


def inferred_plant(a, w):
    # A closed-loop pole gives two real constraints for B and tau once
    # drag, delay, sensor bandwidth and the 1.0.4 controller are assumed.
    p = -a + 1j*w
    control = (.04+.08/p)*(1+3/p) + .0016*p/(1+p/(40*np.pi))
    z = -control*np.exp(-.005*p)/(p+.4)
    gain = 1/(z.real-p.real*z.imag/w)
    return gain, 1000*gain*z.imag/w


def margins(gains):
    cases = list(product([330,450,650], [55,85,115], [2,6]))
    cases += list(product([1200,1420], [25,55,70], [2,6]))
    cases += [(212,128,4), (208,111,4), (195,59,4), (239,47,4)]
    b, tau, delay = np.array(cases).T[:, :, None]
    dt = .002
    s = 2j*np.pi*np.geomspace(.01,240,4000)
    z = np.exp(-s*dt)
    alpha = dt/(dt+1/(2*np.pi*20))
    diff = alpha*(1-z)/(dt*(1-(1-alpha)*z))
    plant = b*np.exp(-s*(delay*.001+.001))/((s+.4)*(1+s*tau*.001))
    kp, ki, kd, ka = gains[:4]
    loop = plant*((kp+ki*dt/(1-z))*(1+ka*np.exp(-s*.002)/s)+kd*diff)
    mag = abs(loop)
    i, j = np.where((mag[:, :-1]>=1) & (mag[:, 1:]<1))
    assert len(set(i)) == len(cases)
    frac = np.log(mag[i,j])/np.log(mag[i,j]/mag[i,j+1])
    phase = np.rad2deg(np.unwrap(np.angle(loop), axis=1))
    phase -= np.where(phase[:,0]>0,360,0)[:,None]
    pm = 180+phase[i,j]+frac*(phase[i,j+1]-phase[i,j])
    return pm.min(), np.max(1/abs(1+loop))


def response(gains, duration=1.2):
    dt=.002
    kp,ki,kd,ka,shaping,pre=np.array(gains).T[:,:,None]
    B,tau=np.array([[212,.128],[208,.111],[195,.059],[239,.047],[450,.085],[1350,.025]]).T
    x=np.zeros((len(gains),len(B)))
    w=integral=z=d=prev=t=cmd=x1=x2=x
    us=[x,x,x]
    angles=[]
    for i in range(1600):
        u=us[i%3]
        z=z+dt/tau*(u-z)
        w=w+dt*(B*z-.4*w)
        x=x+dt*w
        if i%2==0:
            cmd=cmd+pre*((i<duration/dt)-cmd)
            x1=x1+.024*(cmd-x1)
            x2=x2+.024*(x1-x2)
            a=cmd-shaping*(x1-x2)
            t=ka*(a-x)
        e=t-w
        d=d+.20085*((prev-w)/dt-d)
        prev=w
        integral=integral+dt*ki*e
        us[i%3]=kp*e+kd*d+integral
        angles.append(x)
    y=np.array(angles)
    j=int(duration/dt)
    return np.array([y[:j].max(0),y[j:].min(0),y[:j].mean(0),y[j+250:].std(0),y[j-1]])



if __name__ == '__main__':
    path = next(Path('build/recordings').glob('20261222T081458Z*.jsonl'))
    rows = decode(path)[1]
    for start,end,axis in [(113.6,115.9,'roll'), (107.9,109,'roll'), (120.2,121.9,'roll'),
                           (101.2,102.9,'pitch')]:
        fit(rows,start,end,axis)
    for pole in [(1.3,6), (1.6,5.9), (2.3,5), (3,5)]:
        print('conditional B, tau ms',np.round(inferred_plant(*pole),2))
    profiles = [(.04,.08,.0016,3,0,.05), (.055,.04,.0012,3,.2,.1)]
    for profile in profiles:
        print(profile, 'min phase margin, peak sensitivity', np.round(margins(profile),3))
    for duration in (.3,.7,1.2):
        peak,reverse,*_ = response(profiles,duration)
        print(duration,'worst reverse %',np.round(100*np.maximum(-reverse,0).max(axis=1),2))
    pos = samples(rows,35,42.5,65.9,'x_m','y_m')
    targets = samples(rows,41,42.5,65.9,'forward_target','right_target')
    print(len(targets),'max command',abs(targets[:,1:]).max(),'delta XY',pos[-1,1:]-pos[0,1:])
