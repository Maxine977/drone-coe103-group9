"""Host-only six-state multiplicative EKF candidate; not selected by board firmware.

Right-multiplicative body attitude error plus gyro bias, normalized gravity
observation with norm/innovation gating, Joseph update and injection reset.
No magnetic/position observations: absolute yaw is deliberately unobservable.
"""
import math
import numpy as np

def skew(v):
    x,y,z=v;return np.array([[0,-z,y],[z,0,-x],[-y,x,0.]])
def multiply(a,b):
    return np.r_[a[0]*b[0]-a[1:]@b[1:],a[0]*b[1:]+b[0]*a[1:]+np.cross(a[1:],b[1:])]
def increment(v):
    angle=np.linalg.norm(v)
    return np.r_[math.cos(angle/2),v*(math.sin(angle/2)/angle if angle>1e-9 else .5)]
def from_euler(roll,pitch,yaw):
    return multiply(multiply(increment(np.array([0.,0.,yaw])),increment(np.array([0.,pitch,0.]))),increment(np.array([roll,0.,0.])))
def matrix(q):
    w,x,y,z=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def euler(q):
    w,x,y,z=q
    return np.array([math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),math.asin(np.clip(2*(w*y-x*z),-1,1)),
                     math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))])

class AttitudeEkf:
    def __init__(self,down):
        x,y,z=down
        self.q=from_euler(math.atan2(y,z),math.atan2(-x,math.hypot(y,z)),0)
        self.bias=np.zeros(3);self.P=np.diag([.01,.01,.2,.0025,.0025,.0025])
        self.rejected=0;self.accepted=0;self.rejected_gyro=0
    def update(self,down,gyro,dt):
        down=np.asarray(down,dtype=float);gyro=np.asarray(gyro,dtype=float)
        if down.shape!=(3,) or gyro.shape!=(3,) or not 0<dt<=.02:
            raise ValueError('Invalid EKF gyro/step input')
        if not np.isfinite(gyro).all() or np.linalg.norm(gyro)>40:self.rejected_gyro+=1;return euler(self.q)
        omega=gyro-self.bias;self.q=multiply(self.q,increment(omega*dt));self.q/=np.linalg.norm(self.q)
        f=np.zeros((6,6));f[:3,:3]=-skew(omega);f[:3,3:]=-np.eye(3)
        transition=np.eye(6)+f*dt+.5*(f@f)*dt*dt
        self.P=transition@self.P@transition.T+np.diag([.006**2]*3+[.0003**2]*3)*dt
        norm=np.linalg.norm(down)
        if not np.isfinite(down).all() or abs(norm-1)>.2 or norm<.1:self.rejected+=1;return euler(self.q)
        expected=matrix(self.q).T@np.array([0.,0.,1.]);innovation=down/norm-expected
        h=np.zeros((3,6));h[:,:3]=skew(expected)
        noise=np.eye(3)*(.025**2+(abs(norm-1)*.5)**2)
        s=h@self.P@h.T+noise
        if innovation@np.linalg.solve(s,innovation)>11.345:self.rejected+=1;return euler(self.q)
        k=np.linalg.solve(s,h@self.P).T;correction=k@innovation
        self.q=multiply(self.q,increment(correction[:3]));self.q/=np.linalg.norm(self.q);self.bias+=correction[3:]
        residual=np.eye(6)-k@h;self.P=residual@self.P@residual.T+k@noise@k.T
        reset=np.eye(6);reset[:3,:3]-=.5*skew(correction[:3]);self.P=reset@self.P@reset.T
        self.P=(self.P+self.P.T)*.5;self.accepted+=1
        return euler(self.q)
