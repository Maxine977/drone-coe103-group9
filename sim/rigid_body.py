"""Six-DOF NED/FRD rigid body with rotor-speed lag, quadratic thrust and drag.

Parameters in the example are hypothetical, not measurements of Group 9's drone.
No ground effect, battery electrical model, blade flapping, flexible frame or
contact-tip dynamics. A level support-plane constraint models takeoff/landing.
"""
from __future__ import annotations
from dataclasses import dataclass,asdict
import json
import math
from pathlib import Path
import numpy as np
from research.attitude_ekf import matrix,increment,multiply,from_euler,euler

G=9.80665
@dataclass
class Parameters:
    schema: str='g9.rigid_body.v1'
    provenance: str='hypothetical demonstration; not identified hardware'
    measurement_records: dict|None=None
    mass_kg: float=.055
    inertia_kg_m2: tuple=((.000025,0,0),(0,.000025,0),(0,0,.000045))
    rotor_positions_m: tuple=((.032,-.032,0),(.032,.032,0),(-.032,-.032,0),(-.032,.032,0))
    # FRD. Unknown mass centre assumed at the mounting centre, in the IMU plane.
    imu_position_m: tuple=(0.,.0033,0.)
    imu_to_flow_m: tuple=(-.018,-.0063,.012)
    imu_to_range_m: tuple=(-.018,.0006,.012)
    # Unit force directions in FRD, one per motor. Reaction torque opposes the axis.
    thrust_axes: tuple=((0.,0.,-1.),)*4
    reaction_signs: tuple=(1,-1,-1,1)
    thrust_coefficients: tuple=(1.4e-8,)*4 # N/(rad/s)^2
    torque_coefficients: tuple=(1.0e-10,)*4 # N m/(rad/s)^2
    maximum_speed_rad_s: tuple=(5200.,)*4
    motor_tau_s: tuple=(.025,)*4
    duty_deadband: tuple=(.03,)*4
    speed_exponent: float=1.
    nominal_voltage: float=3.9
    voltage_speed_exponent: float=1.
    linear_drag_kg_s: tuple=(.025,.025,.03)
    angular_drag_nms: tuple=(.00001,.00001,.000015)
    ground_clearance_m: float=.04
    flow_radians_per_count: float=.002131944
    flow_rotation_scale: float=1.52688705
    flow_delay_ms: int=48 # hypothesis matching the retained firmware default; not measured
    gyro_bias_rad_s: tuple=(0.,0.,0.)
    accel_bias_g: tuple=(0.,0.,0.)
    gyro_noise_rad_s: float=0.
    accel_noise_g: float=0.
    range_noise_m: float=0.
    baro_noise_m: float=0.
    magnetic_world: tuple=(50.,0.,20.)
    def validate(self):
        if self.schema!='g9.rigid_body.v1' or not isinstance(self.provenance,str) or not self.provenance.strip():raise ValueError('Model schema/provenance required')
        for key in ('mass_kg','speed_exponent','nominal_voltage','voltage_speed_exponent','ground_clearance_m','flow_radians_per_count'):
            v=getattr(self,key)
            if isinstance(v,bool) or not math.isfinite(v) or v<=0:raise ValueError(f'Invalid {key}')
        if not .001<=self.mass_kg<=20 or not .01<=self.ground_clearance_m<=.5:raise ValueError('Mass/clearance outside supported model domain')
        inertia=np.asarray(self.inertia_kg_m2,dtype=float)
        if inertia.shape!=(3,3) or not np.isfinite(inertia).all() or not np.allclose(inertia,inertia.T,atol=1e-12):raise ValueError('Inertia must be finite symmetric 3x3')
        eig=np.linalg.eigvalsh(inertia)
        if eig[0]<=0 or eig[-1]>eig[:2].sum()+1e-12:raise ValueError('Inertia must be positive and obey principal-moment triangle inequality')
        positions=np.asarray(self.rotor_positions_m,dtype=float)
        if positions.shape!=(4,3) or not np.isfinite(positions).all():raise ValueError('Four finite rotor positions required')
        for key in ('thrust_coefficients','torque_coefficients','maximum_speed_rad_s','motor_tau_s','duty_deadband'):
            v=np.asarray(getattr(self,key),dtype=float)
            if v.shape!=(4,) or not np.isfinite(v).all() or np.any(v<=0 if key!='duty_deadband' else (v<0)|(v>=.5)):raise ValueError(f'Invalid {key}')
        if np.min(self.motor_tau_s)<.001:raise ValueError('Motor time constants below 1ms unsupported')
        signs=np.asarray(self.reaction_signs)
        if signs.shape!=(4,) or not np.isin(signs,[-1,1]).all():raise ValueError('Four reaction signs required')
        axes=np.asarray(self.thrust_axes,dtype=float)
        if axes.shape!=(4,3) or not np.allclose(np.linalg.norm(axes,axis=1),1.,atol=1e-8,rtol=0) or np.any(axes[:,2]>=0):
            raise ValueError('Four upward unit thrust axes required')
        moments=np.cross(positions,axes)-axes*(signs*np.asarray(self.torque_coefficients)/self.thrust_coefficients)[:,None]
        allocation=np.vstack((-axes[:,2],moments.T))
        if np.linalg.matrix_rank(allocation)!=4:raise ValueError('Rotor layout cannot independently control thrust and three torques')
        for key in ('linear_drag_kg_s','angular_drag_nms','gyro_bias_rad_s','accel_bias_g','magnetic_world',
                    'imu_position_m','imu_to_flow_m','imu_to_range_m'):
            v=np.asarray(getattr(self,key),dtype=float)
            if v.shape!=(3,) or not np.isfinite(v).all() or ('drag' in key and np.any(v<0)):raise ValueError(f'Invalid {key}')
        for key in ('gyro_noise_rad_s','accel_noise_g','range_noise_m','baro_noise_m'):
            v=getattr(self,key)
            if not math.isfinite(v) or v<0:raise ValueError(f'Invalid {key}')
        if isinstance(self.flow_delay_ms,bool) or not isinstance(self.flow_delay_ms,int) or not 0<=self.flow_delay_ms<=80 or not math.isfinite(self.flow_rotation_scale):raise ValueError('Invalid flow delay/rotation scale')
        if self.measurement_records is not None and not isinstance(self.measurement_records,dict):raise ValueError('Measurement records must be an object')
        return self
    @classmethod
    def load(cls,path):return cls(**json.loads(Path(path).read_text(encoding='utf-8-sig'))).validate()
    def save(self,path):Path(path).write_text(json.dumps(asdict(self),ensure_ascii=False,indent=2),encoding='utf-8')

class RigidBody:
    def __init__(self,parameters=None,yaw=0.):
        self.p=(parameters or Parameters()).validate()
        self.position=np.array([0.,0.,-self.p.ground_clearance_m]);self.velocity=np.zeros(3)
        self.q=from_euler(0,0,yaw);self.omega=np.zeros(3);self.rotor_speed=np.zeros(4);self.acceleration=np.zeros(3)
        self.alpha=np.zeros(3)
        self.imu=np.asarray(self.p.imu_position_m)
        self.camera=self.imu+self.p.imu_to_flow_m
        self.ranger=self.imu+self.p.imu_to_range_m
        self.J=np.asarray(self.p.inertia_kg_m2);self.invJ=np.linalg.inv(self.J);self.positions=np.asarray(self.p.rotor_positions_m)
        self.kf=np.asarray(self.p.thrust_coefficients);self.km=np.asarray(self.p.torque_coefficients)*self.p.reaction_signs
        axes=np.asarray(self.p.thrust_axes)
        self.force_map=(axes*self.kf[:,None]).T
        self.torque_map=(np.cross(self.positions,axes)*self.kf[:,None]-axes*self.km[:,None]).T
        self.motor_tau=np.asarray(self.p.motor_tau_s);self.linear_drag=np.asarray(self.p.linear_drag_kg_s);self.angular_drag=np.asarray(self.p.angular_drag_nms)
        self.impacts=0;self.thrust=0.
    def rotor_target(self,pwm,voltage):
        pwm=np.asarray(pwm,dtype=float)
        if pwm.shape!=(4,) or not np.isfinite(pwm).all() or not math.isfinite(voltage) or voltage<0:raise ValueError('Invalid motor input')
        duty=np.clip((np.clip(pwm/100,0,1)-self.p.duty_deadband)/(1-np.asarray(self.p.duty_deadband)),0,1)
        return np.asarray(self.p.maximum_speed_rad_s)*duty**self.p.speed_exponent*(voltage/self.p.nominal_voltage)**self.p.voltage_speed_exponent
    def wrench(self,speeds):
        force,torque=self.body_wrench(speeds)
        return float(-force[2]),torque
    def body_wrench(self,speeds):
        squared=np.asarray(speeds)**2
        return self.force_map@squared,self.torque_map@squared
    def step(self,pwm,dt=.001,voltage=None,wind=(0,0,0),force=(0,0,0),torque=(0,0,0)):
        if not math.isfinite(dt) or not 0<dt<=.002:raise ValueError('Rigid-body integration requires 0<dt<=2ms')
        wind,force,torque=(np.asarray(x,dtype=float) for x in (wind,force,torque))
        if any(v.shape!=(3,) or not np.isfinite(v).all() for v in (wind,force,torque)):raise ValueError('Invalid disturbance')
        target=self.rotor_target(pwm,self.p.nominal_voltage if voltage is None else voltage)
        half=target+(self.rotor_speed-target)*np.exp(-.5*dt/self.motor_tau)
        self.rotor_speed=target+(self.rotor_speed-target)*np.exp(-dt/self.motor_tau)
        thrust,tau=self.body_wrench(half)
        self.thrust=float(-thrust[2])
        tau+=torque
        def angular(w):return self.invJ@(tau-np.cross(w,self.J@w)-self.angular_drag*w)
        middle=self.omega+.5*dt*angular(self.omega);next_omega=self.omega+dt*angular(middle)
        qmid=multiply(self.q,increment(middle*.5*dt));rotation=matrix(qmid)
        base=np.array([0.,0.,G])+(rotation@thrust+force)/self.p.mass_kg
        a0=base-self.linear_drag*(self.velocity-wind)/self.p.mass_kg
        acceleration=base-self.linear_drag*(self.velocity+.5*dt*a0-wind)/self.p.mass_kg
        old_velocity=self.velocity.copy();self.position+=self.velocity*dt+.5*acceleration*dt*dt;self.velocity+=acceleration*dt
        self.alpha=(next_omega-self.omega)/dt
        self.q=multiply(self.q,increment(middle*dt));self.q/=np.linalg.norm(self.q);self.omega=next_omega
        if self.position[2]>=-self.p.ground_clearance_m:
            if self.velocity[2]>.05:self.impacts+=1
            self.position[2]=-self.p.ground_clearance_m;self.velocity[2]=min(0.,self.velocity[2]);self.velocity[:2]*=math.exp(-40*dt)
            self.q=from_euler(0,0,float(euler(self.q)[2]));self.omega[:]=0;self.alpha[:]=0
        self.acceleration=(self.velocity-old_velocity)/dt
        if not np.isfinite(np.r_[self.position,self.velocity,self.q,self.omega]).all() or np.linalg.norm(self.omega)>200:raise ValueError('Model diverged; check parameters, timestep and controller')
    def down(self,rot=None):
        """Accelerometer at the IMU, in firmware units of negative specific force/g."""
        if rot is None:rot=matrix(self.q)
        extra=np.cross(self.alpha,self.imu)+np.cross(self.omega,np.cross(self.omega,self.imu))
        return rot[2]-(rot.T@self.acceleration+extra)/G

    def optics(self,rot=None):
        """Central ray above a flat floor. Return counts/s and ToF slant in m."""
        if rot is None:rot=matrix(self.q)
        vertical=rot[2]
        depth=-self.position[2]-vertical@self.camera
        height=-self.position[2]-vertical@self.ranger
        if vertical[2]<=0 or min(depth,height)<=0:
            return np.zeros(2),-1.
        # Transform full velocity including climb, then add motion about the CG.
        lens_velocity=rot.T@self.velocity+np.cross(self.omega,self.camera)
        rotation=np.array([-self.omega[1],self.omega[0]])*self.p.flow_rotation_scale
        rate=rotation-lens_velocity[:2]*vertical[2]/depth
        return rate/self.p.flow_radians_per_count,height/vertical[2]
    def mechanical_energy(self):
        return .5*self.p.mass_kg*(self.velocity@self.velocity)+.5*self.omega@self.J@self.omega-self.p.mass_kg*G*self.position[2]
