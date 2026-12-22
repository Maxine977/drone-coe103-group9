"""Protocol-v1 telemetry schema. Names carry units; missing values stay None.

Group timestamps are acquisition/control sample times, not arrival times.
Raw signed sensor integers have no sentinel; -32768 is a valid raw sample.
"""
from __future__ import annotations
import struct
from dataclasses import dataclass
from .protocol import Frame, TELEMETRY, STREAM

@dataclass(frozen=True)
class Field:
    name: str
    fmt: str
    scale: float = 1
    missing: int | None = None

def i(name, scale=1): return Field(name, 'h', scale, -32768)
def u(name, scale=1): return Field(name, 'H', scale, 65535)
def raw(name, fmt): return Field(name, fmt)
def pos(name): return Field(name, 'i', 1000, -2147483648)
def loop(axes, input_scale, output_scale):
    return tuple(i(f'{a}_{k}', output_scale if k == 'output' else input_scale)
                 for a in axes for k in ('target', 'actual', 'output'))

# Order and scales must match firmware Telemetry.cpp, tested against native packer.
GROUPS = {
    32: ('status', tuple(raw(n, 'B') for n in ('run_state','fly_mode','mission_state','mission_reason','waypoint','completed')) +
         (raw('flags','H'),u('battery_v',1000),u('rc_age_ms'),u('imu_age_ms'),u('flow_age_ms'),u('range_age_ms'))),
    33: ('attitude', tuple(i(n,100) for n in ('roll_deg','pitch_deg','yaw_deg')) +
         tuple(i(n,10) for n in ('gx_dps','gy_dps','gz_dps')) +
         tuple(i(n,100) for n in ('roll_target_deg','pitch_target_deg','yaw_target_deg'))),
    34: ('raw_imu', tuple(raw(n,'h') for n in ('ax','ay','az','gx','gy','gz')) + (u('accel_weight',1000),u('imu_age_ms'),raw('flags','H'))),
    35: ('navigation', (pos('x_m'),pos('y_m'),i('height_m',1000),i('vx_mps',1000),i('vy_mps',1000),i('climb_mps',1000),u('position_sigma_m',1000))),
    36: ('target', (pos('x_m'),pos('y_m'),i('height_m',1000),i('forward_mps',1000),i('right_mps',1000),i('climb_mps',1000),i('yaw_deg',100))),
    37: ('motors', tuple(u(f'pwm{n}_percent',100) for n in range(1,5)) +
         tuple(i(n,100) for n in ('roll_output','pitch_output','yaw_output','height_output')) + (raw('saturation','H'),)),
    38: ('flow', (raw('dx','h'),raw('dy','h'),raw('squal','B'),raw('observation','B'),raw('motion','B'),raw('shutter','3s'),
                  u('range_m',1000),i('forward_mps',1000),i('right_mps',1000),u('flow_age_ms'))),
    39: ('timing', (u('isr_us'),u('isr_max_us'),raw('overruns','I'),raw('bus_errors','I'),u('serial_drops'),u('radio_errors'),u('queue_drops'))),
    40: ('rate_control', loop(('roll','pitch','yaw'),10,100)), # target/actual deg/s, output mixer percent
    41: ('velocity_control', loop(('forward','right','climb'),1000,100)), # m/s; outputs deg, deg, throttle percent
    42: ('magnetic', tuple(raw(n,'h') for n in ('mx','my','mz')) +
         tuple(i(n,100) for n in ('body_x','body_y','body_z')) + (u('reference_norm',100),i('declination_deg',100),raw('flags','H'))),
    43: ('barometer', (Field('pressure_pa','I',1,0xffffffff),i('temperature_c',100),i('baro_height_m',1000),
                       i('height_m',1000),i('climb_mps',1000),i('range_m',1000),u('baro_age_ms'),raw('flags','H'))),
    44: ('attitude_control', loop(('roll','pitch','yaw'),100,10)), # deg; output deg/s
    45: ('link', (raw('revision','I'),raw('rx_packets','I'),raw('tx_packets','I'),u('radio_errors'),u('serial_errors'),u('queue_drops'))),
    46: ('origin', (pos('x_m'),pos('y_m'),i('height_m',1000),i('yaw_deg',100),raw('mission_ms','I'),u('state_s',1000))),
    47: ('calibrated_imu', tuple(i(n,1000) for n in ('ax_g','ay_g','az_g')) +
         tuple(i(n,10) for n in ('gx_dps','gy_dps','gz_dps')) + (u('imu_age_ms'),u('accel_weight',1000),raw('flags','H'))),
    48: ('resources', tuple(Field(n,'I',1,0xffffffff) for n in ('rc_received','rc_rx_gap_max_ms','rc_apply_gap_max_ms')) +
         (u('stack_free_bytes'),u('stack_size_bytes'),raw('flags','H'))),
    50: ('sensor_health', (raw('ready_mask','B'),raw('seen_mask','B')) +
         tuple(u(f'{n}_raw_age_ms') for n in ('imu','range','flow','baro','mag')) +
         (u('flow_interval_ms'),u('imu_misses'),u('flow_resyncs'))),
    49: ('phases', tuple(u(f'phase_{n}_max_us') for n in range(8)) + (u('isr_interval_max_us'),)),
    52: ('position_control', tuple(i(n,1000) for n in ('x_m','y_m','height_m','target_x_m','target_y_m','target_height_m','forward_mps','right_mps','climb_mps'))),
    60: ('flight', tuple(raw(n, 'B') for n in
         ('schema','phase','selected_mode','effective_mode','cause','stop_code','transitions','control')) +
         (raw('phase_since_ms','I'),) + tuple(raw(n,'b') for n in ('lh','lv','rh','rv')) +
         (raw('collective_percent','B'),raw('mission_state','B'))),
    61: ('controller_gains', (raw('schema','B'),raw('active','B')) +
         (u('forward_kp',100000),u('forward_ki',100000),u('forward_kd',100000),u('forward_limit_deg',100),
          u('right_kp',100000),u('right_ki',100000),u('right_kd',100000),u('right_limit_deg',100))),
    59: ('zero_health', (i('roll_trim_deg',100), i('pitch_trim_deg',100),
                         raw('ax_offset','h'), raw('ay_offset','h'), raw('az_offset','h'), raw('gz_offset','h'),
                         raw('zero_count','H'), raw('zero_mode','B'), raw('zero_reason','B'), raw('zero_detail','h'))),
    58: ('flow_health', (raw('missing_input','I'), raw('invalid_window','I'), raw('bad_flow','I'),
                         raw('innovation_reject','I'), raw('gyro_prepared','H'))),
    51: ('navigation_health', (raw('delayed_enabled','B'),raw('horizontal_valid','B'),raw('flow_result','B'),raw('pending_flow','B'),
         u('window_end_age_ms'),raw('fused_flow','I'),raw('rejected_queue','I'),raw('accepted_external','I'))),
}
MISSION_STATES = ('IDLE','TAKEOFF','TRACK','DWELL','LAND','DONE','FAULT','RETURN','HOLD')

def decode(frame: Frame) -> dict:
    if frame.kind not in (TELEMETRY,STREAM) or frame.type not in GROUPS or len(frame.payload) != 18:
        raise ValueError('Unknown telemetry group or invalid length')
    if frame.type == 60 and frame.payload[0] != 1:
        raise ValueError('Unsupported flight status schema')
    if frame.type == 61 and frame.payload[0] != 1:
        raise ValueError('Unsupported controller gains schema')
    name, fields = GROUPS[frame.type]
    values, offset = {}, 0
    for field in fields:
        value, = struct.unpack_from('<'+field.fmt, frame.payload, offset)
        offset += struct.calcsize('<'+field.fmt)
        if isinstance(value, bytes): value = int.from_bytes(value,'little')
        values[field.name] = None if value == field.missing else value / field.scale if field.scale != 1 else value
    assert offset == 18
    return dict(group=frame.type, name=name, sample_ms=frame.time_ms, sequence=frame.sequence, values=values)

# Mode numbers are shared with FlightLink.cpp. Burst groups carry three
# consecutive measurements. The packet timestamp belongs to the first.
MODES=('overview','control','sensors','position','imu','rate','velocity','angle',
       'roll','pitch','yaw','accel','gyro')
RATES=(50,100,125,200,250)
SCOPE=('roll','pitch','yaw','accel','gyro')

def unpack(frame):
    if frame.kind!=STREAM or not 53<=frame.type<=57:
        return (decode(frame),)
    if len(frame.payload)!=18: raise ValueError('Invalid scope length')
    channel=SCOPE[frame.type-53]
    def point(j):
        raw=struct.unpack_from('<hhh',frame.payload,6*j)
        if frame.type>=56:
            values=dict(zip(('ax','ay','az') if frame.type==56 else ('gx','gy','gz'),raw))
        else:
            values={k:None if v==-32768 else v/scale for k,v,scale in
                    zip(('target','actual','output'),raw,(10,10,100))}
        return dict(group=frame.type,name='scope_'+channel,sample_ms=(frame.time_ms+2*j)&0xffffffff,
                    sequence=frame.sequence,values=values)
    return tuple(point(j) for j in range(3))
