"""Same-input replay of original C navigation/velocity phases and their C++ port.
Original arithmetic/units are retained, including unsafe stale-range reuse.
This host diagnostic never enables the old algorithm on the flight controller.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
INPUTS=('phase','mode','run_state','roll_deg','pitch_deg','ax_g','ay_g','az_g','gx_dps','gy_dps',
        'pressure_pa','range_mm','dx','dy','climb_target_cmps','forward_target_units','right_target_units','flags')
OUTPUTS=('height_cm','down_position_cm','down_velocity_cmps','down_acceleration_cmps2','down_bias_cmps2',
         'forward_velocity_units','right_velocity_units','forward_acceleration_units','right_acceleration_units',
         'forward_bias_units','right_bias_units','laser_height_cm','baro_height_cm','vertical_pid_output',
         'forward_pid_output','right_pid_output','pitch_target_deg','roll_target_deg','throttle',
         'forward_acceleration_cmps2','right_acceleration_cmps2','down_input_acceleration_cmps2','baro_offset_m')

def compare(t_ms, inputs):
    t=np.asarray(t_ms,dtype=float);data=np.asarray(inputs,dtype=float)
    if data.ndim!=2 or data.shape[1]!=18 or not 2<=len(data)<=200000 or t.shape!=(len(data),):
        raise ValueError('Expected 2..200000 scheduled phase rows')
    if not np.isfinite(data).all() or not np.isfinite(t).all() or np.any(t<0) or np.any(t!=np.floor(t)):
        raise ValueError('Finite inputs and nonnegative integer unwrapped millisecond timestamps required')
    if not np.all(np.diff(t)==4) or not np.all(t%8==data[:,0]) or not np.isin(data[:,0],[3,7]).all():
        raise ValueError('Consecutive original phases 3/7 at 4 ms spacing required; no interpolation across gaps')
    executable=ROOT/'build/host'/('navigation_reproduction_native.exe' if sys.platform=='win32' else 'navigation_reproduction_native')
    if not executable.is_file():raise RuntimeError('Build the CMake host targets first')
    manifest=ROOT/'build/host/inputs/factory/factory_navigation_body.json'
    extraction=json.loads(manifest.read_text(encoding='utf-8'))
    source=ROOT/'work/四轴飞行器程序-V1.0/User/main.c'
    if hashlib.sha256(source.read_bytes()).hexdigest()!=extraction['source_sha256']:
        raise RuntimeError('Original reference changed since extraction; rebuild host targets')
    text=''.join(' '.join(format(float(v),'.10g') for v in row)+'\n' for row in data)
    process=subprocess.run([str(executable)],input=text,text=True,capture_output=True,timeout=60)
    if process.returncode:raise ValueError(f'Native replay rejected input or arithmetic (exit {process.returncode})')
    output=np.array([[float(v) for v in line.split()] for line in process.stdout.splitlines()])
    if output.shape!=(len(data),46) or not np.isfinite(output).all():raise ValueError('Invalid native replay output')
    original,reproduced=output[:,:23],output[:,23:]
    errors=np.abs(original-reproduced)
    report=dict(schema='g9.navigation_reproduction.v1',samples=len(data),duration_s=float((t[-1]-t[0])/1000),
        hardware_tested=False,scope='Original Count=3/7 navigation and three velocity PIDs, supplied identical boundary inputs',
        exact_equal=bool(np.array_equal(original,reproduced)),within_tolerance=bool(np.all(errors<=1e-4+1e-6*np.abs(original))),
        absolute_tolerance=1e-4,relative_tolerance=1e-6,
        maximum_absolute_difference={name:float(errors[:,i].max()) for i,name in enumerate(OUTPUTS)},
        binary_sha256=hashlib.sha256(executable.read_bytes()).hexdigest(),extraction=extraction,
        limitations=['No original full-ISR/foreground equivalence claim','Original mixed units are deliberately retained',
                     'No improvement, physical accuracy or STM32 cost is inferred from reproduction agreement',
                     'C function-local filter states require a new native process for each recording'])
    return original,reproduced,report

def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args(argv)
    with args.input.open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
    t=[float(row['t_ms']) for row in rows];data=[[float(row[name]) for name in INPUTS] for row in rows]
    original,reproduced,report=compare(t,data)
    report['input_sha256']=hashlib.sha256(args.input.read_bytes()).hexdigest()
    paths=['research/navigation_reproduction.py','research/navigation_reproduction_native.cpp','research/factory_navigation.cpp',
           'research/factory_navigation.hpp','research/factory_navigation_reference.c','tools/extract_factory_navigation.py',
           'work/自主飞行程序/User/Core/Baseline.cpp','work/四轴飞行器程序-V1.0/User/IMU.h','work/四轴飞行器程序-V1.0/User/Utils.c','work/四轴飞行器程序-V1.0/User/PID.c']
    report['source_snapshot_sha256']={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in paths}
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/'report.json').write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2),encoding='utf-8')
    with (args.output/'states.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f);writer.writerow(['t_ms',*(prefix+'_'+name for prefix in ('original_c','faithful_cpp') for name in OUTPUTS)])
        for time,c,cpp in zip(t,original,reproduced):writer.writerow([time,*c,*cpp])
    print(args.output/'report.json');return 0 if report['within_tolerance'] else 1

if __name__=='__main__':raise SystemExit(main())
