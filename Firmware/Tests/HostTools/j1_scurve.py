"""J1B14 S-curve planning, bench configuration and offline analysis. No GUI imports."""
import argparse
import json
import math
from pathlib import Path
import struct

SIGNS=(1,0,-1,0,-1,0,1)
def _plan(start,target,cruise,accel,jerk):
    if not all(math.isfinite(x) for x in (start,target,cruise,accel,jerk)) or cruise<=0 or accel<=0 or not 0<jerk<=1000:raise ValueError('Finite profile with positive V/A/J, jerk <=1000 required')
    D=abs(target-start)
    if not math.isfinite(D):raise ValueError('Nonfinite displacement')
    tj=accel/jerk if cruise>=accel*accel/jerk else math.sqrt(cruise/jerk)
    th=cruise/accel-tj if cruise>=accel*accel/jerk else 0.;tc=D/cruise-(2*tj+th);peak=cruise
    if D==0:dt=[0.]*7;peak=0.
    else:
        if tc<0:
            tc=0.
            if D<2*accel**3/jerk**2:tj=(D/(2*jerk))**(1/3);th=0.;peak=jerk*tj*tj
            else:
                tj=accel/jerk;peak=2*accel*D/(math.sqrt(accel*accel*tj*tj+4*accel*D)+accel*tj);th=peak/accel-tj
        if th<0 and th> -1e-12:th=0.
        dt=[tj,th,tj,tc,tj,th,tj]
    if any(not math.isfinite(t) or t<0 for t in dt) or sum(dt)>10:raise ValueError('Unsupported/nonfinite profile duration, maximum 10s')
    boundaries=[(0.,0.,0.)];q=v=a=0.
    for t,sign in zip(dt,SIGNS):
        j=sign*jerk;q,v,a=q+v*t+.5*a*t*t+j*t**3/6,v+a*t+.5*j*t*t,a+j*t
        boundaries.append((q,v,a))
    if abs(q-D)>max(1e-8,D*2e-6):raise ValueError('Displacement consistency failure')
    total=sum(dt)
    return dict(start=start,target=target,direction=-1 if target<start else 1,dt=dt,boundaries=boundaries,total_s=total,duration_ms=math.ceil(total*1000-1e-5),jerk=jerk,peak_v=peak,peak_a=jerk*tj if D else 0.)

def plan(start,target,cruise,accel,jerk):
    try:return _plan(start,target,cruise,accel,jerk)
    except (ArithmeticError,OverflowError) as exc:raise ValueError('Unsupported S-curve numerical range') from exc

def evaluate(p,elapsed_s):
    if not math.isfinite(elapsed_s) or elapsed_s<0:raise ValueError('Nonnegative finite elapsed time required')
    if elapsed_s>=p['total_s'] or p['start']==p['target']:return p['target'],0.,0.,0.,8
    offset=0.
    for i,d in enumerate(p['dt']):
        if elapsed_s<offset+d:
            tau=elapsed_s-offset;q,v,a=p['boundaries'][i];j=SIGNS[i]*p['jerk'];sgn=p['direction']
            return p['start']+sgn*(q+v*tau+.5*a*tau*tau+j*tau**3/6),sgn*(v+a*tau+.5*j*tau*tau),sgn*(a+j*tau),sgn*j,i+1
        offset+=d
    return p['target'],0.,0.,0.,8

def validate_config(a):
    if getattr(a,'model_feedforward',False) and a.position_kp!=3:raise ValueError('Model FF study fixes position Kp=3')
    from j1_trajectory import validate_config as common
    if a.cruise_velocity>a.velocity_limit or a.profile_accel>a.accel_limit:raise ValueError('Nominal cruise/acceleration exceeds configured reference limits')
    if not math.isfinite(a.accel_limit) or a.accel_limit<=0:raise ValueError("Invalid acceleration limit")
    p=plan(0,a.target_position,a.cruise_velocity,a.profile_accel,a.profile_jerk)
    # Reuse common safety/gain validation without imposing Quintic peak tests.
    import copy
    b=copy.copy(a);b.target_position=0;b.trajectory_duration_ms=1
    b.position_timeout_ms=10000
    common(b)
    if abs(a.target_position)>1 or abs(a.target_position)>=min(a.travel_limit,a.position_limit)*2*math.pi/7445:raise ValueError('Target exceeds magnitude or confirmed raw budgets')
    if not 1<=a.position_timeout_ms<=10000 or p['duration_ms']+math.ceil(1000*a.velocity_limit/a.accel_limit)>a.position_timeout_ms:raise ValueError('Timeout too short for planned S-curve and reference ramp-down')

def config_payload(a):
    w={'startup':1,'approach':2,'stop':3}[a.trajectory_trace_window] if a.trajectory_trace else 0
    return struct.pack('<fffffffIIIBfff',a.target_position,a.position_kp,a.velocity_limit,a.accel_limit,a.pwm_limit/100,a.position_tolerance,a.arrival_velocity,a.position_timeout_ms,a.travel_limit,a.position_limit,w,a.cruise_velocity,a.profile_accel,a.profile_jerk)

def config_dict(a):
    fields=('target_position','position_kp','velocity_limit','accel_limit','pwm_limit','position_tolerance','arrival_velocity','timeout_ms','travel_limit','position_limit','trace_window','cruise_velocity','profile_accel','profile_jerk')
    d=dict(zip(fields,struct.unpack('<fffffffIIIBfff',config_payload(a))));p=plan(0,d['target_position'],d['cruise_velocity'],d['profile_accel'],d['profile_jerk'])
    d.update(profile='s_curve_7',duration_ms=p['duration_ms'],phase_durations_s=p['dt'],nominal_total_s=p['total_s'],nominal_omega_peak=p['peak_v'],nominal_alpha_peak=p['peak_a'],kp=.18032,ki=2.47229);d.update(model_feedforward=bool(getattr(a,'model_feedforward',False)),model_K=6.741397,model_tau=.07293653,feedforward_reference='nominal analytic omega_d/alpha_d',reverse_pwm_inhibited=bool(getattr(a,'model_feedforward',False)));return d

def collect_plan_diagnostics(bench,token):
    data=bench.request(0x70,0xB4,token)
    if len(data)!=64:raise ValueError('Invalid S-curve diagnostics length')
    values=struct.unpack('<fffffffffffIIIq',data)
    if not all(math.isfinite(x) for x in values[:11]) or any(x<0 for x in values[:11]):raise ValueError('Invalid S-curve plan diagnostics')
    if abs(sum(values[:7])-values[7])>max(2e-6,values[7]*1e-6):raise ValueError('S-curve phase durations disagree with nominal total')
    return dict(phase_durations_s=list(values[:7]),nominal_total_s=values[7],nominal_jerk=values[8],nominal_peak_acceleration=values[9],nominal_peak_velocity=values[10],startup_flags=values[11],first_nonzero_pwm_ms=values[12] if values[11]&1 else None,first_encoder_count_ms=values[13] if values[11]&2 else None,first_encoder_count=values[14] if values[11]&2 else None)

def analyze(path):
    from j1_trajectory import analyze as common
    return common(path,scurve=True)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('csv',type=Path);analyze(p.parse_args().csv)
