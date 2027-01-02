"""J1B12 position cascade config and encoder-relative offline analysis."""
import argparse
import csv
import json
import math
from pathlib import Path
import struct

def validate_config(a):
    if not all(math.isfinite(x) for x in (a.target_position,a.position_kp,a.velocity_limit,a.position_tolerance,a.arrival_velocity,a.kp,a.ki,a.accel_limit,a.pwm_limit,a.min_moving_velocity,a.braking_distance)):raise ValueError('Position configuration must be finite')
    if abs(a.target_position)>1 or not .1<=a.position_kp<=4:raise ValueError('Position magnitude <=1 rad; position-kp 0.1..4')
    if not .2<=a.min_moving_velocity<=a.velocity_limit<=.6 or not .1<=a.accel_limit<=2 or not 0<a.pwm_limit<=15:raise ValueError('Minimum velocity >=0.2, maximum <=0.6; accel .1..2; PWM cap <=15 percent')
    if not .012<=a.braking_distance<=.1:raise ValueError('Braking distance anchor .012.. .1 rad')
    if a.target_position and abs(a.target_position)<=a.braking_distance+2*math.pi/7445:raise ValueError('Nonzero target too short for braking policy')
    if not .001<=a.position_tolerance<=.01 or not 0<a.arrival_velocity<=.05:raise ValueError('Tolerance .001.. .01 rad; arrival velocity >0 and <=.05 rad/s')
    if not 1<=a.position_timeout_ms<=10000:raise ValueError('Position movement timeout 1..10000 ms')
    if abs(a.target_position)>=min(a.travel_limit,a.position_limit)*2*math.pi/7445:raise ValueError('Target lies outside configured raw travel/position budget; select confirmed safe limits')
    if not math.isclose(a.kp,.18032,rel_tol=1e-8) or not math.isclose(a.ki,2.47229,rel_tol=1e-8):raise ValueError('Position bench fixes inner PI Kp=.18032 Ki=2.47229')
    if not math.isclose(a.kalman_sa,.1,rel_tol=1e-9) or not math.isclose(a.kalman_r,5.93538762e-8,rel_tol=1e-9) or a.kalman_trace:raise ValueError('Position bench fixes Kalman Sa/R; use --position-trace')

def config_payload(a):
    window={'startup':1,'approach':2,'stop':3}[a.position_trace_window] if a.position_trace else 0
    return struct.pack('<fffffffIIIB',a.target_position,a.position_kp,a.velocity_limit,a.accel_limit,a.pwm_limit/100,a.position_tolerance,a.arrival_velocity,a.position_timeout_ms,a.travel_limit,a.position_limit,window)+struct.pack('<ff',a.min_moving_velocity,a.braking_distance)

def config_dict(a):
    values=struct.unpack('<fffffffIIIBff',config_payload(a))
    result=dict(zip(('target_position','position_kp','velocity_limit','accel_limit','pwm_limit','position_tolerance','arrival_velocity','timeout_ms','travel_limit','position_limit','trace_window','min_moving_velocity','braking_distance'),values))
    result.update(kp=.18032,ki=2.47229);return result

def collect_fault_trace(bench, token, path):
    """Motor is already fault-disabled. MCU remains authoritative for dump safety."""
    import time
    from j1_smoke import console_stop
    from j1_kalman import dump_trace,TraceCancelled
    typed=[];deadline=time.monotonic()+1.2
    print('[POSITION] Fault-disabled; waiting before requesting diagnostic trace. No restart.',flush=True)
    try:
        while time.monotonic()<deadline:
            bench.heartbeat();bench.read()
            if console_stop(typed):bench.stop();raise TraceCancelled('Diagnostic trace cancelled by STOP')
    except (Exception,KeyboardInterrupt) as exc:
        from j1_kalman import POSITION_TRACE_FIELDS
        path.with_suffix('.trace.csv').write_text(','.join(POSITION_TRACE_FIELDS)+'\n',encoding='utf-8')
        path.with_suffix('.trace.json').write_text(json.dumps(dict(complete=False,received=0,phase='fault_wait_cancelled',error=type(exc).__name__)),encoding='utf-8')
        raise
    try:
        dump_trace(bench,token,path,velocity=True,position=True)
        return True
    except Exception as exc:
        print(f'[TRACE] Diagnostic trace unavailable: {exc}',flush=True)
        return False


def analyze(path,trace_path=None):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from j1_kalman import load_csv,elapsed,RAD,stats
    rows=load_csv(path)
    if not rows or 'theta_target' not in rows[0]:raise ValueError('Requires J1B11 position CSV')
    session=json.loads(path.with_suffix('.position.session.json').read_text(encoding='utf-8'));c=session['controller']
    col=lambda k:np.array([r[k] for r in rows])
    t=elapsed(rows);state=col('state').astype(int);status=col('estimator_status').astype(int);flags=col('control_flags').astype(int)
    valid=(status&3)==3;theta=col('theta_hat');omega=col('omega_hat');theta[~valid]=np.nan;omega[~valid]=np.nan
    raw=col('relative_position_counts')*RAD;target=float(c['target_position']);error=target-theta;raw_error=target-raw
    moving=np.isin(state,(22,25));good=moving&valid;settle=np.flatnonzero(state==23);done=np.flatnonzero(state==24);mi=np.flatnonzero(moving)
    terminal=np.flatnonzero(np.isin(state,(6,7,24)));final=int(terminal[0]) if len(terminal) else len(rows)-1
    final_error=float(raw_error[final]);direction=1 if target>=0 else -1
    ratio=lambda mask:float(np.mean(mask[moving])) if np.any(moving) else None
    enters=np.flatnonzero((moving|(state==23))&valid&(np.abs(error)<=c['position_tolerance'])&(np.abs(raw_error)<=c['position_tolerance']))
    start=float(t[mi[0]]) if len(mi) else None
    transient=(moving|(state==23)|(np.arange(len(rows))==final))&(np.arange(len(rows))<=final)
    result=dict(session_complete=bool(session.get('complete')),controller=c,hardware_accuracy_validated=False,
        warning='Relative encoder baseline only; estimator and raw encoder are not independent absolute position ground truth.',
        final_signed_error_rad=final_error,final_signed_error_deg=math.degrees(final_error),
        final_signed_error_position_counts=final_error*7445/(2*math.pi),final_signed_encoder_count_error=final_error/RAD,
        absolute_final_error_rad=abs(final_error),final_estimated_error_rad=float(error[final]) if valid[final] else None,
        position_rmse_moving=float(np.sqrt(np.mean(error[good]**2))) if np.any(good) else None,
        position_mae_moving=float(np.mean(np.abs(error[good]))) if np.any(good) else None,
        direction_aware_position_overshoot_rad=max(0,float(np.max(direction*(raw[transient]-target)))) if np.any(transient) and target else 0,
        time_to_enter_tolerance_s=float(t[enters[0]]-start) if len(enters) and start is not None else None,
        settling_time_to_confirmed_done_s=float(t[done[0]]-start) if len(done) and start is not None else None,
        arrival_success=bool(len(done) and valid[final] and abs(final_error)<=c['position_tolerance'] and abs(error[final])<=c['position_tolerance'] and abs(omega[final])<=c['arrival_velocity']),
        velocity_tracking_rmse_moving=float(np.sqrt(np.mean((col('omega_ref')[good]-omega[good])**2))) if np.any(good) else None,
        max_absolute_velocity=float(np.max(np.abs(omega[good]))) if np.any(good) else 0,
        max_absolute_pwm=float(np.max(np.abs(col('applied')[moving]))) if np.any(moving) else 0,
        velocity_saturation_ratio_moving=ratio(np.abs(col('outer_request'))>c['velocity_limit']),pwm_saturation_ratio_moving=ratio((flags&1)!=0),anti_windup_ratio_moving=ratio((flags&2)!=0),
        estimator_invalid_count=int(np.max(col('estimator_invalid_count'))),missed_control_ticks=int(np.max(col('missed_ticks'))),
        snapshot_pair_drops=int(np.max(col('host_pair_drops'))),snapshot_gaps=int(np.sum(np.diff(t)>.021)),
        outer_updates=int(np.max(col('outer_updates'))),max_outer_cycles=int(np.max(col('outer_max_cycles'))),
        max_estimator_cycles=int(np.max(col('estimator_max_cycles'))),max_pi_cycles=int(np.max(col('pi_max_cycles'))),max_control_stage_cycles=int(np.max(col('control_max_cycles'))),trace=None)
    diagnostics=session.get('position_diagnostics')
    result['position_diagnostics']=diagnostics
    result['final_observed_count']=int(col('relative_position_counts')[-1])
    result['final_observed_error_rad']=float(raw_error[-1])
    result['estimator_invalid_interpretation']='numerical/sample/timing failures only in J1B12; lifecycle invalidation separate in diagnostics'
    if diagnostics:
        result['first_fault']=dict(reason=diagnostics['first_fault_reason'],time_ms=diagnostics['first_fault_ms'],count=diagnostics['first_fault_count']) if diagnostics['flags']&4 else None
        if diagnostics['flags']&2:
            result['residual_observed_counts']=diagnostics['final_count']-diagnostics['pwm_off_count']
            result['residual_observed_rad']=RAD*result['residual_observed_counts']
            result['final_observed_count']=diagnostics['final_count']
            result['final_observed_error_rad']=target-RAD*diagnostics['final_count']
        if diagnostics['flags']&3==3:result['braking_duration_ms']=(diagnostics['pwm_off_ms']-diagnostics['braking_ms'])&0xffffffff
    if len(settle):
        off=settle[0];result['residual_net_travel_after_pwm_off_rad']=float(raw[final]-raw[off])
        result['residual_absolute_travel_after_pwm_off_counts']=float(col('path_counts')[final]-col('path_counts')[off])
    recent=(t>=t[final]-.15)&(np.arange(len(rows))<=final)
    result['final_encoder_stable_observed_20ms']=bool(np.sum(recent)>=2 and np.ptp(col('relative_position_counts')[recent])==0)
    result['final_stability_caveat']='20 ms snapshots only; MCU DONE additionally checks 1 ms raw stability.'
    signs=np.sign(omega[good][np.abs(omega[good])>.05]);result['observed_velocity_sign_changes_moving']=int(np.sum(signs[1:]!=signs[:-1]))
    result['unexpected_reverse_samples_moving']=int(np.sum(direction*omega[good]<-.05)) if target else 0
    opposite=(direction*omega[good]<-.05) if target else np.zeros(np.sum(good),dtype=bool)
    result['reverse_motion_episodes_vs_initial_target_direction']=int(np.sum(opposite&~np.r_[False,opposite[:-1]])) if len(opposite) else 0
    command=col('omega_ref')[good];unexpected=(np.abs(command)>.05)&(omega[good]*command<0)&(np.abs(omega[good])>.05)
    result['unexpected_reverse_episodes_vs_command']=int(np.sum(unexpected&~np.r_[False,unexpected[:-1]])) if len(unexpected) else 0
    result['reversal_caveat']='Observed Kalman velocity sign episodes, not independently verified mechanical reversals.'
    fig,axes=plt.subplots(9,1,figsize=(13,26))
    axes[0].plot(t,col('theta_target'),label='target');axes[0].plot(t,raw,label='raw encoder');axes[0].plot(t,theta,label='KF')
    axes[1].plot(t,error,label='target - KF');axes[1].plot(t,raw_error,label='target - raw')
    for key,label in (('outer_request','outer P held 10 ms'),('outer_limited','limited'),('omega_ref','rate-limited 1 ms')):axes[2].plot(t,col(key),label=label)
    axes[3].plot(t,omega,label='omega_hat');axes[3].plot(t,col('omega_rad_s'),alpha=.4,label='raw telemetry interval velocity')
    axes[4].plot(t,col('requested'),label='requested');axes[4].plot(t,col('applied'),label='applied');axes[5].plot(t,col('p_term'),label='inner P');axes[5].plot(t,col('i_term'),label='inner I')
    for ax in axes[6:8]:ax.plot(t,raw,label='raw position');ax.plot(t,theta,label='KF position');ax.plot(t,col('theta_target'),label='target')
    for key in ('outer_cycles','pi_cycles','estimator_cycles','missed_ticks','reason'):axes[8].plot(t,col(key),label=key)
    trace_path=trace_path or path.with_suffix('.trace.csv')
    if trace_path.exists():
        tr=load_csv(trace_path)
        if tr and 'outer_request' in tr[0]:
            tt=elapsed(tr,int(rows[0]['time_ms']));ts=np.array([int(r['status']) for r in tr]);tv=(ts&3)==3
            tp=np.array([r['relative_count']*RAD for r in tr]);th=np.array([r['theta_hat'] for r in tr]);th[~tv]=np.nan
            for ax in (axes[0],axes[6],axes[7]):ax.plot(tt,tp,label='raw trace 1 ms');ax.plot(tt,th,label='KF trace 1 ms')
            axes[2].plot(tt,[r['outer_request'] for r in tr],label='outer held trace');axes[2].plot(tt,[r['omega_ref'] for r in tr],label='ref trace')
            axes[3].plot(tt,[r['omega_hat'] if ok else np.nan for r,ok in zip(tr,tv)],label='KF trace')
            axes[4].plot(tt,[r['applied'] for r in tr],label='applied trace')
            tm_path=trace_path.with_suffix('.json');tm=json.loads(tm_path.read_text()) if tm_path.exists() else {}
            result['trace']=dict(metadata=tm,samples=len(tr),trace_valid=bool(tm.get('complete') and tm.get('received')==len(tr)==tm.get('samples') and all(int(r['index'])==i for i,r in enumerate(tr)) and np.all(np.abs(np.diff(tt)-.001)<1e-6)))
    if len(settle):axes[6].set_xlim(max(0,t[settle[0]]-1),t[settle[0]]+.3);axes[7].set_xlim(max(0,t[settle[0]]-.1),t[final]+.1)
    labels=('Position rad','Position error rad','Velocity command rad/s','Velocity rad/s','PWM','Inner PI','Approach zoom','Settle zoom','Timing/safety')
    for ax,label in zip(axes,labels):ax.set_ylabel(label);ax.set_xlabel('MCU elapsed seconds');ax.legend(fontsize=7);ax.grid()
    fig.tight_layout();fig.savefig(path.with_suffix('.position.png'));plt.close(fig)
    with path.with_suffix('.position.analysis.csv').open('w',newline='',encoding='utf-8') as stream:
        writer=csv.writer(stream);writer.writerow(('time_s','state','target_rad','raw_rad','estimated_rad','error_raw_rad','error_estimated_rad','moving'))
        for i in range(len(rows)):writer.writerow((t[i],state[i],target,raw[i],theta[i],raw_error[i],error[i],int(moving[i])))
    path.with_suffix('.position.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8');print(json.dumps(result,indent=2,allow_nan=False));return result



DIAGNOSTIC_FIELDS=('flags','first_fault_reason','first_fault_state','estimator_invalid_cause','reserved',
    'first_fault_ms','braking_ms','pwm_off_ms','first_fault_count','braking_count','pwm_off_count','final_count',
    'first_fault_theta','first_fault_omega','first_fault_reference','first_fault_requested','first_fault_applied','first_fault_p','first_fault_i',
    'braking_threshold_at_entry','remaining_at_braking','velocity_at_braking','braking_threshold',
    'estimator_failure_count','estimator_lifecycle_invalid_count','final_observed_ms')

def collect_diagnostics(bench,token,trajectory=False,model_ff=False):
    payload=bench.request(0x6D,0xB3,token)
    if len(payload)!=(128 if model_ff else 116 if trajectory else 108):raise ValueError('Invalid J1B12 position diagnostics length')
    values=struct.unpack('<IBBBBIIIqqqqfffffffffffIII',payload[:108])
    result=dict(zip(DIAGNOSTIC_FIELDS,values))
    if trajectory:result.update(zip(('trajectory_start_ms','trajectory_duration_ms'),struct.unpack('<II',payload[108:116])))
    if model_ff:
        extra=struct.unpack('<fff',payload[116:128])
        if not all(math.isfinite(v) for v in extra):raise ValueError('Non-finite first fault feedforward')
        result.update(zip(('first_fault_ff_velocity','first_fault_ff_acceleration','first_fault_u_ff'),extra))
    if not all(math.isfinite(v) for v in values[12:23]):raise ValueError('Non-finite position diagnostics')
    return result

def braking_threshold(reference,estimated_velocity,accel,anchor):
    speed=max(abs(reference),abs(estimated_velocity))
    return anchor+max(0,speed*speed/(2*accel)-.01)+.061*max(0,speed-.2)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('csv',type=Path);parser.add_argument('--trace',type=Path)
    a=parser.parse_args();analyze(a.csv,a.trace)
