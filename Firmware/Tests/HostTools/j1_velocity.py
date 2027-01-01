"""J1B10 velocity PI configuration and offline analysis (same-encoder feedback)."""
import argparse
import csv
import json
import math
from pathlib import Path
import struct

DEFAULT_R=5.93538762e-8
MOVING=(16,17,18)

def validate_config(args):
    values=(args.target_omega,args.kp,args.ki,args.accel_limit,args.pwm_limit)
    if not all(math.isfinite(x) for x in values):raise ValueError('Velocity configuration must be finite')
    if not 0<abs(args.target_omega)<=.8:raise ValueError('target-omega must be nonzero with magnitude <=0.8 rad/s')
    if not 0<=args.kp<=.2 or not 0<=args.ki<=3 or args.kp==args.ki==0:raise ValueError('kp must be 0..0.2, ki 0..3, not both zero')
    if not .1<=args.accel_limit<=2:raise ValueError('accel-limit must be 0.1..2 rad/s^2')
    if not 0<args.pwm_limit<=15:raise ValueError('pwm-limit must be positive and <=15 percent')
    if not 1<=args.hold_ms<=10000:raise ValueError('hold-ms must be 1..10000')
    if 2*abs(args.target_omega)/args.accel_limit*1000+args.hold_ms+6500>=30500:raise ValueError('Planned duration exceeds velocity session budget')
    if not math.isclose(args.kalman_sa,.1,rel_tol=1e-9) or not math.isclose(args.kalman_r,DEFAULT_R,rel_tol=1e-9):raise ValueError('Velocity bench fixes Kalman Sa=0.1 and R=5.93538762e-8')
    if args.kalman_trace:raise ValueError('Use --velocity-trace for the velocity bench')

def config_payload(args):
    window={'startup':1,'steady':2,'stop':3}[args.velocity_trace_window] if args.velocity_trace else 0
    return struct.pack('<fffffIIIB',args.target_omega,args.kp,args.ki,args.accel_limit,args.pwm_limit/100,args.hold_ms,args.travel_limit,args.position_limit,window)

def config_dict(args):
    values=struct.unpack('<fffffIIIB',config_payload(args))
    return dict(zip(('target_omega','kp','ki','accel_limit','pwm_limit','hold_ms','travel_limit','position_limit','trace_window'),values))

def analyze(path,trace_path=None):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from j1_kalman import load_csv,elapsed,stats,RAD
    rows=load_csv(path)
    if not rows or 'omega_ref' not in rows[0]:raise ValueError('Requires J1B10 velocity telemetry CSV')
    session_path=path.with_suffix('.velocity.session.json')
    session=json.loads(session_path.read_text(encoding='utf-8'))
    config=session['controller'];target=float(config['target_omega']);direction=1 if target>0 else -1
    col=lambda name:np.array([row[name] for row in rows])
    t=elapsed(rows);state=col('state').astype(int);flags=col('control_flags').astype(int);status=col('estimator_status').astype(int)
    valid=(status&3)==3;omega=col('omega_hat');omega[~valid]=np.nan;reference=col('omega_ref')
    error=reference-omega;target_error=target-omega
    moving=np.isin(state,MOVING);hold=state==17;hold_indices=np.flatnonzero(hold)
    stats_mask=moving&valid
    def errors(values,mask):
        good=mask&np.isfinite(values)
        if not np.any(good):return None
        return dict(n=int(np.sum(good)),rmse=float(np.sqrt(np.mean(values[good]**2))),mae=float(np.mean(np.abs(values[good]))))
    def ratio(bit):return float(np.mean((flags[moving]&bit)!=0)) if np.any(moving) else None
    steady=np.zeros(len(rows),dtype=bool)
    if len(hold_indices)>1 and t[hold_indices[-1]]-t[hold_indices[0]]>=.5:
        steady=hold&valid&(t>=t[hold_indices[-1]]-.5)
    speed_stats=stats(omega[steady]);steady_error=float(np.mean(target_error[steady])) if np.any(steady) else None
    settling=None;band=max(.02,.05*abs(target))
    if len(hold_indices):
        for i in hold_indices:
            tail=hold_indices[hold_indices>=i]
            if t[tail[-1]]-t[i]>=.3 and np.all(valid[tail]) and np.all(np.abs(target_error[tail])<=band):
                settling=float(t[i]-t[hold_indices[0]]);break
    result=dict(session_complete=bool(session.get('complete')),serial_closed=session.get('serial_closed'),
        controller=config,hardware_accuracy_validated=False,
        reference_warning='Kalman feedback and encoder references are not independent speed ground truth.',
        moving_definition='States VEL_RAMP/VEL_HOLD/VEL_DECEL only; excludes baseline, coast, DONE and trace dump.',
        tracking_ramped_reference=errors(error,stats_mask),tracking_final_target_hold_only=errors(target_error,hold&valid),
        steady_error_rad_s=steady_error,steady_error_percent=100*steady_error/abs(target) if steady_error is not None else None,
        steady_error_absolute_percent=100*abs(steady_error)/abs(target) if steady_error is not None else None,
        steady_error_convention='target - mean omega_hat, last 500 ms of observed HOLD; no steady metric for HOLD shorter than 500 ms',steady_velocity=speed_stats,
        overshoot_percent=max(0,float(np.nanmax(direction*omega[moving]))/abs(target)-1)*100 if np.any(np.isfinite(omega[moving])) else None,
        settling_after_ramp_reaches_target_s=settling,settling_band_rad_s=band,
        settling_convention='First HOLD point with >=300ms remaining and all subsequent HOLD estimates within band; not ideal-step settling time.',
        pwm_moving=stats(col('applied')[moving]),maximum_absolute_pwm=float(np.max(np.abs(col('applied')[moving]))) if np.any(moving) else 0,
        saturation_ratio_moving=ratio(1),anti_windup_ratio_moving=ratio(2),actuator_inhibited_ratio_moving=ratio(4),
        estimator_invalid_count=int(np.max(col('estimator_invalid_count'))),missed_control_ticks=int(np.max(col('missed_ticks'))),
        host_pair_drops=int(np.max(col('host_pair_drops'))),missing_snapshot_intervals=int(np.sum(np.diff(t)>.021)),
        timing=dict(max_estimator_cycles=int(np.max(col('estimator_max_cycles'))),max_pi_cycles=int(np.max(col('pi_max_cycles'))),max_control_stage_cycles=int(np.max(col('control_max_cycles'))),clock_hz=168000000,wcet_validated=False),trace=None)
    decel=np.flatnonzero(state==18);coast=np.flatnonzero(state==19);done=np.flatnonzero(state==20)
    result['data_valid_for_tracking_metrics']=bool(session.get('complete') and session.get('serial_closed') and len(done) and result['estimator_invalid_count']==0 and result['missed_control_ticks']==0 and result['host_pair_drops']==0 and result['missing_snapshot_intervals']==0)
    result['stop_transient']=dict(deceleration_to_done_s=float(t[done[0]]-t[decel[0]]) if len(done) and len(decel) else None,
        pwm_off_to_done_s=float(t[done[0]]-t[coast[0]]) if len(done) and len(coast) else None,
        omega_at_pwm_off=float(omega[coast[0]]) if len(coast) and np.isfinite(omega[coast[0]]) else None)
    fig,axes=plt.subplots(9,1,figsize=(13,26))
    axes[0].plot(t,col('omega_target'),label='final target');axes[0].plot(t,reference,label='ramped reference');axes[0].plot(t,omega,label='Kalman');axes[0].plot(t,col('omega_rad_s'),alpha=.4,label='actual telemetry interval derivative')
    axes[1].plot(t,error,label='ramped reference - omega_hat');axes[1].plot(t,target_error,label='final target - omega_hat')
    axes[2].plot(t,col('p_term'),label='P');axes[2].plot(t,col('i_term'),label='I')
    axes[3].plot(t,col('requested'),label='requested');axes[3].plot(t,col('applied'),label='applied');axes[3].plot(t,col('u_unsaturated'),label='unsaturated P+I')
    for bit,label in ((1,'saturation'),(2,'anti-windup'),(4,'inhibited')):axes[4].step(t,((flags&bit)!=0).astype(int),label=label,where='post')
    for ax in axes[5:7]:ax.plot(t,reference,label='reference');ax.plot(t,omega,label='Kalman')
    for field,label in (('estimator_cycles','estimator cycles'),('pi_cycles','PI cycles'),('control_cycles','control stage cycles')):axes[7].plot(t,col(field),label=label)
    axes[8].plot(t,col('theta_raw'),label='encoder rad');axes[8].plot(t,col('theta_hat'),label='Kalman rad')
    trace_path=trace_path or path.with_suffix('.trace.csv')
    if trace_path.exists():
        tr=load_csv(trace_path)
        if tr and 'omega_ref' in tr[0]:
            tt=elapsed(tr,int(rows[0]['time_ms']));s=np.array([int(r['status']) for r in tr]);tr_valid=(s&3)==3
            vh=np.array([r['omega_hat'] for r in tr]);vh[~tr_valid]=np.nan
            ref=np.array([r['omega_ref'] for r in tr]);cf=np.array([int(r['control_flags']) for r in tr])
            p=config['kp']*(ref-vh);p[(cf&8)==0]=0
            integral=np.array([r['i_term'] for r in tr]);raw=np.array([r['delta']*RAD/.001 for r in tr])
            raw[((s&1)==0)|np.r_[False,np.abs(np.diff(tt)-.001)>1e-6]]=np.nan
            for ax in (axes[0],axes[5],axes[6]):ax.plot(tt,vh,label='1 ms Kalman trace');ax.plot(tt,raw,alpha=.25,label='1 ms raw trace')
            axes[1].plot(tt,ref-vh,label='1 ms reference error');axes[2].plot(tt,p,label='trace P reconstructed');axes[2].plot(tt,integral,label='trace I')
            axes[3].plot(tt,p+integral,label='trace unsaturated reconstructed');axes[3].plot(tt,[r['requested'] for r in tr],label='trace requested')
            tm_path=trace_path.with_suffix('.json');tm=json.loads(tm_path.read_text()) if tm_path.exists() else {}
            tmoving=np.isin((s>>8)&255,MOVING)
            result['trace']=dict(metadata=tm,samples=len(tr),complete=tm.get('complete',False),
                trace_valid=bool(tm.get('complete') and tm.get('received')==len(tr)==tm.get('samples') and all(int(r['index'])==i for i,r in enumerate(tr)) and np.all(np.abs(np.diff(tt)-.001)<1e-6)),
                interval_discontinuities=int(np.sum(np.abs(np.diff(tt)-.001)>1e-6)),
                reference_tracking=errors(ref-vh,tmoving&tr_valid),
                reconstruction='P=Kp*(ref-omega_hat) when PI_VALID; unsaturated=P+stored post-anti-windup I; flags identify inhibition.')
    motion=np.flatnonzero(moving)
    if len(motion):axes[5].set_xlim(max(0,t[motion[0]]-.1),t[motion[0]]+.8)
    if len(decel):axes[6].set_xlim(max(0,t[decel[0]]-.1),t[decel[0]]+1.5)
    labels=('Velocity rad/s','Tracking error rad/s','P/I normalized PWM','PWM','Flags','Startup (ramp)','Stop transient','DWT cycles','Position rad')
    for ax,label in zip(axes,labels):ax.set_ylabel(label);ax.set_xlabel('MCU elapsed s');ax.legend(fontsize=7);ax.grid()
    fig.suptitle('J1 velocity PI — ramp tracking; same-encoder comparisons are not independent ground truth')
    fig.tight_layout();fig.savefig(path.with_suffix('.velocity.png'));plt.close(fig)
    with path.with_suffix('.velocity.analysis.csv').open('w',newline='',encoding='utf-8') as stream:
        fields=('time_s','state','omega_target','omega_ref','omega_hat','error_ramped_reference','error_final_target','moving','applied','control_flags')
        writer=csv.DictWriter(stream,fields);writer.writeheader()
        for i,row in enumerate(rows):writer.writerow(dict(zip(fields,(t[i],int(state[i]),target,reference[i],omega[i],error[i],target_error[i],int(moving[i]),row['applied'],int(flags[i])))))
    path.with_suffix('.velocity.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps(result,indent=2,allow_nan=False));return result

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('csv',type=Path);parser.add_argument('--trace',type=Path)
    args=parser.parse_args();analyze(args.csv,args.trace)
