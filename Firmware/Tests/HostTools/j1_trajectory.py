"""J1B13 bench Quintic configuration and offline tracking analysis; no GUI/serial side effects."""
import argparse
import csv
import json
import math
from pathlib import Path
import struct

def evaluate(start,target,duration_ms,elapsed_ms):
    if not all(math.isfinite(x) for x in (start,target,duration_ms,elapsed_ms)) or not 1<=duration_ms<=10000 or elapsed_ms<0:
        raise ValueError('Finite profile, duration 1..10000 ms, nonnegative elapsed required')
    if elapsed_ms>=duration_ms:return target,0.,0.
    if elapsed_ms==0 or start==target:return start,0.,0.
    u=elapsed_ms/duration_ms;T=duration_ms/1000;d=target-start
    return (start+d*(10*u**3-15*u**4+6*u**5),
            d*(30*u**2-60*u**3+30*u**4)/T,
            d*(60*u-180*u**2+120*u**3)/(T*T))

def validate_config(a):
    numbers=(a.target_position,a.position_kp,a.velocity_limit,a.accel_limit,a.pwm_limit,a.position_tolerance,a.arrival_velocity,a.kp,a.ki,a.kalman_sa,a.kalman_r)
    if not all(math.isfinite(x) for x in numbers):raise ValueError('Trajectory parameters must be finite')
    if abs(a.target_position)>1 or not .1<=a.position_kp<=4:raise ValueError('Target magnitude <=1 rad, position gain .1..4')
    if not 0<a.velocity_limit<=.6 or not .1<=a.accel_limit<=2 or not 0<a.pwm_limit<=15:raise ValueError('Velocity <=.6, accel .1..2, PWM <=15 percent')
    if not .001<=a.position_tolerance<=.01 or not 0<a.arrival_velocity<=.05:raise ValueError('Final tolerance .001.. .01, arrival velocity <=.05')
    if not 1<=a.trajectory_duration_ms<=10000:raise ValueError('Trajectory duration 1..10000 ms')
    if not a.trajectory_duration_ms+math.ceil(1000*a.velocity_limit/a.accel_limit)<=a.position_timeout_ms<=10000:raise ValueError('Timeout must include trajectory and worst reference ramp-down, <=10000 ms')
    T=a.trajectory_duration_ms/1000;d=abs(a.target_position)
    if 1.875*d/T>a.velocity_limit or 5.773502692*d/T**2>a.accel_limit:raise ValueError('Infeasible Quintic reference: peak velocity or acceleration exceeds configured limits')
    if d>=min(a.travel_limit,a.position_limit)*2*math.pi/7445:raise ValueError('Target exceeds confirmed raw travel/position budget')
    if not math.isclose(a.kp,.18032,rel_tol=1e-8) or not math.isclose(a.ki,2.47229,rel_tol=1e-8):raise ValueError('Fixed inner PI .18032/2.47229 required')
    if not math.isclose(a.kalman_sa,.1,rel_tol=1e-9) or not math.isclose(a.kalman_r,5.93538762e-8,rel_tol=1e-9) or a.kalman_trace:raise ValueError('Fixed Kalman Sa/R; use trajectory trace')

def config_payload(a):
    window={'startup':1,'approach':2,'stop':3}[a.trajectory_trace_window] if a.trajectory_trace else 0
    return struct.pack('<fffffffIIIIB',a.target_position,a.position_kp,a.velocity_limit,a.accel_limit,a.pwm_limit/100,a.position_tolerance,a.arrival_velocity,a.trajectory_duration_ms,a.position_timeout_ms,a.travel_limit,a.position_limit,window)

def config_dict(a):
    values=struct.unpack('<fffffffIIIIB',config_payload(a))
    keys=('target_position','position_kp','velocity_limit','accel_limit','pwm_limit','position_tolerance','arrival_velocity','duration_ms','timeout_ms','travel_limit','position_limit','trace_window')
    result=dict(zip(keys,values));result.update(profile='quintic',kp=.18032,ki=2.47229)
    T=result['duration_ms']/1000;d=abs(result['target_position'])
    result.update(nominal_omega_peak=1.875*d/T,nominal_alpha_peak=5.773502692*d/T**2)
    return result

def analyze(path,scurve=False):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from j1_kalman import load_csv,elapsed,RAD
    extension='.scurve' if scurve else '.trajectory'
    rows=load_csv(path)
    if not rows or 'theta_d' not in rows[0]:raise ValueError('Requires J1B13 trajectory CSV')
    session=json.loads(path.with_suffix(extension+'.session.json').read_text(encoding='utf-8'))
    cfg=session['controller'];sc_plan=None
    if scurve:
        from j1_scurve import plan as sc_plan_fn,evaluate as sc_evaluate
        sc_plan=sc_plan_fn(0,cfg['target_position'],cfg['cruise_velocity'],cfg['profile_accel'],cfg['profile_jerk'])
    col=lambda k:np.array([r[k] for r in rows])
    t=elapsed(rows);state=col('state').astype(int);status=col('estimator_status').astype(int)
    valid=(status&3)==3;tracking=(state==27)&valid;motion=np.isin(state,(27,28))
    theta=col('theta_hat');omega=col('omega_hat');theta[~valid]=np.nan;omega[~valid]=np.nan
    raw=RAD*col('relative_position_counts');error=col('theta_d')-theta
    metric=lambda x:dict(rmse=float(np.sqrt(np.mean(x*x))),mae=float(np.mean(np.abs(x))),peak=float(np.max(np.abs(x)))) if len(x) else None
    terminal=np.flatnonzero(np.isin(state,(6,7,30)));last=int(terminal[0]) if len(terminal) else len(rows)-1
    diag=session.get('position_diagnostics');done=np.flatnonzero(state==30)
    flags=col('control_flags').astype(int);ratio=lambda bit:float(np.mean((flags[motion]&bit)!=0)) if np.any(motion) else None
    result=dict(session_complete=bool(session.get('complete')),hardware_validated=False,
        warning='Same encoder feedback; finite feasible reference does not guarantee physical tracking or stopping.',
        controller=cfg,tracking_samples=int(np.sum(tracking)),position_tracking_rad=metric(error[tracking]),
        velocity_tracking_vs_omega_d_rad_s=metric((col('omega_d')-omega)[tracking]),
        velocity_tracking_vs_omega_ref_rad_s=metric((col('omega_ref')-omega)[tracking]),
        final_position_error_rad=float(cfg['target_position']-raw[last]),
        final_estimated_error_rad=float(cfg['target_position']-theta[last]) if valid[last] else None,
        final_observed_position_error_rad=cfg['target_position']-RAD*diag['final_count'] if diag else float(cfg['target_position']-raw[-1]),
        nominal_duration_s=cfg['duration_ms']/1000,confirmed_done_time_from_trajectory_start_s=None,
        pwm_saturation_ratio=ratio(1),rate_limited_ratio=ratio(64),velocity_limited_ratio=ratio(128),anti_windup_ratio=ratio(2),
        missed_ticks=int(np.max(col('missed_ticks'))),snapshot_pair_drops=int(np.max(col('host_pair_drops'))),
        snapshot_gaps=int(np.sum(np.diff(t)>.026)),estimator_failure_count=int(np.max(col('estimator_invalid_count'))),
        diagnostics=diag,max_trajectory_cycles=int(np.max(col('trajectory_max_cycles'))),max_control_cycles=int(np.max(col('control_max_cycles'))))
    direction=1 if cfg['target_position']>=0 else -1
    region=(np.isin(state,(27,28,29,30))|(np.arange(len(rows))==last))&(np.arange(len(rows))<=last)
    result['direction_aware_overshoot_rad']=max(0.,float(np.max(direction*(raw[region]-cfg['target_position'])))) if np.any(region) and cfg['target_position'] else 0.
    if len(done) and diag and diag['flags']&8:
        result['confirmed_done_time_from_trajectory_start_s']=((int(rows[int(done[0])]['time_ms'])-diag['trajectory_start_ms'])&0xffffffff)/1000
    result['arrival_success']=bool(session.get('motor_complete') and len(done) and valid[last] and abs(result['final_position_error_rad'])<=cfg['position_tolerance'] and abs(cfg['target_position']-theta[last])<=cfg['position_tolerance'] and abs(omega[last])<=cfg['arrival_velocity'])
    if diag and diag['flags']&2:
        result['residual_net_encoder_counts']=diag['final_count']-diag['pwm_off_count']
    fig,axes=plt.subplots(6,1,figsize=(13,18),sharex=True)
    axes[0].plot(t,col('theta_d'),label='theta_d');axes[0].plot(t,theta,label='theta_hat');axes[0].plot(t,raw,label='raw')
    axes[1].plot(t,col('omega_d'),label='omega_d analytic');axes[1].plot(t,col('omega_cmd'),label='command before limiter');axes[1].plot(t,col('omega_ref'),label='limited reference');axes[1].plot(t,omega,label='omega_hat')
    axes[2].plot(t,col('alpha_d'),label='analytic alpha_d (no PWM feedforward)')
    axes[3].step(t,col('requested'),where='post',label='requested PWM');axes[3].step(t,col('applied'),where='post',label='applied software PWM')
    axes[4].plot(t,error,label='theta_d-theta_hat');axes[4].plot(t,col('omega_ref')-omega,label='omega_ref-omega_hat')
    axes[5].plot(t,state,label='state');axes[5].plot(t,col('reason'),label='reason');axes[5].plot(t,col('trajectory_cycles'),label='trajectory cycles')
    trace=path.with_suffix('.trace.csv');result['trace']=None
    if trace.exists():
        tr=load_csv(trace);tm=path.with_suffix('.trace.json');meta=json.loads(tm.read_text()) if tm.exists() else {}
        result['trace']=dict(metadata=meta,samples=len(tr),verified=bool(meta.get('complete') and len(tr)==meta.get('samples')==meta.get('received') and all(int(r['index'])==i for i,r in enumerate(tr)) and all(((int(b['time_ms'])-int(a['time_ms']))&0xffffffff)==1 for a,b in zip(tr,tr[1:]))))
        if tr and diag:
            # Reconstruct analytic references from MCU start stamp, never PC time.
            with path.with_suffix(extension+'.trace.analysis.csv').open('w',newline='',encoding='utf-8') as stream:
                writer=csv.writer(stream);writer.writerow(('time_ms','state','count','theta_d','omega_d','alpha_d','outer_feedback_held','omega_cmd','omega_ref','theta_hat','omega_hat','valid','rate_limited')+(('nominal_jerk_from_phase','phase_id_mcu','profile_type_mcu') if scurve else ())+ (('u_ff_velocity_reconstructed','u_ff_acceleration_reconstructed','u_ff_reconstructed','pi_p_reconstructed','total_unsaturated_reconstructed','direction_inhibited') if cfg.get('model_feedforward') else ()))
                for r in tr:
                    st=int(r['status'])>>8&255;stamp=int(r['time_ms']);dt=(stamp-diag['trajectory_start_ms'])&0xffffffff
                    td,wd,ad=(sc_evaluate(sc_plan,min(dt/1000,sc_plan['total_s']))[:3] if scurve else evaluate(0,cfg['target_position'],cfg['duration_ms'],min(dt,cfg['duration_ms']))) if st in (27,28,29,30) and diag['flags']&8 and dt<2**31 else (None,None,None) if st in (6,7) else (0.,0.,0.)
                    cmd=wd+r['outer_request'] if st==27 and wd is not None else None if st in (6,7) else 0.
                    extra=()
                    if scurve:
                        ph=(int(r['control_flags'])>>8)&15;ptype=(int(r['control_flags'])>>12)&15
                        nominal_j=(1 if cfg['target_position']>=0 else -1)*cfg['profile_jerk']*((1,0,-1,0,-1,0,1)[ph-1] if 1<=ph<=7 else 0) if ptype==2 else None
                        extra=(nominal_j,ph if ptype==2 else None,ptype)
                    if cfg.get('model_feedforward'):
                        fv=wd/cfg['model_K'] if st==27 and wd is not None else 0.
                        fac=cfg['model_tau']*ad/cfg['model_K'] if st==27 and ad is not None else 0.
                        pp=.18032*(r['omega_ref']-r['omega_hat']) if int(r['control_flags'])&8 else 0.
                        extra+=(fv,fac,fv+fac,pp,fv+fac+pp+r['i_term'],int(bool(int(r['control_flags'])&131072)))
                    writer.writerow((stamp,st,r['relative_count'],td,wd,ad,r['outer_request'],cmd,r['omega_ref'],r['theta_hat'],r['omega_hat'],int(int(r['status'])&3==3),int(bool(int(r['control_flags'])&64)))+extra)
    if scurve:
        startup=session.get('scurve_diagnostics');result['scurve_diagnostics']=startup
        result['profile_type']='s_curve_7'
        ff_enabled=bool(cfg.get('model_feedforward',False))
        ffv=col('u_ff_velocity') if 'u_ff_velocity' in rows[0] else np.zeros(len(rows))
        ffa=col('u_ff_acceleration') if 'u_ff_acceleration' in rows[0] else np.zeros(len(rows))
        ff=col('u_ff') if 'u_ff' in rows[0] else np.zeros(len(rows))
        result['feedforward']=dict(enabled=ff_enabled,K=cfg.get('model_K',6.741397),tau=cfg.get('model_tau',.07293653),reference='nominal analytic omega_d/alpha_d',
            direction_inhibited_ratio=ratio(131072),max_abs_u_ff=float(np.max(np.abs(ff))),min_u_ff=float(np.min(ff)),max_u_ff=float(np.max(ff)),
            omega_nominal_vs_limited_rmse=metric((col('omega_d')-col('omega_ref'))[tracking]),
            component_consistency_peak=float(np.max(np.abs(col('u_unsaturated')-(ff+col('p_term')+col('i_term'))))))
        if ff_enabled:
            ff_fig,fa=plt.subplots(4,1,figsize=(13,13),sharex=True)
            fa[0].plot(t,ffv,label='omega_d/K');fa[0].plot(t,ffa,label='tau*alpha_d/K');fa[0].plot(t,ff,label='u_ff raw')
            fa[1].plot(t,col('p_term'),label='PI P');fa[1].plot(t,col('i_term'),label='PI I')
            fa[2].plot(t,col('u_unsaturated'),label='total unsaturated');fa[2].step(t,col('requested'),where='post',label='total requested');fa[2].step(t,col('applied'),where='post',label='applied software')
            fa[3].plot(t,(flags&131072)!=0,label='reverse PWM inhibited');fa[3].plot(t,(flags&4)!=0,label='actuator inhibited');fa[3].plot(t,(flags&2)!=0,label='anti-windup')
            for ax in fa:ax.grid();ax.legend();ax.set_xlabel('Actual MCU elapsed seconds')
            ff_fig.tight_layout();ff_fig.savefig(path.with_suffix('.scurve.feedforward.png'));plt.close(ff_fig)

        stamps=col('time_ms').astype(np.int64)
        started=diag is not None and bool(diag['flags']&8)
        track_rows=np.flatnonzero(state==27)
        reached_terminal=bool(np.any(np.isin(state,(28,29,30))))
        result['metrics_scope']='full_nominal_tracking_window' if started and reached_terminal and len(track_rows) and ((int(stamps[track_rows[-1]])-diag['trajectory_start_ms'])&0xffffffff)>=cfg['duration_ms']-25 and ((int(stamps[track_rows[0]])-diag['trajectory_start_ms'])&0xffffffff)<=25 and not result['snapshot_gaps'] and not result['snapshot_pair_drops'] and not result['missed_ticks'] else 'partial_tracking_window'
        result['startup_delay_ms']=None
        if startup and startup['startup_flags']&3==3:
            delay=(startup['first_encoder_count_ms']-startup['first_nonzero_pwm_ms'])&0xffffffff
            result['startup_delay_ms']=delay if delay<2**31 else delay-2**32
        # Snapshot derivatives are explicitly not proof of a 1 ms jerk bound.
        step=np.diff(t);jstats={}
        jf,jaxes=plt.subplots(3,1,figsize=(13,10),sharex=True)
        jaxes[0].step(t,col('jerk_d'),where='post',label='nominal jerk rad/s^3')
        for key,label in (('omega_cmd','feedback command'),('omega_ref','rate-limited reference'),('omega_hat','estimated motor')):
            values=col(key);values[~valid]=np.nan
            acc=np.diff(values)/step;js=np.diff(acc)/((step[1:]+step[:-1])/2)
            mask=np.isfinite(js)&np.isin(state[2:],(27,28));jstats[key]=metric(js[mask])
            jaxes[1].plot(t[1:],acc,label=label+' snapshot acceleration')
            jaxes[2].plot(t[2:],js,label=label+' snapshot jerk (not 1ms bound)')
        result['snapshot_jerk_diagnostics']=jstats
        result['jerk_scope']='Nominal profile only is jerk-limited; feedback command, limiter output and measured motor have no guaranteed jerk bound. Derivatives use actual snapshot intervals.'
        for ax in jaxes:ax.grid();ax.legend(fontsize=8);ax.set_xlabel('MCU elapsed seconds')
        jf.tight_layout();jf.savefig(path.with_suffix('.scurve.jerk.png'));plt.close(jf)
    for ax in axes:ax.grid();ax.legend(fontsize=8);ax.set_xlabel('Actual MCU elapsed seconds')
    fig.tight_layout();fig.savefig(path.with_suffix(extension+'.png'));plt.close(fig)
    path.with_suffix(extension+'.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps(result,indent=2,allow_nan=False));return result

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('csv',type=Path);analyze(p.parse_args().csv)
