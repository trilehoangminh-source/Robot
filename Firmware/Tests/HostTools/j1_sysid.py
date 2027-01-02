"""Bench-only step acquisition and first-order identification. Requires numpy/scipy/matplotlib."""
import csv
import json
import math
from pathlib import Path
import struct
import time

CPR = 7445
SIGN = -1
DERIVED = ('theta_rad', 'omega_rad_s', 'omega_rpm')
POSITION_DERIVED=('minimum_velocity_active','braking_active','braking_threshold_reconstructed_rad')

class StepWriter:
    def __init__(self, stream, kalman=False, extra_fields=(), position_config=None):
        from j1_smoke import FIELDS, KALMAN_FIELDS
        self.position_config=position_config
        self.writer = csv.DictWriter(stream, FIELDS + (KALMAN_FIELDS if kalman else ()) + extra_fields + DERIVED + (POSITION_DERIVED if position_config else ()))
        self.writer.writeheader()
        self.previous = None

    def writerow(self, row):
        row = dict(row)
        omega = ''
        if self.previous is not None:
            dt = (row['time_ms'] - self.previous['time_ms']) & 0xffffffff
            # Baseline is reset on entry to CAL_DRIVE; do not differentiate across it.
            if dt and not (self.previous['state'] == 9 and row['state'] == 11):
                omega = SIGN * 2 * math.pi * (row['accumulated'] - self.previous['accumulated']) / CPR / (dt / 1000)
        row.update(theta_rad=SIGN * 2 * math.pi * row['relative_position_counts'] / CPR,
                   omega_rad_s=omega, omega_rpm=omega * 60 / (2 * math.pi) if omega != '' else '')
        if self.position_config:
            from j1_position import braking_threshold
            row.update(minimum_velocity_active=int(bool(row['control_flags']&16)),braking_active=int(row['state']==25),
                       braking_threshold_reconstructed_rad=braking_threshold(row['omega_ref'],row['omega_hat'],self.position_config['accel_limit'],self.position_config['braking_distance']))
        self.writer.writerow(row)
        self.previous = dict(row)


def run_step(bench, args, token):
    from j1_smoke import console_stop, STATES, REASONS, VELOCITY_FIELDS, POSITION_FIELDS, TRAJECTORY_FIELDS, SCURVE_FIELDS, FF_FIELDS
    from j1_kalman import TraceCancelled, dump_trace, TRACE_FIELDS, VELOCITY_TRACE_FIELDS, POSITION_TRACE_FIELDS
    model_ff=getattr(args,'model_feedforward',False)
    scurve=getattr(args,'s_curve_trajectory',False)
    trajectory=getattr(args,'quintic_trajectory',False) or scurve
    position = getattr(args,'position_control',False) or trajectory
    velocity = getattr(args,'velocity_control',False) or position
    if scurve:
        from j1_scurve import config_payload,config_dict
        print(f"S-curve J1: target={args.target_position:+.3f}, V={args.cruise_velocity}, A={args.profile_accel}, J={args.profile_jerk}; NO_COUNTS retained")
    elif trajectory:
        from j1_trajectory import config_payload,config_dict
        print(f'Quintic J1: target={args.target_position:+.3f} rad, duration={args.trajectory_duration_ms} ms, Kp={args.position_kp}; NO_COUNTS 150 ms retained')
    elif position:
        from j1_position import config_payload, config_dict
        print(f'Position P: target {args.target_position:+.3f} rad, Kp={args.position_kp}, fixed inner PI .18032/2.47229')
    elif velocity:
        from j1_velocity import config_payload, config_dict
        print(f'Velocity PI: target {args.target_omega:+.3f} rad/s, Kp={args.kp}, Ki={args.ki}, PWM cap {args.pwm_limit}%.')
    print('Detached secured motor only. Baseline 500 ms, step, coast >=1000 ms; stop confirmation timeout 3000 ms.')
    confirmation='ARM START SCURVE FF J1' if model_ff else 'ARM START SCURVE J1' if scurve else 'ARM START QUINTIC J1' if trajectory else 'ARM START POSITION J1' if position else 'ARM START VELOCITY J1' if velocity else 'START STEP J1'
    if input(f'Type {confirmation}: ').strip() != confirmation:
        return dict(outcome='cancelled', started=False)
    args.csv.parent.mkdir(parents=True, exist_ok=True)
    motor_complete = False; aborted = False
    position_origin = None
    trace_attempted = False
    motor_fault = None
    trace_requested = args.trajectory_trace if trajectory else args.position_trace if position else args.velocity_trace if velocity else getattr(args, 'kalman_trace', False)
    trace_complete = None if not trace_requested else False
    phase = 'motor'; error = None; outcome = 'failed'; cleanup_error = None
    try:
        with args.csv.open('w', newline='', encoding='utf-8') as stream:
            bench.stream = stream; bench.writer = StepWriter(stream, getattr(args, 'kalman', False), VELOCITY_FIELDS+POSITION_FIELDS+TRAJECTORY_FIELDS+SCURVE_FIELDS+FF_FIELDS if model_ff else VELOCITY_FIELDS+POSITION_FIELDS+TRAJECTORY_FIELDS+SCURVE_FIELDS if scurve else VELOCITY_FIELDS+POSITION_FIELDS+TRAJECTORY_FIELDS if trajectory else VELOCITY_FIELDS+POSITION_FIELDS if position else VELOCITY_FIELDS if velocity else (),position_config=dict(accel_limit=args.accel_limit,braking_distance=args.braking_distance) if position and not trajectory else None)
            bench.velocity_mode=velocity;bench.position_mode=position;bench.trajectory_mode=trajectory;bench.scurve_mode=scurve;bench.model_ff=model_ff
            try:
                bench.heartbeat()
                if velocity:
                    bench.request(0x71 if model_ff else 0x6F if scurve else 0x6E if trajectory else 0x6C if position else 0x6B,0x80,token+config_payload(args))
                elif getattr(args,'kalman',False):
                    window = {'startup':1,'steady':2,'stop':3}[args.kalman_trace_window] if trace_requested else 0
                    bench.request(0x68,0x80,token+struct.pack('<ffB',args.kalman_sa,args.kalman_r,window))
                if not velocity:
                    bench.request(0x67, 0x80, token + struct.pack('<fIII', args.pwm / 100, args.travel_limit, args.position_limit, args.step_ms))
                deadline = time.monotonic() + (34 if velocity else args.step_ms / 1000 + 8)
                seen = -1; last = time.monotonic(); typed = []
                while time.monotonic() < deadline:
                    bench.heartbeat(); bench.read()
                    try:
                        if console_stop(typed): bench.stop(); aborted = True
                    except KeyboardInterrupt:
                        bench.stop(); aborted = True
                    if bench.received != seen and bench.rows:
                        seen = bench.received; last = time.monotonic(); row = bench.rows[-1]
                        if position and position_origin is None and row['state'] in ((27,28,29,30) if trajectory else (22,23,24,25)):
                            position_origin = (row['raw']-row['accumulated'])&0xffffffff
                        detail = f" target={row['omega_target']:+.3f} ref={row['omega_ref']:+.3f} hat={row['omega_hat']:+.3f} error={row['velocity_error']:+.3f} flags={row['control_flags']}" if velocity else ''
                        print(f"{row['time_ms']} {STATES[row['state']]} PWM={row['applied']:+.3f} raw={row['raw']} count={row['accumulated']} reason={row['reason']}{detail}")
                        if row['state'] == 7:
                            motor_fault=REASONS[row['reason']]
                            if position and trace_requested and row['reason'] in (4,6,16):
                                from j1_position import collect_fault_trace
                                phase='trace';trace_attempted=True
                                trace_complete=collect_fault_trace(bench,token,args.csv)
                                phase='motor'
                            raise RuntimeError(f"Motor fault: {motor_fault}")
                        if velocity and row['state']==6:raise TraceCancelled('Emergency STOP: controller disabled')
                        if row['state'] == (30 if trajectory else 24 if position else 20 if velocity else 14):
                            if aborted: raise TraceCancelled('Motor test stopped by user; stable endpoint reached')
                            motor_complete = True
                            print('[POSITION] Motor test completed successfully.' if position else '[VELOCITY] Motor test completed successfully.' if velocity else '[STEP] Motor test completed successfully.', flush=True)
                            break
                    if time.monotonic() - last > .3: raise TimeoutError('Step telemetry missing')
                else:
                    raise TimeoutError('Motor test deadline exceeded')
                if trace_requested:
                    phase = 'trace';trace_attempted=True
                    dump_trace(bench,token,args.csv,velocity=velocity,position=position)
                    trace_complete = True
                outcome = 'completed'
            finally:
                # Cleanup stays bounded, preserves the original error and closes the CSV.
                try:
                    bench.stop()
                    end = time.monotonic() + .2
                    while time.monotonic() < end: bench.read()
                except (Exception, KeyboardInterrupt) as exc:
                    cleanup_error = f'{type(exc).__name__}: {exc}'
                    print(f'[STOP] Cleanup issue: {cleanup_error}. Heartbeat timeout remains 500 ms.', flush=True)
                finally:
                    bench.writer = None
    except (Exception, KeyboardInterrupt) as exc:
        error = f'{type(exc).__name__}: {exc}' if not isinstance(exc,KeyboardInterrupt) else 'KeyboardInterrupt: Ctrl+C'
        outcome = 'cancelled' if isinstance(exc,(KeyboardInterrupt,TraceCancelled)) else 'failed'
        print(f'[SESSION] {phase.capitalize()} {outcome}: {error}', flush=True)
    finally:
        bench.writer = None
        if cleanup_error and outcome == 'completed':
            outcome = 'failed'; error = cleanup_error; phase = 'cleanup'
        # If motion failed before trace reception, record that no transfer was made.
        if trace_requested and not trace_attempted:
            args.csv.with_suffix('.trace.csv').write_text(','.join(POSITION_TRACE_FIELDS if position else VELOCITY_TRACE_FIELDS if velocity else TRACE_FIELDS)+'\n',encoding='utf-8')
            args.csv.with_suffix('.trace.json').write_text(json.dumps(dict(complete=False,received=0,phase='not_started',error=error or cleanup_error),indent=2),encoding='utf-8')
        result = dict(complete=outcome=='completed', outcome=outcome, phase=phase, error=error,
            motor_complete=motor_complete, motor_fault=motor_fault, trace_requested=trace_requested, trace_attempted=trace_attempted, trace_complete=trace_complete,
            aborted=aborted or outcome=='cancelled', cleanup_error=cleanup_error,
            pwm=args.pwm/100, step_ms=args.step_ms, cpr=CPR, encoder_sign=SIGN, kalman=getattr(args,'kalman',False),
            kalman_sa=getattr(args,'kalman_sa',None),kalman_r=getattr(args,'kalman_r',None),kalman_trace=trace_requested)
        result['mode']='s_curve_trajectory' if scurve else 'quintic_trajectory' if trajectory else 'position' if position else 'velocity' if velocity else 'step_response'
        if velocity:
            for key in ('pwm','step_ms','kalman_trace'):result.pop(key,None)
            result['controller']=config_dict(args);result['host_pair_drops']=bench.pair_drops
            result['control_period_s']=.001;result['telemetry_period_ms']=25 if trajectory else 20
            if position:
                result['baseline_raw_count']=position_origin
                result['baseline_definition']='Stationary baseline committed during ARM before actuation; relative bench coordinates, not homed robot position.'
        if position:
            try:
                from j1_position import collect_diagnostics
                result['position_diagnostics']=collect_diagnostics(bench,token,trajectory=trajectory,model_ff=model_ff)
            except (Exception,KeyboardInterrupt) as exc:
                result['diagnostics_error']=f'{type(exc).__name__}: {exc}'
                print(f"[DIAGNOSTICS] Unavailable: {result['diagnostics_error']}",flush=True)
                if outcome=='completed':result.update(complete=False,outcome='failed',error=result['diagnostics_error'])
        if scurve:
            try:
                from j1_scurve import collect_plan_diagnostics
                result['scurve_diagnostics']=collect_plan_diagnostics(bench,token)
                total=result['scurve_diagnostics']['nominal_total_s']
                expected=max(1,math.ceil(total*1000-1e-5)) if total>0 else 0
                actual=result['position_diagnostics']['trajectory_duration_ms']
                if expected!=actual:raise ValueError('S-curve plan and trajectory duration diagnostics disagree')
                result['controller']['host_planned_duration_ms']=result['controller']['duration_ms']
                result['controller']['duration_ms']=actual
            except (Exception,KeyboardInterrupt) as exc:
                result['scurve_diagnostics_error']=f'{type(exc).__name__}: {exc}'
                if result['complete']:result.update(complete=False,outcome='failed',error=result['scurve_diagnostics_error'])
        args.csv.with_suffix('.scurve.session.json' if scurve else '.trajectory.session.json'  if trajectory else '.position.session.json' if position else '.velocity.session.json' if velocity else '.step.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
        print('[FILE] CSV and JSON saved.' if result['complete'] else '[FILE] Available CSV/JSON saved with session complete=false.',flush=True)
    return result


def analyze(path):
    import numpy as np
    from scipy.optimize import curve_fit
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    with path.open(newline='', encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    result = dict(valid=False)
    try:
        meta = json.loads(path.with_suffix('.step.json').read_text())
        if not meta['complete']: raise ValueError('Incomplete/aborted/faulted measurement')
        if len(rows) < 30: raise ValueError('Insufficient samples')
        stamps = np.array([int(r['time_ms']) for r in rows], dtype=np.int64)
        dt = np.diff(stamps) % 2**32
        if np.any(dt <= 0) or np.any(dt > 100): raise ValueError('Invalid timestamp or telemetry gaps')
        t = np.r_[0, np.cumsum(dt)] / 1000
        u = np.array([float(r['applied']) for r in rows])
        v = np.array([float(r['omega_rad_s']) if r['omega_rad_s'] else np.nan for r in rows])
        idx = np.flatnonzero(np.abs(u) > 1e-6)
        if len(idx) < 20 or np.any(np.diff(idx) != 1): raise ValueError('Insufficient or interrupted step')
        start, end = idx[0], idx[-1]
        if abs((t[end]-t[start]) - meta['step_ms']/1000) > .1: raise ValueError('Step duration mismatch')
        x = t[idx] - t[start]
        y = v[idx]; mask = np.isfinite(y); x=x[mask]; y=y[mask]
        amplitude = float(np.median(u[idx]))
        if abs(amplitude-meta['pwm']) > .001: raise ValueError('Applied PWM mismatch')
        tail = y[-max(10,len(y)//5):]; steady = float(np.mean(tail))
        if abs(steady) < .05: raise ValueError('No measurable steady speed')
        slope = np.polyfit(np.arange(len(tail))*.02, tail, 1)[0]
        if abs(slope)*len(tail)*.02 > .1*abs(steady) or np.std(tail) > .2*abs(steady):
            raise ValueError('Steady state not established')
        def model(x, gain, tau): return gain*amplitude*(1-np.exp(-x/tau))
        params,_ = curve_fit(model,x,y,p0=[steady/amplitude,.2], bounds=([-np.inf,.001],[np.inf,60]))
        gain,tau=map(float,params)
        if x[-1] < 4*tau: raise ValueError('Observation too short for fitted time constant')
        normalized = y/steady
        def crossing(level):
            candidates = np.flatnonzero(normalized >= level)
            if not len(candidates): raise ValueError('Missing rise crossing')
            return float(x[candidates[0]])
        tau63=crossing(1-math.exp(-1)); rise=crossing(.9)-crossing(.1)
        prediction=model(x,gain,tau)
        result.update(valid=True, steady_rad_s=steady, rise_time_10_90_s=rise, tau_s=tau,
            tau_63_s=tau63, tau_63_difference_percent=100*(tau63-tau)/tau, K=gain, model=f'{gain}/({tau}*s+1)',
            rmse_rad_s=float(np.sqrt(np.mean((prediction-y)**2))), direction='forward' if amplitude>0 else 'reverse')
    except (ValueError, KeyError, OSError, RuntimeError) as exc:
        result['reason']=str(exc)
    # Plot measured channels even when the fit is rejected.
    if rows:
        stamps=[int(r['time_ms']) for r in rows]; elapsed=[0]
        for a,b in zip(stamps,stamps[1:]): elapsed.append(elapsed[-1]+((b-a)&0xffffffff)/1000)
        fig, axes=plt.subplots(5,1,figsize=(11,13),sharex=True)
        for ax,key,label in zip(axes,('applied','accumulated','theta_rad','omega_rad_s'),('PWM','Encoder counts','Position rad','Velocity rad/s')):
            values=[float(r[key]) if r[key] else float('nan') for r in rows]
            ax.plot(elapsed,values,label=key);ax.set_ylabel(label);ax.grid()
        axes[0].plot(elapsed,[float(r['requested']) for r in rows],label='requested');axes[0].legend()
        axes[4].plot(elapsed,[float(r['omega_rad_s']) if r['omega_rad_s'] else float('nan') for r in rows],label='experiment')
        if result['valid']: axes[4].plot(t[start]+x,prediction,label='fitted first order')
        axes[4].legend();axes[4].set_xlabel('Time s');axes[4].set_ylabel('Velocity rad/s');fig.tight_layout()
        fig.savefig(path.with_suffix('.sysid.png'));plt.close(fig)
    path.with_suffix('.sysid.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2))
    return result

if __name__ == '__main__':
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument('csv',type=Path)
    analyze(parser.parse_args().csv)
