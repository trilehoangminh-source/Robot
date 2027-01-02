"""Compare two real bench CSVs with matched settings. Does not command a motor."""
import argparse
import json
import math
from pathlib import Path

def compare(baseline,feedforward,out):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from j1_scurve import analyze
    from j1_kalman import load_csv,elapsed
    sessions=[json.loads(p.with_suffix('.scurve.session.json').read_text(encoding='utf-8')) for p in (baseline,feedforward)]
    if sessions[0]['controller'].get('model_feedforward',False) or not sessions[1]['controller'].get('model_feedforward',False):raise ValueError('Requires baseline PI first, optional model FF second')
    keys=('target_position','position_kp','velocity_limit','accel_limit','pwm_limit','position_tolerance','arrival_velocity','cruise_velocity','profile_accel','profile_jerk','travel_limit','position_limit','kp','ki')
    for key in keys:
        if not math.isclose(sessions[0]['controller'][key],sessions[1]['controller'][key],rel_tol=1e-6,abs_tol=1e-8):raise ValueError(f'Unmatched profile/controller/safety setting: {key}')
    for key in ('kalman_sa','kalman_r','cpr','encoder_sign'):
        if not math.isclose(sessions[0][key],sessions[1][key],rel_tol=1e-6):raise ValueError(f'Unmatched {key}')
    metrics=[analyze(p) for p in (baseline,feedforward)]
    fig,axes=plt.subplots(4,1,figsize=(13,13),sharex=True)
    for path,label,session in zip((baseline,feedforward),('baseline PI','PI + nominal FF with reverse PWM inhibition'),sessions):
        rows=load_csv(path);d=session.get('position_diagnostics');origin=d['trajectory_start_ms'] if d and d['flags']&8 else int(rows[0]['time_ms'])
        t=elapsed(rows,origin);col=lambda k:np.array([r[k] for r in rows]);valid=(col('estimator_status').astype(int)&3)==3
        theta=col('theta_hat');theta[~valid]=np.nan;omega=col('omega_hat');omega[~valid]=np.nan
        axes[0].plot(t,theta,label=label);axes[1].plot(t,omega,label=label);axes[2].plot(t,col('applied'),label=label);axes[3].plot(t,col('theta_d')-theta,label=label)
    for ax,name in zip(axes,('Position rad','Velocity rad/s','Applied software PWM','Tracking error rad')):ax.set_ylabel(name);ax.grid();ax.legend();ax.set_xlabel('MCU seconds from committed trajectory start')
    fig.tight_layout();out.parent.mkdir(parents=True,exist_ok=True);fig.savefig(out.with_suffix('.png'));plt.close(fig)
    result=dict(matched_profile=True,hardware_conditions_verified=False,
        full_tracking_metrics_comparable=all(m.get('metrics_scope')=='full_nominal_tracking_window' for m in metrics),
        warning='Configuration matching cannot verify identical voltage, temperature, load or initial mechanics. FF mode additionally inhibits opposite-direction PWM; comparison is not an unconstrained inverse-model experiment.',
        baseline=metrics[0],feedforward=metrics[1])
    out.with_suffix('.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8');return result

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('baseline',type=Path);p.add_argument('feedforward',type=Path);p.add_argument('--out',type=Path,default=Path('build/j1b15_comparison'))
    a=p.parse_args();compare(a.baseline,a.feedforward,a.out)
