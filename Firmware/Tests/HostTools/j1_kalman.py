"""Analyze real 20 ms telemetry and optional native 1 ms MCU trace.
Same-encoder windows and nominal model are comparison references, not ground truth.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import struct
import time

RAD = -2*math.pi/7445
TRACE_FIELDS=('index','time_ms','relative_count','applied','theta_hat','omega_hat','delta','status')
VELOCITY_TRACE_FIELDS=TRACE_FIELDS+('omega_ref','i_term','requested','control_flags')
POSITION_TRACE_FIELDS=VELOCITY_TRACE_FIELDS+('outer_request','outer_updates')

class TraceCancelled(RuntimeError):
    pass


def dump_trace(bench, token, destination, *, total_timeout=60.0, progress_timeout=2.0, velocity=False, position=False):
    """Count/index protocol; no END frame exists or is awaited.

    1000 single-row replies share UART bandwidth with 20 ms telemetry. The
    existing request retries remain bounded; deadlines also bound the whole
    transfer and time since the last accepted row (telemetry is not progress).
    """
    from j1_smoke import console_stop
    start = time.monotonic(); last_progress = start; typed = []
    meta = dict(complete=False, received=0, phase='metadata', error=None,
                total_timeout_s=total_timeout, progress_timeout_s=progress_timeout)
    fields=POSITION_TRACE_FIELDS if position else VELOCITY_TRACE_FIELDS if velocity else TRACE_FIELDS
    if position:total_timeout=max(total_timeout,180.0);meta['total_timeout_s']=total_timeout
    meta['record_format']='position56' if position else 'velocity48' if velocity else 'kalman32'
    trace_path = destination.with_suffix('.trace.csv')
    json_path = destination.with_suffix('.trace.json')

    def poll():
        if console_stop(typed):
            bench.stop()
            raise TraceCancelled('STOP requested during trace transfer')
        now = time.monotonic()
        if now - start >= total_timeout:
            raise TimeoutError('Trace total transfer timeout')
        if now - last_progress >= progress_timeout:
            raise TimeoutError('Trace timeout: no accepted sample progress')

    def request(msg, expected, payload):
        poll()
        return bench.request(msg, expected, payload,
                             deadline=min(start+total_timeout, last_progress+progress_timeout), poll=poll)

    print('[TRACE] Reading metadata...', flush=True)
    try:
        with trace_path.open('w', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, fields); writer.writeheader(); stream.flush()
            payload = request(0x6A, 0xB2, token)
            if len(payload) != 36: raise ValueError('Invalid trace metadata length')
            count, capacity, truncated, window, missed, invalid, cycles, sa, r = struct.unpack('<IIIIIIIff', payload)
            meta.update(samples=count, capacity=capacity, truncated=truncated, window=window,
                        missed_ticks=missed, invalid_count=invalid, max_estimator_cycles=cycles, sa=sa if math.isfinite(sa) else None, r=r if math.isfinite(r) else None)
            if not 0 < count <= capacity == 1000 or window not in (1,2,3):
                raise ValueError('Invalid trace bounds/window or no samples captured')
            if not math.isfinite(sa) or sa < 0 or not math.isfinite(r) or r <= 0:
                raise ValueError('Invalid trace tuning metadata')
            last_progress = time.monotonic(); meta['phase'] = 'receiving'
            print(f'[TRACE] Receiving {count} samples...', flush=True)
            next_progress = 25
            for index in range(count):
                meta['requested_index'] = index
                wire = request(0x69, 0xB1, token+struct.pack('<H',index))
                if len(wire) != (58 if position else 50 if velocity else 34): raise ValueError(f'Invalid trace row length at index {index}')
                values = struct.unpack('<HIqfffiIfffIfI' if position else '<HIqfffiIfffI' if velocity else '<HIqfffiI', wire)
                if values[0] != index: raise ValueError(f'Trace index mismatch: expected {index}, got {values[0]}')
                if not all(math.isfinite(v) for v in (values[3:6]+values[8:11] if velocity else values[3:6])):
                    raise ValueError(f'Non-finite trace values at index {index}')
                writer.writerow(dict(zip(fields, values))); stream.flush()
                meta['received'] += 1; last_progress = time.monotonic()
                percent = meta['received']*100//count
                if percent >= next_progress or meta['received'] == count:
                    print(f"[TRACE] Received {meta['received']}/{count} ({percent}%)", flush=True)
                    next_progress = (percent//25+1)*25
            meta['phase'] = 'verifying'
        # Verify persisted rows after closing the file, not just an in-RAM counter.
        poll()
        with trace_path.open(newline='', encoding='utf-8') as stream:
            actual = 0
            for actual, row in enumerate(csv.DictReader(stream), start=1):
                if int(row['index']) != actual-1: raise ValueError('Saved trace indices are not contiguous')
        if actual != count or meta['received'] != count: raise ValueError('Saved trace sample count mismatch')
        poll()
        meta.update(complete=True, phase='verified', verified_rows=actual,
                    verification='Frame CRC and SEQ, payload size, indices and saved CSV row count')
        print('[TRACE] Transfer verified.', flush=True)
    except (Exception, KeyboardInterrupt) as exc:
        meta.update(error=f'{type(exc).__name__}: {exc}' if not isinstance(exc,KeyboardInterrupt) else 'KeyboardInterrupt: Ctrl+C during trace transfer',
                    phase='cancelled' if isinstance(exc,(KeyboardInterrupt,TraceCancelled)) else 'failed')
        print(f"[TRACE] {meta['phase'].capitalize()}: {meta['error']}; received {meta['received']}/{meta.get('samples','?')}. Partial trace retained.", flush=True)
        raise
    finally:
        meta['elapsed_s'] = time.monotonic()-start
        json_path.write_text(json.dumps(meta,indent=2,allow_nan=False),encoding='utf-8')
    return meta


def load_csv(path):
    with path.open(newline='',encoding='utf-8-sig') as stream:
        return [{k:float(v) if v else float('nan') for k,v in row.items()} for row in csv.DictReader(stream)]

def elapsed(rows,origin=None):
    import numpy as np
    if not rows:return np.array([])
    stamps=np.array([int(r['time_ms']) for r in rows],dtype=np.int64)
    dt=np.diff(stamps)%2**32
    offset=0 if origin is None else ((int(stamps[0])-origin)&0xffffffff)
    if offset>=2**31:offset-=2**32
    start=offset/1000
    return np.r_[start,start+np.cumsum(dt)/1000]

def stats(values):
    import numpy as np
    values=np.asarray(values);values=values[np.isfinite(values)]
    if not len(values):return None
    return dict(n=int(len(values)),mean=float(np.mean(values)),std=float(np.std(values)),peak_to_peak=float(np.ptp(values)))

def window_velocity(rows,width_ms):
    import numpy as np
    t=elapsed(rows);count=np.array([r['relative_count'] for r in rows]);out=np.full(len(rows),np.nan)
    # Use actual timestamp differences; no fabricated/upsampled 1 ms samples.
    for i in range(len(rows)):
        j=np.searchsorted(t,t[i]-width_ms/1000+1e-9,side='right')-1
        if j>=0 and j<i and 0<t[i]-t[j]<=width_ms/1000+.0011:
            if ((int(rows[j]['status'])>>8)&255)==9 and ((int(rows[i]['status'])>>8)&255)==11:
                continue  # Existing bench commits a new relative origin at step-on.
            out[i]=RAD*(count[i]-count[j])/(t[i]-t[j])
    return out

def analyze(path,trace_path=None):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rows=load_csv(path)
    if not rows: raise ValueError('Empty telemetry CSV')
    required=('theta_raw','omega_raw_1ms','theta_hat','omega_hat','estimator_status','missed_ticks')
    if any(k not in rows[0] for k in required): raise ValueError('Requires Kalman hardware telemetry; ordinary 20 ms CSV is insufficient')
    origin=int(rows[0]['time_ms']);t=elapsed(rows)
    col=lambda k:np.array([r[k] for r in rows])
    status=col('estimator_status').astype(np.int64);valid=(status&3)==3
    omega=col('omega_hat');omega[~valid]=np.nan
    theta=col('theta_hat');theta[~valid]=np.nan
    raw20=col('omega_rad_s')
    applied=col('applied');on=np.flatnonzero(np.abs(applied)>1e-6)
    metadata_path=path.with_suffix('.step.json')
    metadata=json.loads(metadata_path.read_text()) if metadata_path.exists() else {}
    result=dict(hardware_accuracy_validated=False,reference_warning='Encoder windows share the same encoder; nominal K/tau are not independent truth.',
                session_complete=bool(metadata.get('complete',False)),nominal_K=6.741397,nominal_tau_s=.07293653,
                online=dict(samples=len(rows),period_ms=20,missing_snapshot_intervals=int(np.sum(np.diff(t)>.021)),
                            missed_control_ticks=int(np.max(col('missed_ticks'))),
                            estimator_invalid_count=int(np.max(col('estimator_invalid_count'))),
                            max_estimator_cycles=int(np.max(col('estimator_max_cycles'))),
                            max_estimator_us_at_168MHz=float(np.max(col('estimator_max_cycles'))/168)),
                trace=None)
    steady=np.zeros(len(rows),dtype=bool);start=off=None
    if len(on):
        start=float(t[on[0]]);off=float(t[on[-1]]+.02)
        steady=valid&(t>=max(start+1,off-.5))&(t<off)
    result['steady_online']=dict(kalman=stats(omega[steady]),raw_telemetry_intervals=stats(raw20[steady]))
    result['position_residual_rad']=stats(theta-col('theta_raw'))
    result['rmse_omega_vs_20ms_same_encoder']=float(np.sqrt(np.nanmean((omega-raw20)**2))) if np.any(np.isfinite(omega-raw20)) else None
    residual=theta-col('theta_raw')
    fig,axes=plt.subplots(8,1,figsize=(13,23))
    axes[0].step(t,col('requested'),where='post',label='requested');axes[0].step(t,applied,where='post',label='applied software')
    axes[1].plot(t,col('theta_raw'),label='encoder');axes[1].plot(t,theta,label='Kalman')
    axes[2].plot(t,col('omega_raw_1ms'),'.',label='1 ms derivative snapshots at 20 ms (not full trace)');axes[2].plot(t,omega,label='Kalman snapshots')
    axes[3].plot(t,raw20,label='20 ms actual intervals');axes[3].plot(t,omega,label='Kalman')
    axes[4].plot(t,residual,label='position residual');axes[4].plot(t,col('innovation'),label='innovation')
    for ax in axes[5:7]:ax.plot(t,omega,label='Kalman snapshots');ax.plot(t,raw20,label='20 ms intervals')
    axes[7].plot(t,col('estimator_cycles'),label='estimator DWT cycles');axes[7].plot(t,col('missed_ticks'),label='missed control ticks')
    trace_path=trace_path or path.with_suffix('.trace.csv')
    if trace_path.exists():
        tr=load_csv(trace_path);tm_path=trace_path.with_suffix('.json')
        tm=json.loads(tm_path.read_text()) if tm_path.exists() else {}
        if tr:
            tt=elapsed(tr,origin);ts=np.array([int(r['status']) for r in tr]);tv=(ts&3)==3
            native_dt=np.diff(tt);gaps=int(np.sum(np.abs(native_dt-.001)>1e-6))
            index_errors=sum(int(r['index'])!=i for i,r in enumerate(tr))
            v1=np.array([r['delta']*RAD/.001 for r in tr]);v1[np.r_[False,np.abs(native_dt-.001)>1e-6]]=np.nan
            vh=np.array([r['omega_hat'] for r in tr]);vh[~tv]=np.nan
            v10=window_velocity(tr,10);v20=window_velocity(tr,20)
            axes[2].plot(tt,v1,label='actual MCU 1 ms raw');axes[2].plot(tt,vh,label='actual MCU 1 ms Kalman')
            axes[3].plot(tt,v10,label='10 ms same encoder window');axes[3].plot(tt,v20,label='20 ms same encoder window')
            axes[4].plot(tt,np.array([r['theta_hat']-RAD*r['relative_count'] if good else np.nan for r,good in zip(tr,tv)]),label='trace position residual')
            for ax in axes[5:7]:ax.plot(tt,v1,alpha=.4,label='trace raw');ax.plot(tt,vh,label='trace Kalman');ax.plot(tt,v10,label='trace 10 ms window')
            steady_trace=tv & (tt>=max(start+1,off-.5)) & (tt<off) if start is not None else np.zeros(len(tr),bool)
            trace_result=dict(trace_valid=bool(tm.get('complete') and tm.get('received')==len(tr)==tm.get('samples') and gaps==0 and index_errors==0 and np.all((ts&1)!=0)),samples=len(tr),actual_1ms_intervals=gaps==0,index_errors=index_errors,
                              missing_intervals=gaps,metadata=tm,invalid_samples=int(np.sum((ts&1)==0)),
                              initializing_samples=int(np.sum((ts&2)==0)),
                              steady=dict(raw_1ms=stats(v1[steady_trace]),kalman=stats(vh[steady_trace]),window10ms=stats(v10[steady_trace]),window20ms=stats(v20[steady_trace])),
                              rmse_vs_10ms_same_encoder=float(np.sqrt(np.nanmean((vh-v10)**2))) if np.any(np.isfinite(vh-v10)) else None)
            # Delay estimate against same-encoder 10 ms window over changing portions.
            changing=np.isfinite(v10)&np.isfinite(vh)
            if np.sum(changing)>100 and np.nanstd(v10[changing])>.05:
                errors=[];lags=np.arange(-.05,.0501,.001)
                for lag in lags:
                    ref=np.interp(tt[changing]-lag,tt[np.isfinite(v10)],v10[np.isfinite(v10)],left=np.nan,right=np.nan)
                    errors.append(np.nanmean((vh[changing]-ref)**2))
                trace_result['delay_vs_10ms_window_s']=float(lags[np.nanargmin(errors)])
                trace_result['delay_caveat']='Positive means Kalman lags window reference; window itself has averaging delay; +/-50 ms search.'
            result['trace']=trace_result
    if start is not None:
        axes[5].set_xlim(max(0,start-.1),start+.5);axes[6].set_xlim(max(0,off-.1),off+.8)
        # Require sustained threshold for 100 ms, reported relative to PWM-off.
        ss=result['steady_online']['kalman'];threshold=max(.05,abs(ss['mean'])*.05) if ss else .05
        result['stop_transient']=dict(threshold_rad_s=threshold,time_below_threshold_s=None)
        for i in np.flatnonzero(t>=off):
            end=np.searchsorted(t,t[i]+.1)
            if end<len(t) and np.all(np.isfinite(omega[i:end+1])) and np.all(np.abs(omega[i:end+1])<threshold):
                result['stop_transient']['time_below_threshold_s']=float(t[i]-off);break
    labels=('PWM','Position rad','Velocity rad/s','Window velocity rad/s','Residual rad','Acceleration zoom rad/s','Deceleration zoom rad/s','Diagnostics')
    for ax,label in zip(axes,labels):ax.set_ylabel(label);ax.set_xlabel('MCU elapsed seconds');ax.grid();ax.legend(fontsize=7)
    fig.suptitle('J1 Kalman hardware preparation — same-encoder comparisons are not independent ground truth')
    fig.tight_layout();fig.savefig(path.with_suffix('.kalman.png'));plt.close(fig)
    path.with_suffix('.kalman.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps(result,indent=2,allow_nan=False));return result

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('csv',type=Path);parser.add_argument('--trace',type=Path)
    args=parser.parse_args();analyze(args.csv,args.trace)
