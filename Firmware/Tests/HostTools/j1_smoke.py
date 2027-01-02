"""Explicit-start J1 bench only. Install pyserial and matplotlib. Never auto-starts."""
import argparse
import json
import math
import binascii
import csv
import os
from pathlib import Path
import struct
import sys
import time

from binary_v1 import extract_frames

STATES = ('IDLE', 'FORWARD', 'STOP_1', 'REVERSE', 'STOP_2', 'COMPLETE', 'ABORTED', 'FAULT', 'MEASURING', 'CAL_BASELINE', 'CAL_READY', 'CAL_DRIVE', 'CAL_SETTLE', 'CAL_STABLE', 'CAL_DONE', 'VEL_BASELINE', 'VEL_RAMP', 'VEL_HOLD', 'VEL_DECEL', 'VEL_SETTLE', 'VEL_DONE', 'POSITION_BASELINE', 'POSITION_MOVING', 'POSITION_SETTLE', 'POSITION_DONE', 'POSITION_BRAKING','TRAJECTORY_BASELINE','TRAJECTORY_TRACKING','TRAJECTORY_TERMINAL','TRAJECTORY_SETTLE','TRAJECTORY_DONE')
REASONS = ('OK', 'USER_STOP', 'LINK', 'HEARTBEAT', 'TIMEOUT', 'ENCODER',
           'NO_COUNTS', 'TRAVEL', 'DRIVER', 'TIMING', 'INTERLOCK', 'POSITION', 'NOT_STOPPED', 'COUNTER', 'ESTIMATOR', 'PI', 'POSITION_FINAL')
FIELDS = ('time_ms', 'raw', 'delta', 'accumulated', 'requested', 'applied',
          'state', 'reason', 'cycle', 'driver_status', 'path_counts', 'direction',
          'relative_position_counts', 'cumulative_travel_counts', 'travel_limit_counts', 'position_limit_counts')
WIRE_FIELDS = FIELDS[:11] + ('travel_limit_counts', 'position_limit_counts')
KALMAN_FIELDS = ('theta_raw', 'omega_raw_1ms', 'theta_hat', 'omega_hat', 'estimator_status',
                 'missed_ticks', 'estimator_invalid_count', 'estimator_cycles', 'estimator_max_cycles',
                 'innovation', 'trace_truncated')
VELOCITY_WIRE_FIELDS = ('omega_target','omega_ref','velocity_error','p_term','i_term','u_unsaturated',
                        'control_flags','pi_cycles','pi_max_cycles','control_cycles','control_max_cycles')
VELOCITY_FIELDS = VELOCITY_WIRE_FIELDS + ('saturated','anti_windup','actuator_inhibited','pi_valid','host_pair_drops')
POSITION_FIELDS=('theta_target','position_error','outer_request','outer_limited','outer_updates','arrival_candidate','outer_cycles','outer_max_cycles')
TRAJECTORY_WIRE_FIELDS=('omega_d','alpha_d','omega_cmd','trajectory_elapsed_ms','trajectory_cycles','trajectory_max_cycles')
FF_FIELDS=('u_ff_velocity','u_ff_acceleration','u_ff')
SCURVE_FIELDS=('jerk_d','phase_id','profile_type')
TRAJECTORY_FIELDS=TRAJECTORY_WIRE_FIELDS+('theta_d','rate_limited','velocity_limited')
CONFIG_LIMIT = 30500 * 32  # Technical ceiling, not a mechanical safety rating.


def encode(msg, seq, payload=b''):
    body = bytes((1, msg, seq, len(payload))) + payload
    return b'\xaa\x55' + body + binascii.crc_hqx(body, 0xffff).to_bytes(2, 'little')


def decode_sample(payload):
    if len(payload) not in (68,112):
        raise ValueError('Invalid bench telemetry length')
    row = dict(zip(WIRE_FIELDS, struct.unpack('<IIiqffBBBBIII', payload[:44])))
    row['cycle'], row['path_counts'] = struct.unpack('<QQ', payload[44:60])
    if len(payload) == 112:
        row.update(zip(KALMAN_FIELDS, struct.unpack('<ffffIIIII fI', payload[68:])))
    row['direction'] = (row['delta'] > 0) - (row['delta'] < 0)
    row['relative_position_counts'] = row['accumulated']
    row['cumulative_travel_counts'] = row['path_counts']
    return row


def polarity(rows):
    """Use differences between adjacent snapshots in the same powered phase.
    Sampled delta alone omits 19 of every 20 Control steps; never sum it here.
    """
    totals = {'FORWARD': 0, 'REVERSE': 0}
    for before, after in zip(rows, rows[1:]):
        state = after['state']
        if state == before['state'] and state in (1, 3) and before['applied'] * after['applied'] > 0:
            totals[STATES[state]] += after['relative_position_counts'] - before['relative_position_counts']
    return totals


def summarize(rows, turns=None):
    if not rows:
        return
    if turns is not None:
        measured = [r for r in rows if r['state'] == 8]
        if not measured or rows[-1]['state'] != 6 or rows[-1]['reason'] != 1:
            print('Calibration incomplete: finish marked turns and STOP normally; no CPR candidate accepted.')
            return
        net = rows[-1]['relative_position_counts']
        if net == 0:
            print('Calibration incomplete: zero net count; no CPR candidate accepted.')
            return
        print(f'Encoder calibration candidate: signed count={net}, travel={rows[-1]["cumulative_travel_counts"]}, '
              f'user-declared output turns={turns}, counts/output-rev={abs(net) / turns:.3f}. '
              'Verify physical shaft marks and repeat in each direction. No CPR/sign saved or applied.')
    else:
        for phase, net in polarity(rows).items():
            print(f'Observed polarity {phase}: net sampled displacement={net:+} counts; no sign correction applied.')


def console_stop(buffer):
    """Poll console without blocking the heartbeat or leaving a stdin thread."""
    if os.name == 'nt':
        import msvcrt
        while msvcrt.kbhit():
            key = msvcrt.getwch()
            if key == '\x03':
                raise KeyboardInterrupt
            if key in '\r\n':
                text = ''.join(buffer).strip().upper()
                buffer.clear()
                if text == 'STOP':
                    return True
            elif key == '\b':
                if buffer:
                    buffer.pop()
            elif key.isprintable():
                buffer.append(key)
    else:
        import select
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.readline().strip().upper() == 'STOP'
    return False


class Bench:
    def __init__(self, port, seq):
        self.port, self.seq = port, seq
        self.buffer = bytearray()
        self.rows = []
        self.writer = None
        self.stream = None
        self.received = 0
        self.last_hb = 0.0
        self.velocity_mode = False
        self.position_mode = False
        self.trajectory_mode = False
        self.scurve_mode = False
        self.model_ff = False
        self.pending_snapshots = {}
        self.pair_drops = 0

    def heartbeat(self):
        if time.monotonic() - self.last_hb >= 0.1:
            self.port.write(encode(0x50, 0))
            self.last_hb = time.monotonic()

    def deliver(self, row):
        self.received += 1
        self.rows[:] = [row]
        if self.writer:
            self.writer.writerow(row)
            self.stream.flush()

    def pair_snapshot(self, stamp, key, value):
        pair = self.pending_snapshots.setdefault(stamp,{})
        pair[key] = value
        if 'base' in pair and 'velocity' in pair:
            row = dict(pair['base']);row.update(pair['velocity']);del self.pending_snapshots[stamp]
            for old in list(self.pending_snapshots):
                if 0 < ((stamp-old)&0xffffffff) < 2**31:
                    del self.pending_snapshots[old];self.pair_drops += 1
            row['host_pair_drops'] = self.pair_drops
            self.deliver(row)
        while len(self.pending_snapshots)>8:
            del self.pending_snapshots[next(iter(self.pending_snapshots))];self.pair_drops += 1

    def read(self):
        self.buffer.extend(self.port.read(512))
        frames = extract_frames(self.buffer)
        for f in frames:
            if f[3] == 0x92:
                row = decode_sample(f[6:-2])
                if self.velocity_mode:self.pair_snapshot(row['time_ms'],'base',row)
                else:self.deliver(row)
            elif f[3] == 0x93 and self.velocity_mode:
                if len(f[6:-2])!=(128 if self.model_ff else 116 if self.scurve_mode else 104 if self.trajectory_mode else 80 if self.position_mode else 48):raise ValueError('Invalid velocity snapshot length')
                values=struct.unpack('<IffffffIIIIIffffIIIIfffIIIfIIfff' if self.model_ff else '<IffffffIIIIIffffIIIIfffIIIfII' if self.scurve_mode else '<IffffffIIIIIffffIIIIfffIII' if self.trajectory_mode else '<IffffffIIIIIffffIIII' if self.position_mode else '<IffffffIIIII',f[6:-2]);row=dict(zip(VELOCITY_WIRE_FIELDS,values[1:12]))
                if self.position_mode:row.update(zip(POSITION_FIELDS,values[12:20]))
                if self.trajectory_mode:
                    row.update(zip(TRAJECTORY_WIRE_FIELDS,values[20:26]));row.update(theta_d=row['theta_target'],rate_limited=int(bool(row['control_flags']&64)),velocity_limited=int(bool(row['control_flags']&128)))
                if self.scurve_mode:
                    row.update(zip(SCURVE_FIELDS,values[26:29]))
                    if row['profile_type']!=2 or not 0<=row['phase_id']<=8:raise ValueError('Invalid S-curve profile/phase ID')
                if self.model_ff:row.update(zip(FF_FIELDS,values[29:]))
                for bit,name in enumerate(('saturated','anti_windup','actuator_inhibited','pi_valid')):
                    row[name]=int(bool(row['control_flags']&(1<<bit)))
                self.pair_snapshot(values[0],'velocity',row)
        return frames

    def request(self, msg, expected, payload=b'', *, deadline=None, poll=None):
        wire = encode(msg, self.seq, payload)
        # Exact-byte retries reuse firmware sequence cache; no new START.
        for _ in range(3):
            if deadline is not None and time.monotonic() >= deadline:
                raise TimeoutError(f'Request deadline exceeded for {msg:#x}, SEQ={self.seq}')
            if poll is not None:
                poll()
            self.port.write(wire)
            attempt_deadline = time.monotonic() + 0.1
            if deadline is not None:
                attempt_deadline = min(attempt_deadline, deadline)
            while time.monotonic() < attempt_deadline:
                if poll is not None:
                    poll()
                self.heartbeat()
                for f in self.read():
                    if f[4] != self.seq:
                        continue
                    if f[3] == 0x81:
                        raise RuntimeError(f'NACK {f[6:-2].hex()}; next/retained SEQ={self.seq}')
                    if f[3] == expected:
                        if expected == 0x80 and f[6:-2] != bytes((msg, 0)):
                            raise RuntimeError('Invalid ACK')
                        self.seq = (self.seq + 1) & 255
                        return f[6:-2]
        raise TimeoutError(f'No response to {msg:#x}, SEQ={self.seq}; do not start again blindly')

    def stop(self):
        # STOP bypasses normal sequence checks and pending commands.
        self.port.write(encode(0x40, self.seq))


def save(rows, destination):
    with destination.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    if not rows:
        print(f'CSV {destination}: no samples received')
        return
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    x = [r['time_ms'] - rows[0]['time_ms'] for r in rows]
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(10, 10))
    axes[0].step(x, [r['requested'] for r in rows], label='Requested', where='post')
    axes[0].step(x, [r['applied'] for r in rows], label='Applied software', where='post')
    axes[0].set_ylabel('PWM duty'); axes[0].legend(); axes[0].grid()
    axes[1].plot(x, [r['relative_position_counts'] for r in rows])
    axes[1].set_ylabel('Relative position (counts)'); axes[1].grid()
    axes[2].plot(x, [r['cumulative_travel_counts'] for r in rows])
    axes[2].set_ylabel('Cumulative travel (counts)'); axes[2].grid()
    axes[3].plot(x, [r['delta'] for r in rows])
    axes[3].set_ylabel('Delta counts / MCU step'); axes[3].set_xlabel('MCU elapsed ms'); axes[3].grid()
    fig.tight_layout(); fig.savefig(destination.with_suffix('.png')); plt.close(fig)
    print(f'Saved {destination} and {destination.with_suffix(".png")}')


def plot_csv(destination):
    # Two streaming passes keep at most ~5000 points, including the final row.
    with destination.open(newline='', encoding='utf-8') as stream:
        count = sum(1 for _ in csv.DictReader(stream))
    stride = max(1, (count + 4998) // 4999)
    rows = []; previous = None; elapsed = 0
    with destination.open(newline='', encoding='utf-8') as stream:
        for index, row in enumerate(csv.DictReader(stream)):
            row = {key: float(value) if key in ('requested', 'applied') else int(value) for key, value in row.items()}
            stamp = row['time_ms']
            if previous is not None:
                elapsed += (stamp - previous) & 0xffffffff
            previous = stamp
            if index % stride == 0 or index == count - 1:
                row['time_ms'] = elapsed
                rows.append(row)
    # save() also writes CSV; use a separate plot staging path to preserve full log.
    staging = destination.with_suffix('.plot.csv')
    save(rows, staging)
    staging.unlink()
    if rows:
        staging.with_suffix('.png').replace(destination.with_suffix('.png'))


def console_line(buffer):
    if os.name == 'nt':
        import msvcrt
        while msvcrt.kbhit():
            key = msvcrt.getwch()
            if key == '\x03':
                raise KeyboardInterrupt
            if key in '\r\n':
                line = ''.join(buffer).strip().upper(); buffer.clear(); return line
            if key == '\b':
                if buffer: buffer.pop()
            elif key.isprintable() and len(buffer) < 80:
                buffer.append(key)
    else:
        import select
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.readline().strip().upper()
    return None


def active_session(bench, args, token):
    print('Detached, securely mounted motor ONLY; supervised. PWM limited to +/-15%.')
    print(f'Run ceiling {args.run_ms} ms; whole session 180 s; travel {args.travel_limit}, position +/-{args.position_limit} counts.')
    if input('Type ARM ACTIVE J1 to measure the stationary baseline: ').strip() != 'ARM ACTIVE J1':
        return
    args.csv.parent.mkdir(parents=True, exist_ok=True)
    completed = False; final = None; initial = None; previous_state = None
    try:
        with args.csv.open('w', newline='', encoding='utf-8') as stream:
            bench.stream = stream; bench.writer = csv.DictWriter(stream, FIELDS)
            bench.writer.writeheader(); stream.flush()
            try:
                bench.heartbeat()
                bench.request(0x63, 0x80, token + struct.pack('<fII', args.pwm / 100, args.travel_limit, args.position_limit))
                print('Commands: START (one direction), STOP, JOG <1..200 ms> (same direction, max 20), DONE (accept aligned stable endpoint).')
                seen = -1; last_seen = time.monotonic(); deadline = last_seen + 185; typed = []
                while time.monotonic() < deadline:
                    bench.heartbeat(); bench.read()
                    if bench.received != seen and bench.rows:
                        seen = bench.received; last_seen = time.monotonic(); final = bench.rows[-1]
                        state = final['state']
                        print(f"{final['time_ms']} {STATES[state]} raw={final['raw']} relative={final['accumulated']:+} PWM={final['applied']:+.3f} reason={REASONS[final['reason']]}")
                        if state == 10 and initial is None: initial = dict(final)
                        if state == 7: raise RuntimeError('Calibration fault; result invalid')
                        if state == 14: completed = True; break
                        if state != previous_state and state == 13:
                            print('Stable endpoint including coast. Use same-direction JOG to reach the mark, or DONE.')
                        previous_state = state
                    if time.monotonic() - last_seen > .3: raise TimeoutError('Calibration telemetry missing')
                    try: command = console_line(typed)
                    except KeyboardInterrupt: command = 'STOP'
                    if command == 'STOP': bench.stop()
                    elif command == 'START': bench.request(0x64, 0x80, token + struct.pack('<I', args.run_ms))
                    elif command and command.startswith('JOG '):
                        try: duration = int(command.split()[1])
                        except (ValueError, IndexError): print('Use JOG 1..200'); continue
                        if not 1 <= duration <= 200: print('Use JOG 1..200'); continue
                        bench.request(0x65, 0x80, token + struct.pack('<I', duration))
                    elif command == 'DONE': bench.request(0x66, 0x80, token)
                else: raise TimeoutError('Calibration session expired')
            finally:
                bench.stop()
                end = time.monotonic() + .2
                while time.monotonic() < end: bench.read()
                bench.writer = None
    finally:
        bench.writer = None
        plot_csv(args.csv)
        result = dict(valid=False, pwm_percent=args.pwm, initial=initial, final=final,
                      csv=str(args.csv), applied_to_robot=False)
        if completed and initial and final:
            try:
                turns = float(input('Actual NET output turns from initial mark to final mark (positive magnitude): '))
                if not math.isfinite(turns) or turns <= 0 or not final['accumulated']: raise ValueError()
                result.update(valid=True, actual_turns=turns, relative_count=final['accumulated'],
                              cpr=abs(final['accumulated']) / turns,
                              encoder_polarity=1 if final['accumulated'] > 0 else -1)
                print(f"CPR candidate={result['cpr']:.6f}; signed counts={final['accumulated']:+}. No configuration applied.")
            except (ValueError, KeyboardInterrupt, EOFError): print('Invalid/incomplete turn count; no CPR accepted.')
        args.csv.with_suffix('.calibration.json').write_text(json.dumps(result, indent=2), encoding='utf-8')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('port', nargs='?')
    p.add_argument('--seq', type=int, default=0, help='next normal MCU sequence, 0..255')
    p.add_argument('--ping-only', action='store_true')
    p.add_argument('--cycles', type=int, default=10, help='complete forward/stop/reverse/stop cycles (1..10, default 10)')
    p.add_argument('--position-control', action='store_true')
    p.add_argument('--quintic-trajectory', action='store_true')
    p.add_argument('--s-curve-trajectory', action='store_true')
    p.add_argument('--model-feedforward', action='store_true', help='bench-only nominal motor inverse FF; reverse PWM inhibited')
    p.add_argument('--cruise-velocity', type=float, default=.4)
    p.add_argument('--profile-accel', type=float, default=2)
    p.add_argument('--profile-jerk', type=float, default=40)
    p.add_argument('--trajectory-duration-ms', type=int, default=2000)
    p.add_argument('--trajectory-trace', action='store_true')
    p.add_argument('--trajectory-trace-window', choices=['startup','approach','stop'], default='approach')
    p.add_argument('--target-position', type=float, default=.5)
    p.add_argument('--position-kp', type=float, default=None)
    p.add_argument('--min-moving-velocity', type=float, default=.2)
    p.add_argument('--braking-distance', type=float, default=.012, help='experimental anchor at 0.2 rad/s, 0.012..0.1 rad')
    p.add_argument('--velocity-limit', type=float, default=.6)
    p.add_argument('--position-tolerance', type=float, default=.01)
    p.add_argument('--arrival-velocity', type=float, default=.05)
    p.add_argument('--position-timeout-ms', type=int, default=10000)
    p.add_argument('--position-trace', action='store_true')
    p.add_argument('--position-trace-window', choices=['startup','approach','stop'], default='startup')
    p.add_argument('--velocity-control', action='store_true')
    p.add_argument('--target-omega', type=float, default=.6)
    p.add_argument('--kp', type=float, default=None)
    p.add_argument('--ki', type=float, default=None)
    p.add_argument('--hold-ms', type=int, default=2000)
    p.add_argument('--accel-limit', type=float, default=2.0)
    p.add_argument('--pwm-limit', type=float, default=15)
    p.add_argument('--velocity-trace', action='store_true')
    p.add_argument('--velocity-trace-window', choices=['startup','steady','stop'], default='startup')
    p.add_argument('--kalman', action='store_true')
    p.add_argument('--kalman-sa', type=float, default=.1)
    p.add_argument('--kalman-r', type=float, default=5.93538762e-8)
    p.add_argument('--kalman-trace', action='store_true')
    p.add_argument('--kalman-trace-window', choices=['startup','steady','stop'], default='startup')
    p.add_argument('--step-response', action='store_true')
    p.add_argument('--step-ms', type=int, default=2000)
    p.add_argument('--active-calibration', action='store_true')
    p.add_argument('--pwm', type=float, default=15, help='signed calibration PWM percent, nonzero +/-15 maximum')
    p.add_argument('--run-ms', type=int, default=10000, help='active calibration drive ceiling 1..60000 ms')
    p.add_argument('--continuous', action='store_true')
    p.add_argument('--stop-ms', type=int, default=500)
    p.add_argument('--forward-ms', type=int, default=1000, help='forward duration in ms (default 1000)')
    p.add_argument('--reverse-ms', type=int, default=1000, help='reverse duration in ms (default 1000)')
    p.add_argument('--travel-limit', type=int, default=256, help='confirmed safe cumulative travel counts per START (default 256)')
    p.add_argument('--position-limit', type=int, default=256, help='confirmed safe absolute relative position counts (default 256)')
    p.add_argument('--encoder-calibration', action='store_true', help='passive encoder measurement; motor must be unpowered, turn marked output shaft by hand')
    p.add_argument('--turns', type=int, default=1, help='physically marked full output shaft turns for passive calibration')
    p.add_argument('--duration', type=float, default=60, help='passive measurement host deadline in seconds (1..60); STOP at the mark')
    p.add_argument('--csv', type=Path, default=Path(time.strftime('j1_%Y%m%d_%H%M%S.csv')))
    args = p.parse_args()
    if args.position_kp is None:args.position_kp=3 if args.quintic_trajectory or args.s_curve_trajectory else 2
    if args.kp is None:args.kp=.18032 if args.position_control or args.quintic_trajectory or args.s_curve_trajectory else .09016
    if args.ki is None:args.ki=2.47229 if args.position_control or args.quintic_trajectory or args.s_curve_trajectory else 1.23614
    if not 0 <= args.seq <= 255:
        p.error('seq must be 0..255')
    if not 1 <= args.cycles <= 10:
        p.error('cycles must be 1..10')
    if not all(1 <= value <= CONFIG_LIMIT for value in (args.travel_limit, args.position_limit)):
        p.error(f'both count limits must be 1..{CONFIG_LIMIT}; zero never disables protection')
    if not 1 <= args.turns <= 1000 or not 1 <= args.duration <= 60:
        p.error('turns must be 1..1000 and duration 1..60 seconds')
    if not args.continuous and not args.encoder_calibration and (args.forward_ms < 1 or args.reverse_ms < 1 or args.cycles * (args.forward_ms + args.reverse_ms + 2 * args.stop_ms) >= 30500):
        p.error('drive durations must be positive and total cycle time must be below 30500 ms')
    if args.continuous and args.encoder_calibration:
        p.error('continuous and calibration are mutually exclusive')
    if not 500 <= args.stop_ms <= 60000 or not all(1 <= v <= 30500 for v in (args.forward_ms, args.reverse_ms)):
        p.error('stop-ms must be 500..60000; drive times 1..30500')
    if sum((args.active_calibration,args.continuous,args.encoder_calibration,args.step_response,args.velocity_control,args.position_control,args.quintic_trajectory,args.s_curve_trajectory)) > 1:
        p.error('choose only one calibration/continuous mode')
    if not math.isfinite(args.pwm) or not 0 < abs(args.pwm) <= 15 or not 1 <= args.run_ms <= 60000:
        p.error('PWM must be nonzero +/-15 percent; run-ms 1..60000')
    if not 1 <= args.step_ms <= 60000:
        p.error('step-ms must be 1..60000')
    if args.model_feedforward and not args.s_curve_trajectory:p.error('--model-feedforward requires --s-curve-trajectory')
    if args.s_curve_trajectory:
        from j1_scurve import validate_config
        try:validate_config(args)
        except ValueError as exc:p.error(str(exc))
        args.kalman=True
    if args.quintic_trajectory:
        from j1_trajectory import validate_config
        try:validate_config(args)
        except ValueError as exc:p.error(str(exc))
        args.kalman=True
    if args.trajectory_trace and not (args.quintic_trajectory or args.s_curve_trajectory):p.error('--trajectory-trace requires --quintic-trajectory')
    if args.position_control:
        from j1_position import validate_config
        try:validate_config(args)
        except ValueError as exc:p.error(str(exc))
        args.kalman=True
    if args.position_trace and not args.position_control:p.error('--position-trace requires --position-control')
    if args.velocity_control:
        from j1_velocity import validate_config
        try:validate_config(args)
        except ValueError as exc:p.error(str(exc))
        args.kalman=True
    if args.velocity_trace and not args.velocity_control:
        p.error('--velocity-trace requires --velocity-control')
    if args.kalman and not (args.step_response or args.velocity_control or args.position_control or args.quintic_trajectory or args.s_curve_trajectory):
        p.error('--kalman requires --step-response')
    if args.kalman_trace and not args.kalman:
        p.error('--kalman-trace requires --kalman')
    if not math.isfinite(args.kalman_sa) or args.kalman_sa < 0 or not math.isfinite(args.kalman_r) or args.kalman_r <= 0:
        p.error('Kalman Sa must be finite >=0 and R finite >0')
    import serial
    if not args.port:
        from serial.tools import list_ports
        print('\n'.join(f'{item.device}: {item.description}' for item in list_ports.comports()))
        args.port = input('COM port: ').strip()
    armed = False
    bench = None
    step_result = None
    serial_closed = False
    try:
        with serial.Serial(args.port, 115200, bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
                           stopbits=serial.STOPBITS_ONE, timeout=0.01, write_timeout=0.1,
                           rtscts=False, dsrdtr=False) as port:
            bench = Bench(port, args.seq)
            try:
                if bench.request(1, 0x82) != b'':
                    raise RuntimeError('Invalid PONG')
                print(f'PING/PONG verified. Next normal SEQ={bench.seq}')
                if args.ping_only:
                    return
                probe = bench.request(0x60, 0xb0)
                if len(probe) != 31 or probe[:5] not in (b'J1B12',b'J1B13',b'J1B14',b'J1B15'):
                    raise RuntimeError('Requires configurable J1 bench firmware (J1B12)')
                if args.quintic_trajectory and probe[:5] not in (b'J1B13',b'J1B14',b'J1B15'):raise RuntimeError('Quintic tracking requires J1B13 firmware')
                if args.s_curve_trajectory and probe[:5] not in (b'J1B14',b'J1B15'):raise RuntimeError('S-curve requires J1B14 firmware')
                if args.model_feedforward and probe[:5]!=b'J1B15':raise RuntimeError('Model feedforward requires J1B15')
                maximum, default, timeout_ms, limit_cap, default_travel, default_position, measure_ms = struct.unpack('<BBIIIII', probe[9:])
                if not 1 <= default <= maximum <= 10 or not 30000 <= timeout_ms <= 30500:
                    raise RuntimeError('Invalid bench capabilities')
                if args.cycles > maximum:
                    raise RuntimeError(f'Firmware permits at most {maximum} cycles')
                if limit_cap != CONFIG_LIMIT or (default_travel, default_position) != (256, 256) or measure_ms != 60500:
                    raise RuntimeError('Invalid count-limit/measurement capabilities')
                if args.step_response or args.velocity_control or args.position_control or args.quintic_trajectory or args.s_curve_trajectory:
                    from j1_sysid import run_step
                    step_result = run_step(bench, args, probe[5:9])
                else:
                    if args.active_calibration:
                        active_session(bench, args, probe[5:9])
                        return
                    if args.encoder_calibration:
                        print(f'Passive encoder measurement. MCU timeout {measure_ms} ms. PWM disabled; '
                              'motor-test travel/position limits do not truncate unpowered hand measurements.')
                    elif args.continuous:
                        print(f'Continuous +/-15%, forward {args.forward_ms} ms, reverse {args.reverse_ms} ms, stops {args.stop_ms} ms; no total runtime or travel limits.')
                    else:
                        print(f'Bench verified. {args.cycles} cycles, +/-15%, {args.forward_ms} ms forward, {args.reverse_ms} ms reverse, {args.stop_ms} ms stops; '
                              f'MCU timeout {timeout_ms} ms, travel limit {args.travel_limit}, relative position +/-{args.position_limit} counts.')
                    confirmation = 'CONTINUOUS FREE SHAFT J1' if args.continuous else 'MEASURE J1' if args.encoder_calibration else 'START J1'
                    prompt = ('Motor power OFF. Mark output shaft; turn by hand in one direction, then STOP at the same mark. '
                              'Passive measurement never enables PWM. ' if args.encoder_calibration else
                              'Secure unloaded J1; use only confirmed safe limits; keep motor power cutoff reachable. ')
                    if args.continuous:
                        prompt = 'Detached motor with freely rotating shaft ONLY; never attached to robot. Travel/position/cycle/run-time limits disabled. '
                    if input(f'{prompt}Type {confirmation}: ').strip() != confirmation:
                        print('Cancelled; no START sent.')
                        return
                    bench.last_hb = 0
                    bench.heartbeat()
                    args.csv.parent.mkdir(parents=True, exist_ok=True)
                    bench.stream = args.csv.open('w', newline='', encoding='utf-8')
                    bench.writer = csv.DictWriter(bench.stream, FIELDS)
                    bench.writer.writeheader(); bench.stream.flush()
                    armed = True  # STOP even if START ACK is lost.
                    if args.encoder_calibration:
                        bench.request(0x62, 0x80, probe[5:9])
                    else:
                        bench.request(0x61, 0x80, probe[5:9] + struct.pack('<BIIIIIB', args.cycles, args.travel_limit, args.position_limit, args.forward_ms, args.reverse_ms, args.stop_ms, int(args.continuous)))
                    print('Running. Ctrl+C or type STOP then Enter to stop.')

                    typed = []
                    budget = args.duration if args.encoder_calibration else timeout_ms / 1000 + 2
                    deadline, last_seen, displayed = time.monotonic() + budget, time.monotonic(), 0
                    while args.continuous or time.monotonic() < deadline:
                        if console_stop(typed):
                            bench.stop()
                            break
                        bench.heartbeat()
                        bench.read()
                        if bench.received != displayed:
                            displayed = bench.received; last_seen = time.monotonic(); r = bench.rows[-1]
                            print(f"{r['time_ms']:8} {STATES[r['state']]:8} PWM={r['applied']:+.2f} "
                                  f"completed={r['cycle']} "
                                  f"raw={r['raw']} delta={r['delta']:+} position={r['relative_position_counts']:+} travel={r['cumulative_travel_counts']} "
                                  f"reason={REASONS[r['reason']]}")
                            if r['state'] in (5, 6, 7):
                                break
                        if time.monotonic() - last_seen > 0.3:
                            raise TimeoutError('Bench telemetry missing for 300 ms')
                    else:
                        raise TimeoutError('Host test deadline exceeded')
            finally:
                if armed:
                    try:
                        bench.stop()
                        # Keep reading briefly for STOP confirmation and final telemetry.
                        end = time.monotonic() + 0.15
                        while time.monotonic() < end:
                            bench.read()
                    except (serial.SerialException, OSError) as exc:
                        print(f'STOP could not be delivered: {exc}. Cut motor power; firmware heartbeat timeout is 500 ms.')
                print(f'Next normal SEQ={bench.seq}; reconnect never starts a test. Reset MCU to re-arm after a test.')
                if step_result is not None:
                    print('[SESSION] Closing serial port...', flush=True)
        serial_closed = True
        if step_result is not None:
            return 0 if step_result['outcome'] == 'completed' else 1
    except KeyboardInterrupt:
        print('STOP requested by Ctrl+C')
        if step_result is not None:
            step_result.update(outcome='cancelled', complete=False, phase='serial_close', error='Ctrl+C during serial closure')
            return 1
    except Exception as exc:
        if step_result is None:
            raise
        step_result.update(outcome='failed', complete=False, phase='serial_close', error=f'{type(exc).__name__}: {exc}')
        print(f'[SESSION] Serial close failed: {exc}', flush=True)
        return 1
    finally:
        # The serial context manager has already exited before this outer finally.
        if step_result is not None:
            label = {'completed':'Completed','cancelled':'Cancelled','failed':'Failed'}[step_result['outcome']]
            step_result['serial_closed'] = serial_closed
            if step_result.get('started',True):
                args.csv.with_suffix('.scurve.session.json' if args.s_curve_trajectory else '.trajectory.session.json' if args.quintic_trajectory else '.position.session.json' if args.position_control else '.velocity.session.json' if args.velocity_control else '.step.json').write_text(json.dumps(step_result,indent=2),encoding='utf-8')
            print(f'[SESSION] {label}. '+('Serial port closed.' if serial_closed else 'Serial port closure NOT confirmed.'), flush=True)
        if bench is not None and armed:
            bench.stream.close()
            plot_csv(args.csv)


if __name__ == '__main__':
    raise SystemExit(main())
