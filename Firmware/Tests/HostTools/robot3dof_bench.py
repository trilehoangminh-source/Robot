"""3DOF-B1 Host Bench Tool: Encoder-only (all 3 joints), Single-joint, and Multi-joint with safety gates.

Protocol: Binary V1.0 over USART1 115200 8N1 (no flow control).
Never auto-arms or activates motors without explicit user confirmation.
Hardware_validated always remains False in 3DOF-B1.
"""
from __future__ import annotations

import argparse
import binascii
import csv
import json
import math
import queue
import struct
import sys
import threading
import time
from pathlib import Path

from binary_v1 import extract_frames

# Production V1.0 & 3DOF-B1 bench opcodes
CMD_PING = 0x01
CMD_STOP = 0x40
CMD_HEARTBEAT = 0x50
MSG_ACK = 0x80
MSG_NACK = 0x81
MSG_PONG = 0x82

R3D_CMD_PROBE = 0x72
R3D_CMD_ENCODER_ONLY = 0x73
R3D_CMD_SINGLE_SCURVE = 0x74
R3D_CMD_MULTI_SYNC = 0x75
R3D_CMD_GET_DIAGNOSTICS = 0x76
R3D_CMD_TRACE_META = 0x77
R3D_CMD_TRACE_READ = 0x78
R3D_CMD_ENCODER_DIAG = 0x79
R3D_CMD_POLARITY_PULSE = 0x7A

R3D_MSG_TELEMETRY = 0x94
R3D_MSG_PROBE_REPLY = 0xB5
R3D_MSG_DIAGNOSTICS = 0xB6
R3D_MSG_TRACE_META = 0xB7
R3D_MSG_TRACE_SAMPLE = 0xB8
R3D_MSG_ENCODER_DIAG = 0xB9

STATE_NAMES = {
    0: "IDLE", 1: "ENCODER_ONLY", 2: "BASELINE", 3: "TRACKING",
    4: "TERMINAL", 5: "SETTLE", 6: "DONE", 7: "ABORTED",
    8: "FAULT", 9: "COORDINATED_STOP", 10: "HOLDING", 11: "POLARITY_PULSE",
}
REASON_NAMES = {
    0: "OK", 1: "USER_STOP", 2: "LINK", 3: "HEARTBEAT", 4: "TIMEOUT",
    5: "ENCODER", 6: "NO_COUNTS", 7: "TRAVEL", 8: "DRIVER", 9: "TIMING",
    10: "INTERLOCK", 11: "POSITION", 12: "NOT_STOPPED", 13: "COUNTER",
    14: "ESTIMATOR", 15: "PI", 16: "POSITION_FINAL", 17: "GRAVITY_LOCK",
    18: "SIGN_UNVERIFIED", 19: "COORDINATED_STOP", 20: "LIMIT_SWITCH",
    21: "LOWER_LIMIT", 22: "UPPER_LIMIT", 23: "HOLD_DROP",
}
NACK_NAMES = {
    1: "NACK_UNSUPPORTED", 2: "NACK_LENGTH", 3: "NACK_PARAMETER", 4: "NACK_STATE",
    5: "NACK_NOT_HOMED", 6: "NACK_LIMIT", 7: "NACK_BUFFER_FULL", 8: "NACK_TRAJECTORY",
    9: "NACK_BUSY", 10: "NACK_FAULT", 11: "NACK_NOT_IMPLEMENTED", 12: "NACK_SEQUENCE",
}
REJECT_DETAIL_NAMES = {
    0: "NONE", 1: "NOT_PROBED", 2: "BAD_TOKEN", 3: "UART_LINK", 4: "TICK_OVERRUN",
    5: "MODE_NOT_IDLE", 6: "ALREADY_USED", 7: "PING_NOT_VERIFIED", 8: "BAD_WINDOW",
    9: "NO_HEARTBEAT", 10: "HEARTBEAT_STALE", 11: "ENCODER_NOT_SAMPLED",
    12: "DURATION_RANGE", 13: "GRAVITY_LOCK", 14: "SIGN_UNVERIFIED",
    15: "INVALID_PARAMS", 16: "PLAN_INFEASIBLE", 17: "PREPARE_FAILED",
    18: "TRACE_UNSAFE", 19: "UNSUPPORTED_STATE",
    20: "DIRECTION_FORBIDDEN", 21: "ANGLE_BOUNDS",
}
TERMINAL_STATES = {6, 7, 8, 9}


def encode_frame(msg_id: int, seq: int, payload: bytes = b"") -> bytes:
    if len(payload) > 128:
        raise ValueError("Payload exceeds 128-byte Binary V1.0 limit")
    body = bytes([1, msg_id & 0xFF, seq & 0xFF, len(payload)]) + payload
    crc = binascii.crc_hqx(body, 0xFFFF)
    return b"\xAA\x55" + body + struct.pack("<H", crc)


def decode_frame(raw: bytes) -> tuple[int, int, bytes]:
    return raw[3], raw[4], raw[6:-2]


def decode_probe_reply(payload: bytes) -> dict:
    if len(payload) != 36 or payload[:5] != b"3DFB1":
        raise ValueError(f"Unexpected 3DOF probe reply: len={len(payload)} magic={payload[:5]!r}")
    token, jcnt, hw_val, lock_mask, cpr, trace_cap, max_to, def_tr, def_pos, stack_b = struct.unpack(
        "<IBBBIIIIII", payload[5:36]
    )
    return {
        "magic": "3DFB1",
        "token": token,
        "joint_count": jcnt,
        "hardware_validated": bool(hw_val),
        "lock_mask": lock_mask,
        "locked_joints": [i + 1 for i in range(3) if lock_mask & (1 << i)],
        "default_cpr": cpr,
        "trace_capacity": trace_cap,
        "max_timeout_ms": max_to,
        "default_travel_counts": def_tr,
        "default_position_counts": def_pos,
        "control_stack_bytes": stack_b,
    }


def decode_telemetry(payload: bytes) -> dict:
    if len(payload) != 124:
        raise ValueError(f"Expected 124-byte 3DOF telemetry, got {len(payload)}")
    time_ms, mode, active_mask, fault_joint, fault_reason, limit_mask, lock_mask, dom_phase, hw_val, total_cyc = (
        struct.unpack("<IBBBBBBBBI", payload[:16])
    )
    row = {
        "time_ms": time_ms,
        "mode": mode,
        "active_mask": active_mask,
        "fault_joint": fault_joint,
        "fault_reason": fault_reason,
        "limit_mask": limit_mask,
        "lock_mask": lock_mask,
        "dominant_phase": dom_phase,
        "hardware_validated": hw_val,
        "total_cycles": total_cyc,
    }
    for i in range(3):
        off = 16 + 36 * i
        raw_c, acc, delta, st, rsn, th, om, ref, app, uff, flags = struct.unpack(
            "<IihBBfffffI", payload[off : off + 36]
        )
        p = f"j{i + 1}_"
        row[p + "raw"] = raw_c
        row[p + "accumulated"] = acc
        row[p + "delta"] = delta
        row[p + "state"] = st
        row[p + "reason"] = rsn
        row[p + "theta"] = th
        row[p + "omega"] = om
        row[p + "reference"] = ref
        row[p + "applied"] = app
        row[p + "u_ff"] = uff
        row[p + "flags"] = flags
        row[p + "limit_high"] = int(bool(limit_mask & (1 << i)))
        row[p + "limit_ok"] = int(bool(limit_mask & (1 << (i + 4))))
    return row


def decode_diagnostics(payload: bytes) -> dict:
    if len(payload) not in (124, 128):
        raise ValueError(f"Expected 124- or 128-byte 3DOF diagnostics, got {len(payload)}")
    hdr = struct.unpack("<BBBBBBBBIIIIIIIIIIfII", payload[:60])
    joints = []
    for i in range(3):
        off = 60 + 20 * i
        tot, est, pi_c, inv, lcinv = struct.unpack("<IIIII", payload[off : off + 20])
        joints.append({
            "joint": i + 1,
            "total_max_cycles": tot,
            "est_max_cycles": est,
            "pi_max_cycles": pi_c,
            "invalid_count": inv,
            "lifecycle_invalid_count": lcinv,
        })
    now_ms = struct.unpack("<I", payload[120:124])[0]
    rej_cmd, rej_det, rej_hb = (0, 0, 0)
    if len(payload) == 128:
        rej_cmd, rej_det, rej_hb = struct.unpack("<BBH", payload[124:128])
    return {
        "mode": hdr[0],
        "active_mask": hdr[1],
        "fault_joint": hdr[2],
        "fault_reason": hdr[3],
        "fault_reason_name": REASON_NAMES.get(hdr[3], f"UNKNOWN_{hdr[3]}"),
        "fault_state": hdr[4],
        "lock_mask": hdr[5],
        "limit_mask": hdr[6],
        "hardware_validated": bool(hdr[7]),
        "fault_ms": hdr[8],
        "total_max_cycles": hdr[9],
        "shared_max_cycles": hdr[10],
        "max_wake_latency_cycles": hdr[11],
        "max_jitter_cycles": hdr[12],
        "deadline_misses": hdr[13],
        "notification_overruns": hdr[14],
        "missed_ticks": hdr[15],
        "stack_high_water_words": hdr[16],
        "min_free_heap_bytes": hdr[17],
        "sync_total_s": hdr[18],
        "sync_duration_ms": hdr[19],
        "sync_start_ms": hdr[20],
        "joints": joints,
        "now_ms": now_ms,
        "last_reject_cmd": rej_cmd,
        "last_reject_detail": rej_det,
        "last_reject_detail_name": REJECT_DETAIL_NAMES.get(rej_det, f"UNKNOWN_{rej_det}"),
        "last_reject_hb_age_ms": rej_hb,
    }


def decode_trace_meta(payload: bytes) -> dict:
    if len(payload) != 36:
        raise ValueError(f"Expected 36-byte trace meta, got {len(payload)}")
    vals = struct.unpack("<IIIIIIIII", payload)
    return {
        "count": vals[0],
        "capacity": vals[1],
        "truncated": vals[2],
        "window": vals[3],
        "missed_ticks": vals[4],
        "j1_invalid": vals[5],
        "j2_invalid": vals[6],
        "j3_invalid": vals[7],
        "total_max_cycles": vals[8],
    }


def decode_trace_sample(payload: bytes) -> dict:
    if len(payload) != 70:
        raise ValueError(f"Expected 70-byte trace sample, got {len(payload)}")
    idx, t_ms, mode, s0, s1, s2 = struct.unpack("<HIBBBB", payload[:10])
    row = {
        "index": idx, "time_ms": t_ms, "mode": mode,
        "j1_state": s0, "j2_state": s1, "j3_state": s2,
    }
    for i in range(3):
        off = 10 + 20 * i
        cnt, dlt, flg, th, om, app = struct.unpack("<ihHfff", payload[off : off + 20])
        p = f"j{i + 1}_"
        row[p + "count"] = cnt
        row[p + "delta"] = dlt
        row[p + "flags"] = flg
        row[p + "theta"] = th
        row[p + "omega"] = om
        row[p + "applied"] = app
    return row


def _scurve_min_time(disp: float, cruise: float, accel: float, jerk: float) -> float:
    D = abs(disp)
    if D == 0.0:
        return 0.0
    if cruise <= 0 or accel <= 0 or jerk <= 0 or jerk > 1000:
        raise ValueError("Invalid S-curve parameters")
    if cruise < (accel * accel) / jerk:
        tj = math.sqrt(cruise / jerk)
        th = 0.0
    else:
        tj = accel / jerk
        th = cruise / accel - tj
    ta = 2.0 * tj + th
    tc = D / cruise - ta
    if tc < 0.0:
        tc = 0.0
        if D < 2.0 * (accel ** 3) / (jerk ** 2):
            tj = (D / (2.0 * jerk)) ** (1.0 / 3.0)
            th = 0.0
        else:
            tj = accel / jerk
            peak = 2.0 * accel * D / (math.sqrt((accel * accel) * (tj * tj) + 4.0 * accel * D) + accel * tj)
            th = max(0.0, peak / accel - tj)
    total = 4.0 * tj + 2.0 * th + tc
    if total > 10.0:
        raise ValueError("S-curve exceeds 10 s ceiling")
    return total


def plan_sync_scurve(targets: list[float], cruise: float, accel: float, jerk: float) -> dict:
    if len(targets) != 3:
        raise ValueError("Exactly 3 joint targets required")
    mins = [_scurve_min_time(t, cruise, accel, jerk) for t in targets]
    sync_t = max(mins)
    scales = [1.0 if (m == 0.0 or sync_t == 0.0) else (m / sync_t) for m in mins]
    dur_ms = 0 if sync_t == 0.0 else max(1, math.ceil(sync_t * 1000.0 - 1e-5))
    return {
        "targets": list(targets),
        "min_durations_s": mins,
        "sync_total_s": sync_t,
        "sync_duration_ms": dur_ms,
        "time_scales": scales,
    }


def decode_encoder_diag(payload: bytes) -> dict:
    if len(payload) != 18:
        raise ValueError(f"Expected 18-byte encoder diag, got {len(payload)}")
    j1_raw, j2_raw, j3_raw, enc_mask, lim_pb7, now_ms = struct.unpack("<IIIBBI", payload)
    return {
        "time_ms": now_ms,
        "j1_raw": j1_raw,
        "j2_raw": j2_raw,
        "j3_raw": j3_raw,
        "j1_pa5_a": int(bool(enc_mask & (1 << 0))),
        "j1_pa1_b": int(bool(enc_mask & (1 << 1))),
        "j2_pc6_a": int(bool(enc_mask & (1 << 2))),
        "j2_pc7_b": int(bool(enc_mask & (1 << 3))),
        "j3_pd12_a": int(bool(enc_mask & (1 << 4))),
        "j3_pd13_b": int(bool(enc_mask & (1 << 5))),
        "j1_pe2_limit": int(bool(lim_pb7 & (1 << 0))),
        "j2_pe3_limit": int(bool(lim_pb7 & (1 << 1))),
        "j3_pe4_limit": int(bool(lim_pb7 & (1 << 2))),
        "pb7_high": int(bool(lim_pb7 & (1 << 3))),
        "enc_pin_mask": enc_mask,
        "limit_pb7_mask": lim_pb7,
    }


def build_polarity_pulse_payload(token: int, joint_index: int, pwm_duty: float,
                                 duration_ms: int, max_counts: int) -> bytes:
    return struct.pack("<IBfHH", token, joint_index, pwm_duty, duration_ms, max_counts)


def build_encoder_only_payload(token: int, duration_ms: int, window: int) -> bytes:
    return struct.pack("<IIB", token, duration_ms, window)


def build_single_scurve_payload(
    token: int, joint_index: int, model_ff: bool, window: int, encoder_sign: int,
    target: float, cruise: float, profile_accel: float, profile_jerk: float,
    pos_kp: float, vel_kp: float, vel_ki: float, vel_limit: float, accel_limit: float,
    pwm_limit: float, pos_tol: float, arrival_vel: float,
    travel_limit: int, position_limit: int, timeout_ms: int,
) -> bytes:
    return struct.pack(
        "<IBBBbffffffffffffHHH",
        token, joint_index, 1 if model_ff else 0, window, encoder_sign,
        target, cruise, profile_accel, profile_jerk,
        pos_kp, vel_kp, vel_ki, vel_limit, accel_limit,
        pwm_limit, pos_tol, arrival_vel,
        travel_limit, position_limit, timeout_ms,
    )


def build_multi_sync_payload(
    token: int, joint_mask: int, model_ff: bool, window: int, encoder_signs: list[int],
    targets: list[float], cruise: float, profile_accel: float, profile_jerk: float,
    pos_kp: float, vel_kp: float, vel_ki: float, vel_limit: float, accel_limit: float,
    pwm_limit: float, pos_tol: float, arrival_vel: float,
    travel_limits: list[int], position_limits: list[int], timeout_ms: int,
) -> bytes:
    return struct.pack(
        "<IBBBbbbffffffffffffffHHHHHHH",
        token, joint_mask, 1 if model_ff else 0, window,
        encoder_signs[0], encoder_signs[1], encoder_signs[2],
        targets[0], targets[1], targets[2],
        cruise, profile_accel, profile_jerk,
        pos_kp, vel_kp, vel_ki, vel_limit, accel_limit,
        pwm_limit, pos_tol, arrival_vel,
        travel_limits[0], travel_limits[1], travel_limits[2],
        position_limits[0], position_limits[1], position_limits[2],
        timeout_ms,
    )


class Robot3DOFClient:
    def __init__(self, ser, seq: int = 0, ack_timeout_s: float = 0.25):
        self.ser = ser
        self.seq = seq & 0xFF
        self.ack_timeout_s = ack_timeout_s
        self.rx_buf = bytearray()
        self.telemetry_rows: list[dict] = []

    def _next_seq(self) -> int:
        s = self.seq
        self.seq = (self.seq + 1) & 0xFF
        return s

    def send_heartbeat(self) -> None:
        self.ser.write(encode_frame(CMD_HEARTBEAT, 0, b""))

    def send_stop(self) -> None:
        try:
            self.ser.write(encode_frame(CMD_STOP, self._next_seq(), b""))
        except Exception:
            pass

    def poll_rx(self) -> list[tuple[int, int, bytes]]:
        n = getattr(self.ser, "in_waiting", 0)
        chunk = self.ser.read(max(1, n)) if n else self.ser.read(64)
        if chunk:
            self.rx_buf.extend(chunk)
        out = []
        for raw in extract_frames(self.rx_buf):
            mid, seq, payload = decode_frame(raw)
            if mid == R3D_MSG_TELEMETRY and len(payload) == 124:
                self.telemetry_rows.append(decode_telemetry(payload))
            out.append((mid, seq, payload))
        return out

    def request(self, cmd_id: int, expect_ids: set[int], payload: bytes = b"",
                retries: int = 3, keepalive_hb: bool = False) -> tuple[int, bytes]:
        seq = self._next_seq()
        wire = encode_frame(cmd_id, seq, payload)
        for _ in range(retries):
            if keepalive_hb:
                self.send_heartbeat()
            self.ser.write(wire)
            deadline = time.monotonic() + self.ack_timeout_s
            while time.monotonic() < deadline:
                for mid, rseq, rpay in self.poll_rx():
                    if mid == MSG_NACK and rseq == seq:
                        return mid, rpay
                    if mid in expect_ids and rseq == seq:
                        return mid, rpay
                time.sleep(0.005)
        raise TimeoutError(f"No response to 0x{cmd_id:02X}, SEQ={seq}; do not start again blindly")

    def ping(self) -> float:
        t0 = time.monotonic()
        mid, _ = self.request(CMD_PING, {MSG_PONG})
        if mid != MSG_PONG:
            raise RuntimeError(f"PING rejected: 0x{mid:02X}")
        return (time.monotonic() - t0) * 1000.0

    def probe(self) -> dict:
        mid, payload = self.request(R3D_CMD_PROBE, {R3D_MSG_PROBE_REPLY})
        if mid != R3D_MSG_PROBE_REPLY:
            raise RuntimeError(f"PROBE rejected: 0x{mid:02X} {payload!r}")
        return decode_probe_reply(payload)

    def fetch_diagnostics(self, token: int) -> dict | None:
        mid, payload = self.request(R3D_CMD_GET_DIAGNOSTICS, {R3D_MSG_DIAGNOSTICS}, struct.pack("<I", token))
        if mid != R3D_MSG_DIAGNOSTICS:
            return None
        return decode_diagnostics(payload)

    def fetch_encoder_diag(self, token: int) -> dict | None:
        mid, payload = self.request(R3D_CMD_ENCODER_DIAG, {R3D_MSG_ENCODER_DIAG}, struct.pack("<I", token))
        if mid != R3D_MSG_ENCODER_DIAG:
            return None
        return decode_encoder_diag(payload)

    def fetch_trace(self, token: int) -> tuple[dict | None, list[dict]]:
        mid, payload = self.request(R3D_CMD_TRACE_META, {R3D_MSG_TRACE_META}, struct.pack("<I", token))
        if mid != R3D_MSG_TRACE_META:
            return None, []
        meta = decode_trace_meta(payload)
        rows = []
        for idx in range(meta["count"]):
            rmid, rpay = self.request(R3D_CMD_TRACE_READ, {R3D_MSG_TRACE_SAMPLE}, struct.pack("<IH", token, idx))
            if rmid != R3D_MSG_TRACE_SAMPLE:
                break
            rows.append(decode_trace_sample(rpay))
        return meta, rows


def write_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def plot_3dof_csv(csv_path: Path, png_path: Path) -> bool:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception:
        return False
    with csv_path.open("r", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        return False
    t = [(float(r["time_ms"]) - float(rows[0]["time_ms"])) * 0.001 for r in rows]
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    for i, ax in enumerate(axes):
        j = i + 1
        acc = [int(r[f"j{j}_accumulated"]) for r in rows]
        ax.plot(t, acc, label=f"J{j} accumulated counts")
        ax.set_ylabel(f"J{j} counts")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right")
    axes[-1].set_xlabel("Elapsed (s)")
    fig.suptitle("3DOF-B1 Coherent 3-Joint Session (hardware_validated=false)")
    fig.tight_layout()
    png_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png_path, dpi=120)
    plt.close(fig)
    return True


def _start_stop_listener(stop_q: queue.Queue) -> None:
    def _reader():
        try:
            for line in sys.stdin:
                if line.strip().upper() == "STOP":
                    stop_q.put(True)
                    return
        except Exception:
            pass
    t = threading.Thread(target=_reader, daemon=True)
    t.start()


def _format_nack_with_diag(label: str, rpay: bytes, client: Robot3DOFClient, token: int) -> str:
    cmd_b = rpay[0] if len(rpay) >= 1 else 0
    code_b = rpay[1] if len(rpay) >= 2 else 0
    code_name = NACK_NAMES.get(code_b, f"0x{code_b:02X}")
    detail_str = ""
    try:
        diag = client.fetch_diagnostics(token)
        if diag:
            detail_str = (
                f"; firmware reject_cmd=0x{diag['last_reject_cmd']:02X} "
                f"detail={diag['last_reject_detail_name']}({diag['last_reject_detail']}) "
                f"hb_age_ms={diag['last_reject_hb_age_ms']} lock_mask=0x{diag['lock_mask']:02X}"
            )
    except Exception:
        pass
    return f"{label} rejected: NACK cmd=0x{cmd_b:02X} code=0x{code_b:02X} ({code_name}){detail_str}"


def run_session(args, serial_factory=None, input_fn=input) -> dict:
    if serial_factory is None:
        import serial
        serial_factory = lambda port: serial.Serial(
            port, 115200, bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE, timeout=0.02, write_timeout=0.1,
            rtscts=False, dsrdtr=False,
        )

    ser = serial_factory(args.port)
    client = Robot3DOFClient(ser, seq=args.seq)
    armed = False
    summary = {
        "hardware_validated": False,
        "mode": None,
        "session_complete": False,
        "serial_closed": False,
        "telemetry_rows": 0,
        "probe": None,
        "diagnostics": None,
        "trace_meta": None,
    }
    try:
        rtt_ms = client.ping()
        summary["ping_rtt_ms"] = round(rtt_ms, 3)
        if args.ping_only:
            summary["mode"] = "ping_only"
            summary["session_complete"] = True
            return summary

        probe = client.probe()
        summary["probe"] = probe
        if probe["hardware_validated"]:
            raise RuntimeError("Safety invariant violated: firmware reported hardware_validated=True")

        if args.encoder_diag:
            summary["mode"] = "encoder_diag"
            samples = []
            for k in range(max(1, args.diag_samples)):
                d = client.fetch_encoder_diag(probe["token"])
                if d:
                    samples.append(d)
                if k + 1 < args.diag_samples:
                    time.sleep(max(0.01, args.diag_interval_ms / 1000.0))
            summary["encoder_diag_samples"] = samples
            summary["session_complete"] = len(samples) > 0
            if args.csv and samples:
                csv_path = Path(args.csv)
                write_csv(csv_path, samples)
                csv_path.with_suffix(".session.json").write_text(
                    json.dumps(summary, indent=2), encoding="utf-8"
                )
            return summary

        elif args.polarity_test is not None:
            summary["mode"] = f"polarity_test_j{args.polarity_test}"
            jid = args.polarity_test - 1
            if (probe["lock_mask"] & (1 << jid)) != 0:
                raise RuntimeError(
                    f"BLOCKED: Joint J{args.polarity_test} is gravity-locked by firmware (lock_mask=0x{probe['lock_mask']:02X}). "
                    "Verify TIM3 encoder feedback, mechanical clearance, and power-independent anti-drop catch before unlocking J2."
                )
            duty = args.polarity_pwm / 100.0
            if duty == 0.0 or abs(duty) > 0.15:
                raise RuntimeError("Polarity test PWM must be nonzero and within +/-15%")
            if not (20 <= args.polarity_ms <= 250):
                raise RuntimeError("Polarity test duration must be in 20..250 ms")
            if not (10 <= args.polarity_max_counts <= 200):
                raise RuntimeError("Polarity test max_counts must be in 10..200 counts")
            confirm_expected = f"POLARITY TEST 3DOF J{args.polarity_test}"
            ans = input_fn(
                f"Type '{confirm_expected}' for J{args.polarity_test} micro-pulse "
                f"(duty={args.polarity_pwm}%, {args.polarity_ms} ms, max {args.polarity_max_counts} counts): "
            ).strip()
            if ans != confirm_expected:
                raise RuntimeError("Confirmation mismatch; aborted without pulsing")
            client.send_heartbeat()
            time.sleep(0.02)
            armed = True
            payload = build_polarity_pulse_payload(
                probe["token"], jid, duty, args.polarity_ms, args.polarity_max_counts
            )
            mid, rpay = client.request(R3D_CMD_POLARITY_PULSE, {MSG_ACK}, payload, keepalive_hb=True)
            if mid != MSG_ACK:
                armed = False
                raise RuntimeError(_format_nack_with_diag("Polarity test", rpay, client, probe["token"]))
            wait_limit_s = 3.0
            active_joints = [jid]

        elif args.encoder_only:
            summary["mode"] = "encoder_only"
            confirm_expected = "START ENCODER 3DOF"
            ans = input_fn(f"Type '{confirm_expected}' to start 3-joint encoder-only (ALL PWM DISABLED): ").strip()
            if ans != confirm_expected:
                raise RuntimeError("Confirmation mismatch; aborted without starting")
            # Refresh heartbeat AFTER blocking on user confirmation so MCU sees a fresh
            # heartbeat (<500 ms) at ARM time, matching j1_smoke.py ordering.
            client.send_heartbeat()
            time.sleep(0.02)
            armed = True
            payload = build_encoder_only_payload(probe["token"], args.duration_ms, args.trace_window)
            mid, rpay = client.request(R3D_CMD_ENCODER_ONLY, {MSG_ACK}, payload, keepalive_hb=True)
            if mid != MSG_ACK:
                armed = False
                raise RuntimeError(_format_nack_with_diag("Encoder-only", rpay, client, probe["token"]))
            wait_limit_s = (args.duration_ms / 1000.0) + 5.0
            active_joints = [0, 1, 2]

        elif args.single_joint is not None:
            summary["mode"] = f"single_joint_j{args.single_joint}"
            jid = args.single_joint - 1
            if args.single_joint == 2:
                if args.target <= 0.0:
                    raise RuntimeError(
                        "BLOCKED: J2 is lift-only from q2=0 rad lower mechanical limit; "
                        "downward/zero target (<= 0 rad) and automatic return-to-origin are forbidden."
                    )
                if args.target > 0.25:
                    raise RuntimeError("BLOCKED: J2 lift target exceeds conservative 0.25 rad ceiling.")
            if (probe["lock_mask"] & (1 << jid)) != 0:
                raise RuntimeError(
                    f"BLOCKED: Joint J{args.single_joint} is gravity-locked by firmware (lock_mask=0x{probe['lock_mask']:02X}). "
                    "Do not actuate J2/J3 until TIM3/TIM4 encoder, sign, motor polarity, clearance, and power-independent anti-drop catch are verified."
                )
            sign = args.encoder_sign
            if sign is None:
                sign = -1 if args.single_joint == 1 else 0
            if sign not in (-1, 1):
                raise RuntimeError(
                    f"Verified --encoder-sign (+1 or -1) is explicitly required for J{args.single_joint} "
                    "(never copied from J1)."
                )
            targets = [0.0, 0.0, 0.0]
            targets[jid] = args.target
            plan = plan_sync_scurve(targets, args.cruise_velocity, args.profile_accel, args.profile_jerk)
            summary["host_plan"] = plan
            confirm_expected = f"ARM START 3DOF J{args.single_joint}"
            ans = input_fn(f"Type '{confirm_expected}' to arm J{args.single_joint} (target={args.target} rad): ").strip()
            if ans != confirm_expected:
                raise RuntimeError("Confirmation mismatch; aborted without arming")
            client.send_heartbeat()
            time.sleep(0.02)
            armed = True
            payload = build_single_scurve_payload(
                probe["token"], jid, args.model_feedforward, args.trace_window, sign,
                args.target, args.cruise_velocity, args.profile_accel, args.profile_jerk,
                args.position_kp, args.kp, args.ki, args.velocity_limit, args.accel_limit,
                args.pwm_limit / 100.0, args.position_tolerance, args.arrival_velocity,
                args.travel_limit, args.position_limit, args.timeout_ms,
            )
            mid, rpay = client.request(R3D_CMD_SINGLE_SCURVE, {MSG_ACK}, payload, keepalive_hb=True)
            if mid != MSG_ACK:
                armed = False
                raise RuntimeError(_format_nack_with_diag("Single-joint ARM", rpay, client, probe["token"]))
            wait_limit_s = (args.timeout_ms / 1000.0) + 5.0
            active_joints = [jid]

        elif args.multi_joint:
            summary["mode"] = "multi_joint_sync"
            if not args.allow_multi_joint:
                raise RuntimeError("Multi-joint actuation requires explicit --allow-multi-joint safety gate")
            mask = args.joint_mask
            if (mask & 0x02) != 0:
                if args.targets[1] <= args.current_q2 or args.targets[1] <= 0.0:
                    raise RuntimeError(
                        f"BLOCKED: J2 is lift-only from current q2={args.current_q2} rad (lower limit 0 rad); "
                        f"target={args.targets[1]} rad is non-lifting/downward and forbidden."
                    )
                if args.targets[1] > 0.25:
                    raise RuntimeError("BLOCKED: J2 lift target exceeds conservative 0.25 rad ceiling.")
            if (mask & 0x04) == 0 and args.targets[2] != 0.0:
                raise RuntimeError("BLOCKED: J3 is disabled (mask bit 2 clear) so J3 target must be 0.0 rad.")
            if (mask & 0x03) == 0x03 and not args.clearance_verified:
                raise RuntimeError(
                    "BLOCKED: Simultaneous J1+J2 motion requires explicit --clearance-verified "
                    "(confirming swept-volume collision clearance, cable slack, and power-independent anti-drop catch)."
                )
            for jid in range(3):
                if (mask & (1 << jid)) and (probe["lock_mask"] & (1 << jid)):
                    raise RuntimeError(
                        f"BLOCKED: Joint J{jid + 1} is gravity-locked by firmware (lock_mask=0x{probe['lock_mask']:02X})."
                    )
                if (mask & (1 << jid)) and args.encoder_signs[jid] not in (-1, 1):
                    raise RuntimeError(f"Verified encoder sign (+1/-1) required for J{jid + 1}")
            eff_targets = [
                args.targets[0] if (mask & 1) else 0.0,
                (args.targets[1] - args.current_q2) if (mask & 2) else 0.0,
                args.targets[2] if (mask & 4) else 0.0,
            ]
            plan = plan_sync_scurve(eff_targets, args.cruise_velocity, args.profile_accel, args.profile_jerk)
            summary["host_plan"] = plan
            confirm_expected = "ARM START 3DOF SYNC"
            ans = input_fn(f"Type '{confirm_expected}' to arm multi-joint mask=0x{mask:02X}: ").strip()
            if ans != confirm_expected:
                raise RuntimeError("Confirmation mismatch; aborted without arming")
            client.send_heartbeat()
            time.sleep(0.02)
            armed = True
            payload = build_multi_sync_payload(
                probe["token"], mask, args.model_feedforward, args.trace_window, args.encoder_signs,
                args.targets, args.cruise_velocity, args.profile_accel, args.profile_jerk,
                args.position_kp, args.kp, args.ki, args.velocity_limit, args.accel_limit,
                args.pwm_limit / 100.0, args.position_tolerance, args.arrival_velocity,
                args.travel_limits, args.position_limits, args.timeout_ms,
            )
            mid, rpay = client.request(R3D_CMD_MULTI_SYNC, {MSG_ACK}, payload, keepalive_hb=True)
            if mid != MSG_ACK:
                armed = False
                raise RuntimeError(_format_nack_with_diag("Multi-joint ARM", rpay, client, probe["token"]))
            wait_limit_s = (args.timeout_ms / 1000.0) + 5.0
            active_joints = [i for i in range(3) if mask & (1 << i)]
        else:
            raise RuntimeError("Select one mode: --ping-only, --encoder-only, --single-joint, or --multi-joint")

        stop_q: queue.Queue = queue.Queue()
        if not args.no_stdin_stop:
            _start_stop_listener(stop_q)

        t_end = time.monotonic() + wait_limit_s
        last_hb = 0.0
        while time.monotonic() < t_end:
            now = time.monotonic()
            if now - last_hb >= 0.10:
                client.send_heartbeat()
                last_hb = now
            if not stop_q.empty():
                client.send_stop()
                summary["user_stop"] = True
                break
            client.poll_rx()
            if client.telemetry_rows:
                last = client.telemetry_rows[-1]
                if all(last[f"j{j + 1}_state"] in TERMINAL_STATES for j in active_joints):
                    summary["session_complete"] = all(last[f"j{j + 1}_state"] == 6 for j in active_joints)
                    break
            time.sleep(0.01)

        summary["telemetry_rows"] = len(client.telemetry_rows)
        if client.telemetry_rows:
            summary["last_telemetry"] = client.telemetry_rows[-1]
            summary["telemetry_audit"] = {
                "j1_final_theta": client.telemetry_rows[-1]["j1_theta"],
                "j2_final_theta": client.telemetry_rows[-1]["j2_theta"],
                "j2_min_reference": min(r["j2_reference"] for r in client.telemetry_rows),
                "j2_holding_observed": any(r["j2_state"] == 10 for r in client.telemetry_rows),
                "j3_always_disabled": all(
                    r["j3_applied"] == 0.0 and r["j3_state"] in (1, 6, 9) for r in client.telemetry_rows
                ),
                "j1_max_abs_pwm": max(abs(r["j1_applied"]) for r in client.telemetry_rows),
                "j2_max_abs_pwm": max(abs(r["j2_applied"]) for r in client.telemetry_rows),
                "max_total_cycles": max(r["total_cycles"] for r in client.telemetry_rows),
            }
        summary["diagnostics"] = client.fetch_diagnostics(probe["token"])

        trace_rows: list[dict] = []
        if args.trace_window > 0:
            meta, trace_rows = client.fetch_trace(probe["token"])
            summary["trace_meta"] = meta
            summary["trace_rows"] = len(trace_rows)

        if args.csv:
            csv_path = Path(args.csv)
            write_csv(csv_path, client.telemetry_rows)
            if trace_rows:
                write_csv(csv_path.with_suffix(".trace.csv"), trace_rows)
            if client.telemetry_rows and not args.no_plot:
                plot_3dof_csv(csv_path, csv_path.with_suffix(".png"))
            csv_path.with_suffix(".session.json").write_text(
                json.dumps(summary, indent=2), encoding="utf-8"
            )
        return summary
    except KeyboardInterrupt:
        client.send_stop()
        summary["keyboard_interrupt"] = True
        return summary
    finally:
        if armed:
            client.send_stop()
        try:
            ser.close()
        finally:
            summary["serial_closed"] = True


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="3DOF-B1 Host Bench Tool (USART1 115200 8N1)")
    p.add_argument("port", help="Serial port (e.g. COM11)")
    p.add_argument("--seq", type=int, default=0)
    p.add_argument("--ping-only", action="store_true")
    p.add_argument("--encoder-diag", action="store_true", help="Zero-PWM live encoder pin (PA5/1, PC6/7, PD12/13) and TIM2/3/4 counter read")
    p.add_argument("--diag-samples", type=int, default=10)
    p.add_argument("--diag-interval-ms", type=int, default=200)
    p.add_argument("--encoder-only", action="store_true")
    p.add_argument("--duration-ms", type=int, default=15000, help="Encoder-only duration (1000..60000 ms)")
    p.add_argument("--polarity-test", type=int, choices=[1, 2, 3], default=None)
    p.add_argument("--polarity-pwm", type=float, default=10.0, help="Signed PWM percent within +/-15%")
    p.add_argument("--polarity-ms", type=int, default=120, help="Micro-pulse duration 20..250 ms")
    p.add_argument("--polarity-max-counts", type=int, default=120, help="Micro-pulse count cap 10..200")
    p.add_argument("--single-joint", type=int, choices=[1, 2, 3], default=None)
    p.add_argument("--target", type=float, default=0.3)
    p.add_argument("--encoder-sign", type=int, choices=[-1, 0, 1], default=None)
    p.add_argument("--multi-joint", action="store_true")
    p.add_argument("--allow-multi-joint", action="store_true")
    p.add_argument("--clearance-verified", action="store_true",
                   help="Explicit operator confirmation of simultaneous J1+J2 collision clearance and anti-drop catch")
    p.add_argument("--current-q2", type=float, default=0.0,
                   help="Known current J2 angle in rad (default 0.0 at lower mechanical stop)")
    p.add_argument("--joint-mask", type=int, default=7)
    p.add_argument("--targets", type=float, nargs=3, default=[0.3, 0.0, 0.0])
    p.add_argument("--encoder-signs", type=int, nargs=3, default=[-1, 0, 0])
    p.add_argument("--cruise-velocity", type=float, default=0.4)
    p.add_argument("--profile-accel", type=float, default=1.5)
    p.add_argument("--profile-jerk", type=float, default=40.0)
    p.add_argument("--position-kp", type=float, default=3.0)
    p.add_argument("--kp", type=float, default=0.18032)
    p.add_argument("--ki", type=float, default=2.47229)
    p.add_argument("--velocity-limit", type=float, default=0.6)
    p.add_argument("--accel-limit", type=float, default=2.0)
    p.add_argument("--pwm-limit", type=float, default=15.0, help="PWM cap in percent (<= 15)")
    p.add_argument("--position-tolerance", type=float, default=0.01)
    p.add_argument("--arrival-velocity", type=float, default=0.05)
    p.add_argument("--travel-limit", type=int, default=256, help="Conservative default 256 counts")
    p.add_argument("--position-limit", type=int, default=256, help="Conservative default 256 counts")
    p.add_argument("--travel-limits", type=int, nargs=3, default=[256, 256, 256])
    p.add_argument("--position-limits", type=int, nargs=3, default=[256, 256, 256])
    p.add_argument("--timeout-ms", type=int, default=8000)
    p.add_argument("--trace-window", type=int, choices=[0, 1, 2, 3], default=1)
    p.add_argument("--model-feedforward", action="store_true", default=True)
    p.add_argument("--no-model-feedforward", dest="model_feedforward", action="store_false")
    p.add_argument("--csv", default=None)
    p.add_argument("--no-plot", action="store_true")
    p.add_argument("--no-stdin-stop", action="store_true")
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    summary = run_session(args)
    print(json.dumps(summary, indent=2))
    return 0 if summary.get("session_complete") else 1


if __name__ == "__main__":
    raise SystemExit(main())
