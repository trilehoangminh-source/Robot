"""Unit tests for 3DOF-B1 HostTools (fake serial only; never opens real COM ports)."""
import json
import struct
import tempfile
import unittest
from pathlib import Path

import robot3dof_bench as r3d
from binary_v1 import extract_frames


class Fake3DOFSerial:
    def __init__(self, lock_mask: int = 0x06, enforce_hb_timeout_ms: int = 500, force_nack_stale: bool = False):
        self.lock_mask = lock_mask
        self.enforce_hb_timeout_ms = enforce_hb_timeout_ms
        self.force_nack_stale = force_nack_stale
        self.token = 0x12345678
        self.now_ms = 100
        self.last_hb_ms = None
        self.hb_count = 0
        self.last_reject = (0, 0, 0)
        self.rx_buf = bytearray()
        self.tx_buf = bytearray()
        self.closed = False
        self.stop_seen = False
        self.arm_commands = []

    def advance_ms(self, delta_ms: int) -> None:
        self.now_ms += delta_ms

    @property
    def in_waiting(self) -> int:
        return len(self.tx_buf)

    def read(self, n: int) -> bytes:
        data = bytes(self.tx_buf[:n])
        del self.tx_buf[:n]
        return data

    def close(self) -> None:
        self.closed = True

    def _emit_telemetry(self, time_ms: int, mode: int, states: tuple[int, int, int], accs: tuple[int, int, int]):
        hdr = struct.pack("<IBBBBBBBBI", time_ms, mode, 0, 0xFE, 0, 0x75, self.lock_mask, 0, 0, 12000)
        body = bytearray()
        for i in range(3):
            body.extend(struct.pack(
                "<IihBBfffffI",
                (100 + accs[i]) & (0xFFFFFFFF if i == 0 else 0xFFFF),
                accs[i], 1, states[i], 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0,
            ))
        self.tx_buf.extend(r3d.encode_frame(r3d.R3D_MSG_TELEMETRY, 0, hdr + bytes(body)))

    def _check_fresh_hb(self, cmd_id: int) -> bool:
        if self.force_nack_stale:
            self.last_reject = (cmd_id, 10, 2500)
            return False
        if self.last_hb_ms is None:
            self.last_reject = (cmd_id, 9, 65535)
            return False
        age = self.now_ms - self.last_hb_ms
        if age >= self.enforce_hb_timeout_ms:
            self.last_reject = (cmd_id, 10, min(65535, age))
            return False
        return True

    def write(self, data: bytes) -> int:
        self.rx_buf.extend(data)
        for raw in extract_frames(self.rx_buf):
            mid, seq, payload = r3d.decode_frame(raw)
            if mid == r3d.CMD_HEARTBEAT:
                self.last_hb_ms = self.now_ms
                self.hb_count += 1
            elif mid == r3d.CMD_PING:
                self.tx_buf.extend(r3d.encode_frame(r3d.MSG_PONG, seq, b""))
            elif mid == r3d.CMD_STOP:
                self.stop_seen = True
                self.tx_buf.extend(r3d.encode_frame(r3d.MSG_ACK, seq, bytes([mid, 0])))
            elif mid == r3d.R3D_CMD_PROBE:
                rep = b"3DFB1" + struct.pack(
                    "<IBBBIIIIII", self.token, 3, 0, self.lock_mask, 7445, 500, 10000, 256, 256, 4096
                )
                self.tx_buf.extend(r3d.encode_frame(r3d.R3D_MSG_PROBE_REPLY, seq, rep))
            elif mid == r3d.R3D_CMD_ENCODER_ONLY:
                self.arm_commands.append((mid, payload))
                if not self._check_fresh_hb(mid):
                    self.tx_buf.extend(r3d.encode_frame(r3d.MSG_NACK, seq, bytes([mid, 4])))
                    continue
                self.tx_buf.extend(r3d.encode_frame(r3d.MSG_ACK, seq, bytes([mid, 0])))
                self._emit_telemetry(self.now_ms, 1, (1, 1, 1), (10, -20, 30))
                self._emit_telemetry(self.now_ms + 40, 1, (6, 6, 6), (50, -60, 70))
            elif mid == r3d.R3D_CMD_SINGLE_SCURVE:
                self.arm_commands.append((mid, payload))
                if not self._check_fresh_hb(mid):
                    self.tx_buf.extend(r3d.encode_frame(r3d.MSG_NACK, seq, bytes([mid, 4])))
                    continue
                self.tx_buf.extend(r3d.encode_frame(r3d.MSG_ACK, seq, bytes([mid, 0])))
                self._emit_telemetry(self.now_ms + 40, 2, (6, 1, 1), (-355, 0, 0))
            elif mid == r3d.R3D_CMD_MULTI_SYNC:
                self.arm_commands.append((mid, payload))
                mask = payload[4]
                if not self._check_fresh_hb(mid):
                    self.tx_buf.extend(r3d.encode_frame(r3d.MSG_NACK, seq, bytes([mid, 4])))
                    continue
                if mask & self.lock_mask:
                    self.last_reject = (mid, 13, 0)
                    self.tx_buf.extend(r3d.encode_frame(r3d.MSG_NACK, seq, bytes([mid, 4])))
                    continue
                self.tx_buf.extend(r3d.encode_frame(r3d.MSG_ACK, seq, bytes([mid, 0])))
                # Emit synchronized J1 tracking/settle + J2 tracking -> HOLDING(10) -> DONE(6), J3 passive (state=1)
                hdr1 = struct.pack("<IBBBBBBBBI", self.now_ms + 40, 3, 0, 0xFE, 0, 0x75, self.lock_mask, 0, 0, 28000)
                j1_1 = struct.pack("<IihBBfffffI", 200, -180, 1, 3, 0, 0.15, 0.20, 0.20, 0.08, 0.08, 0)
                j2_1 = struct.pack("<IihBBfffffI", 150, 60, 1, 10, 0, 0.098, 0.01, 0.005, 0.05, 0.05, 0)
                j3_1 = struct.pack("<IihBBfffffI", 100, 0, 0, 1, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0)
                self.tx_buf.extend(r3d.encode_frame(r3d.R3D_MSG_TELEMETRY, 0, hdr1 + j1_1 + j2_1 + j3_1))
                hdr2 = struct.pack("<IBBBBBBBBI", self.now_ms + 80, 3, 0, 0xFE, 0, 0x75, self.lock_mask, 0, 0, 31000)
                j1_2 = struct.pack("<IihBBfffffI", 300, -355, 0, 6, 0, 0.299, 0.0, 0.0, 0.0, 0.0, 0)
                j2_2 = struct.pack("<IihBBfffffI", 220, 118, 0, 6, 0, 0.099, 0.0, 0.0, 0.0, 0.0, 0)
                j3_2 = struct.pack("<IihBBfffffI", 100, 0, 0, 1, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0)
                self.tx_buf.extend(r3d.encode_frame(r3d.R3D_MSG_TELEMETRY, 0, hdr2 + j1_2 + j2_2 + j3_2))
            elif mid == r3d.R3D_CMD_ENCODER_DIAG:
                diag_p = struct.pack("<IIIBBI", 10, 42, 7, 0x2D, 0x7F, self.now_ms)
                self.tx_buf.extend(r3d.encode_frame(r3d.R3D_MSG_ENCODER_DIAG, seq, diag_p))
            elif mid == r3d.R3D_CMD_POLARITY_PULSE:
                self.arm_commands.append((mid, payload))
                self.tx_buf.extend(r3d.encode_frame(r3d.MSG_ACK, seq, bytes([mid, 0])))
                self._emit_telemetry(self.now_ms + 40, 4, (1, 6, 1), (0, 25, 0))
            elif mid == r3d.R3D_CMD_GET_DIAGNOSTICS:
                hdr = struct.pack("<BBBBBBBBIIIIIIIIIIfII", 1, 0, 0xFE, 0, 0, self.lock_mask, 0x75, 0,
                                  0, 25000, 4000, 120, 45, 0, 0, 0, 620, 22000, 0.0, 0, 0)
                jblk = b"".join(struct.pack("<IIIII", 7000, 5000, 1800, 0, 0) for _ in range(3))
                tail = struct.pack("<IBBH", self.now_ms, self.last_reject[0], self.last_reject[1], self.last_reject[2])
                self.tx_buf.extend(r3d.encode_frame(r3d.R3D_MSG_DIAGNOSTICS, seq, hdr + jblk + tail))
            elif mid == r3d.R3D_CMD_TRACE_META:
                self.tx_buf.extend(r3d.encode_frame(
                    r3d.R3D_MSG_TRACE_META, seq, struct.pack("<IIIIIIIII", 2, 500, 0, 1, 0, 0, 0, 0, 25000)
                ))
            elif mid == r3d.R3D_CMD_TRACE_READ:
                idx = struct.unpack("<H", payload[4:6])[0]
                row = struct.pack("<HIBBBB", idx, 100 + idx, 1, 1, 1, 1) + b"".join(
                    struct.pack("<ihHfff", 10 * (i + 1), 1, 0, 0.0, 0.0, 0.0) for i in range(3)
                )
                self.tx_buf.extend(r3d.encode_frame(r3d.R3D_MSG_TRACE_SAMPLE, seq, row))
        return len(data)


class TestRobot3DOFBench(unittest.TestCase):
    def test_sync_scurve_plan_parity(self):
        plan = r3d.plan_sync_scurve([0.5, -0.3, 0.0], 0.4, 1.5, 40.0)
        self.assertEqual(plan["sync_duration_ms"], 1555)
        self.assertAlmostEqual(plan["time_scales"][0], 1.0, places=5)
        self.assertLess(plan["time_scales"][1], 1.0)
        self.assertEqual(plan["time_scales"][2], 1.0)
        zero_plan = r3d.plan_sync_scurve([0.0, 0.0, 0.0], 0.4, 1.5, 40.0)
        self.assertEqual(zero_plan["sync_duration_ms"], 0)

    def test_payload_lengths_match_firmware(self):
        self.assertEqual(len(r3d.build_encoder_only_payload(1, 5000, 1)), 9)
        self.assertEqual(
            len(r3d.build_single_scurve_payload(1, 0, True, 1, -1, 0.3, 0.4, 1.5, 40.0, 3.0, 0.18032, 2.47229, 0.6, 2.0, 0.15, 0.01, 0.05, 256, 256, 8000)),
            62,
        )
        self.assertEqual(
            len(r3d.build_multi_sync_payload(1, 7, True, 1, [-1, 1, 1], [0.3, -0.2, 0.1], 0.4, 1.5, 40.0, 3.0, 0.18032, 2.47229, 0.6, 2.0, 0.15, 0.01, 0.05, [256, 256, 256], [256, 256, 256], 8000)),
            80,
        )

    def test_encoder_only_session_csv_json_trace_and_close(self):
        fake = Fake3DOFSerial(lock_mask=0x06)
        with tempfile.TemporaryDirectory() as td:
            csv_path = Path(td) / "enc3dof.csv"
            args = r3d.build_parser().parse_args([
                "FAKE", "--encoder-only", "--duration-ms", "2000", "--trace-window", "1",
                "--csv", str(csv_path), "--no-stdin-stop",
            ])
            res = r3d.run_session(args, serial_factory=lambda _: fake, input_fn=lambda _: "START ENCODER 3DOF")
            self.assertTrue(res["session_complete"])
            self.assertFalse(res["hardware_validated"])
            self.assertTrue(res["serial_closed"])
            self.assertTrue(fake.closed)
            self.assertEqual(res["telemetry_rows"], 2)
            self.assertEqual(res["trace_rows"], 2)
            self.assertTrue(csv_path.is_file())
            self.assertTrue(csv_path.with_suffix(".trace.csv").is_file())
            self.assertTrue(csv_path.with_suffix(".session.json").is_file())
            saved = json.loads(csv_path.with_suffix(".session.json").read_text(encoding="utf-8"))
            self.assertFalse(saved["hardware_validated"])
            self.assertEqual(saved["probe"]["locked_joints"], [2, 3])

    def test_slow_user_confirmation_refreshes_heartbeat_after_prompt(self):
        """Regression for real-hardware NACK 0x73 0x04 when user takes >500 ms to confirm."""
        fake = Fake3DOFSerial(lock_mask=0x06, enforce_hb_timeout_ms=500)
        args = r3d.build_parser().parse_args([
            "FAKE", "--encoder-only", "--duration-ms", "2000", "--trace-window", "0", "--no-stdin-stop",
        ])

        def slow_confirm(_prompt: str) -> str:
            # Simulate 3.5 seconds spent reading/typing START ENCODER 3DOF
            fake.advance_ms(3500)
            return "START ENCODER 3DOF"

        res = r3d.run_session(args, serial_factory=lambda _: fake, input_fn=slow_confirm)
        self.assertTrue(res["session_complete"])
        self.assertGreaterEqual(fake.hb_count, 1)
        self.assertEqual(fake.last_hb_ms, 3600)
        self.assertTrue(fake.closed)

    def test_nack_fetches_structured_diagnostics_and_ping_only_no_stop(self):
        fake_ping = Fake3DOFSerial(lock_mask=0x06)
        args_ping = r3d.build_parser().parse_args(["FAKE", "--ping-only", "--no-stdin-stop"])
        res_ping = r3d.run_session(args_ping, serial_factory=lambda _: fake_ping)
        self.assertTrue(res_ping["session_complete"])
        self.assertFalse(fake_ping.stop_seen)
        self.assertTrue(fake_ping.closed)

        fake_nack = Fake3DOFSerial(lock_mask=0x06, force_nack_stale=True)
        args_enc = r3d.build_parser().parse_args([
            "FAKE", "--encoder-only", "--duration-ms", "2000", "--trace-window", "0", "--no-stdin-stop",
        ])
        with self.assertRaisesRegex(RuntimeError, r"NACK cmd=0x73 code=0x04 \(NACK_STATE\).*HEARTBEAT_STALE\(10\).*hb_age_ms=2500"):
            r3d.run_session(args_enc, serial_factory=lambda _: fake_nack, input_fn=lambda _: "START ENCODER 3DOF")
        self.assertFalse(fake_nack.stop_seen)
        self.assertTrue(fake_nack.closed)

    def test_gravity_lock_and_safety_gates(self):
        fake = Fake3DOFSerial(lock_mask=0x06)
        args_j2 = r3d.build_parser().parse_args([
            "FAKE", "--single-joint", "2", "--target", "0.2", "--encoder-sign", "1", "--no-stdin-stop",
        ])
        with self.assertRaisesRegex(RuntimeError, "gravity-locked"):
            r3d.run_session(args_j2, serial_factory=lambda _: fake, input_fn=lambda _: "ARM START 3DOF J2")
        self.assertTrue(fake.closed)
        self.assertFalse(fake.stop_seen)
        self.assertEqual(len(fake.arm_commands), 0)

        fake2 = Fake3DOFSerial(lock_mask=0x06)
        args_multi = r3d.build_parser().parse_args(["FAKE", "--multi-joint", "--no-stdin-stop"])
        with self.assertRaisesRegex(RuntimeError, "--allow-multi-joint"):
            r3d.run_session(args_multi, serial_factory=lambda _: fake2, input_fn=lambda _: "ARM START 3DOF SYNC")
        self.assertTrue(fake2.closed)
        self.assertFalse(fake2.stop_seen)

    def test_single_joint_j1_succeeds_and_wrong_confirm_aborts(self):
        fake = Fake3DOFSerial(lock_mask=0x06)
        args_j1 = r3d.build_parser().parse_args([
            "FAKE", "--single-joint", "1", "--target", "0.3", "--encoder-sign", "-1",
            "--travel-limit", "500", "--position-limit", "500", "--trace-window", "0", "--no-stdin-stop",
        ])
        with self.assertRaisesRegex(RuntimeError, "Confirmation mismatch"):
            r3d.run_session(args_j1, serial_factory=lambda _: fake, input_fn=lambda _: "WRONG")
        self.assertEqual(len(fake.arm_commands), 0)
        self.assertFalse(fake.stop_seen)

        fake_ok = Fake3DOFSerial(lock_mask=0x06)
        res = r3d.run_session(args_j1, serial_factory=lambda _: fake_ok, input_fn=lambda _: "ARM START 3DOF J1")
        self.assertTrue(res["session_complete"])
        self.assertFalse(res["hardware_validated"])
        self.assertTrue(fake_ok.closed)

    def test_encoder_diag_zero_pwm_and_csv(self):
        fake = Fake3DOFSerial(lock_mask=0x06)
        with tempfile.TemporaryDirectory() as td:
            csv_path = Path(td) / "enc_diag.csv"
            args = r3d.build_parser().parse_args([
                "FAKE", "--encoder-diag", "--diag-samples", "3", "--diag-interval-ms", "10",
                "--csv", str(csv_path), "--no-stdin-stop",
            ])
            res = r3d.run_session(args, serial_factory=lambda _: fake)
            self.assertTrue(res["session_complete"])
            self.assertEqual(len(res["encoder_diag_samples"]), 3)
            self.assertEqual(res["encoder_diag_samples"][0]["j2_raw"], 42)
            self.assertEqual(res["encoder_diag_samples"][0]["j2_pc6_a"], 1)
            self.assertEqual(res["encoder_diag_samples"][0]["j2_pc7_b"], 1)
            self.assertFalse(fake.stop_seen)
            self.assertEqual(len(fake.arm_commands), 0)
            self.assertTrue(csv_path.is_file())

    def test_j2_lift_only_and_polarity_gates(self):
        # Downward / zero target forbidden even before gravity lock
        for bad_t in ("-0.1", "0.0"):
            fake = Fake3DOFSerial(lock_mask=0x04)
            args = r3d.build_parser().parse_args([
                "FAKE", "--single-joint", "2", "--target", bad_t, "--encoder-sign", "1", "--no-stdin-stop",
            ])
            with self.assertRaisesRegex(RuntimeError, "lift-only"):
                r3d.run_session(args, serial_factory=lambda _: fake, input_fn=lambda _: "ARM START 3DOF J2")
            self.assertEqual(len(fake.arm_commands), 0)

        # Over-ceiling target (>0.25 rad) rejected
        fake_hi = Fake3DOFSerial(lock_mask=0x04)
        args_hi = r3d.build_parser().parse_args([
            "FAKE", "--single-joint", "2", "--target", "0.30", "--encoder-sign", "1", "--no-stdin-stop",
        ])
        with self.assertRaisesRegex(RuntimeError, "0.25 rad ceiling"):
            r3d.run_session(args_hi, serial_factory=lambda _: fake_hi, input_fn=lambda _: "ARM START 3DOF J2")

        # Missing explicit --encoder-sign on J2 never defaults to J1's -1
        fake_ns = Fake3DOFSerial(lock_mask=0x04)
        args_ns = r3d.build_parser().parse_args([
            "FAKE", "--single-joint", "2", "--target", "0.1", "--no-stdin-stop",
        ])
        with self.assertRaisesRegex(RuntimeError, "explicitly required"):
            r3d.run_session(args_ns, serial_factory=lambda _: fake_ns, input_fn=lambda _: "ARM START 3DOF J2")

        # Polarity test on gravity-locked J2 is blocked
        fake_pol = Fake3DOFSerial(lock_mask=0x06)
        args_pol = r3d.build_parser().parse_args([
            "FAKE", "--polarity-test", "2", "--polarity-pwm", "10", "--polarity-ms", "120", "--no-stdin-stop",
        ])
        with self.assertRaisesRegex(RuntimeError, "gravity-locked"):
            r3d.run_session(args_pol, serial_factory=lambda _: fake_pol, input_fn=lambda _: "POLARITY TEST 3DOF J2")
        self.assertEqual(len(fake_pol.arm_commands), 0)
        self.assertEqual(len(r3d.build_polarity_pulse_payload(1, 1, 0.10, 120, 120)), 13)

    def test_sync_j1_j2_lift_only_gates_and_telemetry_audit(self):
        # 1. Missing --clearance-verified for synchronized J1+J2 (mask=3) -> rejected
        fake1 = Fake3DOFSerial(lock_mask=0x04)
        args1 = r3d.build_parser().parse_args([
            "FAKE", "--multi-joint", "--allow-multi-joint", "--joint-mask", "3",
            "--targets", "0.3", "0.1", "0.0", "--encoder-signs", "-1", "1", "0", "--no-stdin-stop",
        ])
        with self.assertRaisesRegex(RuntimeError, "--clearance-verified"):
            r3d.run_session(args1, serial_factory=lambda _: fake1, input_fn=lambda _: "ARM START 3DOF SYNC")
        self.assertEqual(len(fake1.arm_commands), 0)

        # 2. Target <= current_q2 (even though target > 0!) -> rejected as lift-only violation
        fake2 = Fake3DOFSerial(lock_mask=0x04)
        args2 = r3d.build_parser().parse_args([
            "FAKE", "--multi-joint", "--allow-multi-joint", "--clearance-verified", "--joint-mask", "3",
            "--current-q2", "0.12", "--targets", "0.3", "0.10", "0.0",
            "--encoder-signs", "-1", "1", "0", "--no-stdin-stop",
        ])
        with self.assertRaisesRegex(RuntimeError, "lift-only"):
            r3d.run_session(args2, serial_factory=lambda _: fake2, input_fn=lambda _: "ARM START 3DOF SYNC")
        self.assertEqual(len(fake2.arm_commands), 0)

        # 3. Nonzero J3 target while J3 disabled (mask=3) -> rejected
        fake3 = Fake3DOFSerial(lock_mask=0x04)
        args3 = r3d.build_parser().parse_args([
            "FAKE", "--multi-joint", "--allow-multi-joint", "--clearance-verified", "--joint-mask", "3",
            "--targets", "0.3", "0.1", "0.05", "--encoder-signs", "-1", "1", "0", "--no-stdin-stop",
        ])
        with self.assertRaisesRegex(RuntimeError, "J3 is disabled"):
            r3d.run_session(args3, serial_factory=lambda _: fake3, input_fn=lambda _: "ARM START 3DOF SYNC")
        self.assertEqual(len(fake3.arm_commands), 0)

        # 4. Hardware lock_mask=0x06 still blocks J1+J2 sync even with all flags valid
        fake_hw = Fake3DOFSerial(lock_mask=0x06)
        args_ok = r3d.build_parser().parse_args([
            "FAKE", "--multi-joint", "--allow-multi-joint", "--clearance-verified", "--joint-mask", "3",
            "--targets", "0.3", "0.1", "0.0", "--encoder-signs", "-1", "1", "0",
            "--travel-limits", "500", "220", "256", "--position-limits", "500", "220", "256",
            "--trace-window", "0", "--no-stdin-stop",
        ])
        with self.assertRaisesRegex(RuntimeError, "gravity-locked"):
            r3d.run_session(args_ok, serial_factory=lambda _: fake_hw, input_fn=lambda _: "ARM START 3DOF SYNC")
        self.assertEqual(len(fake_hw.arm_commands), 0)

        # 5. Sim-unlocked J2 (lock_mask=0x04, J3 still locked) completes cleanly with telemetry audit
        fake_sim = Fake3DOFSerial(lock_mask=0x04)
        res = r3d.run_session(args_ok, serial_factory=lambda _: fake_sim, input_fn=lambda _: "ARM START 3DOF SYNC")
        self.assertTrue(res["session_complete"])
        self.assertFalse(res["hardware_validated"])
        audit = res["telemetry_audit"]
        self.assertGreaterEqual(audit["j2_min_reference"], 0.0)
        self.assertTrue(audit["j2_holding_observed"])
        self.assertTrue(audit["j3_always_disabled"])
        self.assertLessEqual(audit["j1_max_abs_pwm"], 0.15)
        self.assertLessEqual(audit["j2_max_abs_pwm"], 0.15)
        self.assertTrue(fake_sim.closed)


if __name__ == "__main__":
    unittest.main()
