"""Offline tests: fake serial only; never opens a COM port."""
import contextlib
import csv
import io
import json
from types import SimpleNamespace
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import j1_smoke as host
from binary_v1 import extract_frames


def pack_sample(*values):
    return struct.pack('<IIiqffBBBBIII', *values) + struct.pack('<QQII', values[8], values[10], 500, 0)


class FakePort:
    def __init__(self, production=False, interrupt=False, legacy=False, maximum=10):
        self.incoming = bytearray()
        self.writes = []
        self.production = production
        self.interrupt = interrupt
        self.measuring = False
        self.legacy, self.maximum = legacy, maximum

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False

    def read(self, size):
        data = bytes(self.incoming[:size])
        del self.incoming[:size]
        return data

    def write(self, wire):
        self.writes.append(wire)
        f = extract_frames(bytearray(wire))[0]
        msg, seq = f[3:5]
        if msg == 1:
            self.incoming.extend(host.encode(0x82, seq))
        elif msg == 0x60:
            if self.production:
                self.incoming.extend(host.encode(0x81, seq, b'\x60\x01'))
            else:
                payload = (b'J1B1' if self.legacy else b'J1B12') + b'\x01\x02\x03\x04'
                if not self.legacy:
                    payload += struct.pack('<BBIIIII', self.maximum, self.maximum, 30500, host.CONFIG_LIMIT, 256, 256, 60500)
                self.incoming.extend(host.encode(0xb0, seq, payload))
        elif msg == 0x61:
            if self.interrupt:
                raise KeyboardInterrupt
            self.incoming.extend(host.encode(0x80, seq, b'\x61\0'))
            payload = pack_sample( 30014, 0, -1, 0, 0, 0, 5, 0, 10, 0, 200, 256, 256)
            self.incoming.extend(host.encode(0x92, 99, payload))
        elif msg == 0x62:
            self.measuring = True
            self.incoming.extend(host.encode(0x80, seq, b'\x62\0'))
            payload = pack_sample( 100, 4096, 1, 4096, 0, 0, 8, 0, 0, 0, 4096, 256, 256)
            self.incoming.extend(host.encode(0x92, 99, payload))
        elif msg == 0x40:
            if self.measuring:
                payload = pack_sample( 120, 4096, 0, 4096, 0, 0, 6, 1, 0, 0, 4096, 256, 256)
                self.incoming.extend(host.encode(0x92, 99, payload))
            self.incoming.extend(host.encode(0x80, seq, b'\x40\0'))
        return len(wire)


class HostTests(unittest.TestCase):
    def run_main(self, port, answer='cancel', extra=(), stop=False):
        with patch('serial.Serial', return_value=port), patch('builtins.input', return_value=answer), \
             patch('sys.argv', ['j1_smoke.py', 'FAKE_PORT', '--csv', str(Path(tempfile.gettempdir()) / 'j1_fake.csv'), *extra]), \
             patch.object(host, 'console_stop', return_value=stop), \
             patch.object(host, 'plot_csv') as save, contextlib.redirect_stdout(io.StringIO()):
            host.main()
            return save.call_count

    def test_continuous_requires_special_confirmation(self):
        port = FakePort()
        self.run_main(port, 'START J1', extra=['--continuous'])
        self.assertNotIn(0x61, [f[3] for f in port.writes])
        port = FakePort()
        self.run_main(port, 'CONTINUOUS FREE SHAFT J1', extra=['--continuous', '--stop-ms', '700'])
        payload = next(f[6:-2] for f in port.writes if f[3] == 0x61)
        self.assertEqual(struct.unpack('<IB', payload[21:]), (700, 1))

    def test_streaming_is_bounded_and_preserves_wide_counters(self):
        port = FakePort()
        bench = host.Bench(port, 0)
        stream = io.StringIO()
        bench.stream = stream
        bench.writer = csv.DictWriter(stream, host.FIELDS)
        bench.writer.writeheader()
        for index in range(2000):
            payload = pack_sample(index, 0, 1, index, .15, .15, 1, 0, 0, 0, index, 256, 256)
            payload = payload[:44] + struct.pack('<QQII', 2**32 + index, 2**40 + index, 500, 1)
            port.incoming.extend(host.encode(0x92, 0, payload))
            bench.read()
        self.assertEqual(len(bench.rows), 1)
        self.assertEqual(bench.rows[0]['cycle'], 2**32 + 1999)
        self.assertEqual(bench.rows[0]['path_counts'], 2**40 + 1999)
        self.assertEqual(len(stream.getvalue().splitlines()), 2001)

    def test_active_calibration_stop_jog_and_result(self):
        class CalibrationPort(FakePort):
            def write(self, wire):
                msg, seq = wire[3:5]
                if msg in (0x63, 0x64, 0x65, 0x66, 0x40):
                    self.writes.append(wire)
                    state, count = {0x63:(10,0), 0x64:(11,100), 0x40:(13,110), 0x65:(13,120), 0x66:(14,120)}[msg]
                    self.incoming.extend(host.encode(0x80, seq, bytes((msg,0))))
                    self.incoming.extend(host.encode(0x92, 0, pack_sample(1000+count, 100+count, 0, count, 0, 0, state, 0, 0, 0, count, 25000, 10000)))
                    return len(wire)
                return super().write(wire)
        port = CalibrationPort(); bench = host.Bench(port, 0)
        with tempfile.TemporaryDirectory() as folder:
            args = SimpleNamespace(csv=Path(folder)/'active.csv', run_ms=1000, pwm=15, travel_limit=25000, position_limit=10000)
            with patch('builtins.input', side_effect=['ARM ACTIVE J1','2']), patch.object(host, 'console_line', side_effect=['START','STOP','JOG 50','DONE']), patch.object(host, 'plot_csv'), contextlib.redirect_stdout(io.StringIO()):
                host.active_session(bench,args,b'1234')
            result = json.loads(args.csv.with_suffix('.calibration.json').read_text())
            self.assertTrue(result['valid'])
            self.assertEqual(result['cpr'],60)
            self.assertFalse(result['applied_to_robot'])
            self.assertGreater(len(args.csv.read_text().splitlines()),4)
            self.assertTrue(bench.stream.closed)
            self.assertEqual([w[3] for w in port.writes if w[3]!=0x50], [0x63,0x64,0x40,0x65,0x66,0x40])

    def test_active_run_time_boundaries(self):
        port = FakePort()
        self.run_main(port, extra=['--active-calibration', '--run-ms', '60000'])
        self.assertNotIn(0x63, [f[3] for f in port.writes])
        for value in ('0', '60001'):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                self.run_main(FakePort(), extra=['--active-calibration', '--run-ms', value])

    def test_cancel_never_starts(self):
        port = FakePort()
        self.assertEqual(self.run_main(port), 0)
        self.assertNotIn(0x61, [f[3] for f in port.writes])

    def test_ping_only(self):
        port = FakePort()
        self.run_main(port, extra=['--ping-only'])
        self.assertTrue(all(f[3] in (1, 0x50) for f in port.writes))

    def test_production_rejected(self):
        port = FakePort(production=True)
        with self.assertRaises(RuntimeError):
            self.run_main(port, 'START J1')
        self.assertNotIn(0x61, [f[3] for f in port.writes])

    def test_explicit_start_and_final_stop(self):
        port = FakePort()
        self.assertEqual(self.run_main(port, 'START J1'), 1)
        ids = [f[3] for f in port.writes]
        self.assertEqual(ids.count(0x61), 1)
        self.assertLess(ids.index(1), ids.index(0x60))
        self.assertLess(ids.index(0x60), ids.index(0x61))
        self.assertEqual(ids[-1], 0x40)
        self.assertEqual(next(f[6:-2] for f in port.writes if f[3] == 0x61), b'\x01\x02\x03\x04' + struct.pack('<BIIIIIB', 10, 256, 256, 1000, 1000, 500, 0))

    def test_configured_cycles(self):
        port = FakePort()
        self.run_main(port, 'START J1', extra=['--cycles', '3'])
        self.assertEqual(next(f[6:-2] for f in port.writes if f[3] == 0x61)[4], 3)

    def test_independent_limits_sent_exactly(self):
        port = FakePort()
        self.run_main(port, 'START J1', extra=['--travel-limit', '25000', '--position-limit', '2000'])
        payload = next(f[6:-2] for f in port.writes if f[3] == 0x61)
        self.assertEqual(struct.unpack('<BIIIIIB', payload[4:]), (10, 25000, 2000, 1000, 1000, 500, 0))

    def test_independent_durations_and_budget(self):
        port = FakePort()
        self.run_main(port, 'START J1', extra=['--cycles', '2', '--forward-ms', '600', '--reverse-ms', '900'])
        payload = next(f[6:-2] for f in port.writes if f[3] == 0x61)
        self.assertEqual(struct.unpack('<BIIIIIB', payload[4:]), (2, 256, 256, 600, 900, 500, 0))
        for options in (['--forward-ms', '0'], ['--reverse-ms', '-1'], ['--reverse-ms', '1050']):
            port = FakePort()
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                self.run_main(port, extra=options)
            self.assertEqual(port.writes, [])

    def test_invalid_limits_never_open_port(self):
        for option in ('--travel-limit', '--position-limit'):
            for value in ('0', '-1', str(host.CONFIG_LIMIT + 1)):
                port = FakePort()
                with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    self.run_main(port, extra=[option, value])
                self.assertEqual(port.writes, [])

    def test_passive_calibration_uses_no_motor_start(self):
        port = FakePort()
        self.run_main(port, 'MEASURE J1', extra=['--encoder-calibration', '--turns', '1'], stop=True)
        ids = [f[3] for f in port.writes]
        self.assertIn(0x62, ids)
        self.assertNotIn(0x61, ids)
        self.assertEqual(ids[-1], 0x40)
        self.assertEqual(next(f[6:-2] for f in port.writes if f[3] == 0x62), b'\x01\x02\x03\x04')

    def test_polarity_uses_position_not_sparse_delta(self):
        rows = [dict(state=1, applied=.15, delta=0, relative_position_counts=x) for x in (0, -20, -40)]
        rows += [dict(state=2, applied=0, delta=0, relative_position_counts=-45)]
        rows += [dict(state=3, applied=-.15, delta=0, relative_position_counts=x) for x in (-45, -25, -5)]
        self.assertEqual(host.polarity(rows), {'FORWARD': -40, 'REVERSE': 40})

    def test_calibration_candidate_requires_user_stop_and_nonzero_net(self):
        row = host.decode_sample(pack_sample( 100, 4096, 0, -4096, 0, 0, 8, 0, 0, 0, 4096, 256, 256))
        with contextlib.redirect_stdout(io.StringIO()) as output:
            host.summarize([row, dict(row, state=6, reason=1)], 2)
        self.assertIn('counts/output-rev=2048.000', output.getvalue())
        for state, reason, net in ((7, 4, -4096), (6, 1, 0)):
            with contextlib.redirect_stdout(io.StringIO()) as output:
                host.summarize([row, dict(row, state=state, reason=reason, relative_position_counts=net)], 1)
            self.assertIn('no CPR candidate accepted', output.getvalue())

    def test_legacy_and_firmware_limit_rejected_before_start(self):
        for port in (FakePort(legacy=True), FakePort(maximum=2)):
            with self.assertRaises(RuntimeError):
                self.run_main(port, 'START J1')
            self.assertNotIn(0x61, [f[3] for f in port.writes])

    def test_console_stop(self):
        port = FakePort()
        self.run_main(port, 'START J1', stop=True)
        self.assertEqual(port.writes[-1][3], 0x40)

    def test_start_retry_reuses_exact_frame(self):
        class LostAck(FakePort):
            def write(self, wire):
                result = super().write(wire)
                if wire[3] == 0x61 and sum(f[3] == 0x61 for f in self.writes) == 1:
                    self.incoming.clear()
                return result
        port = LostAck()
        self.run_main(port, 'START J1', extra=['--cycles', '2'])
        starts = [f for f in port.writes if f[3] == 0x61]
        self.assertEqual(len(starts), 2)
        self.assertEqual(starts[0], starts[1])

    def test_cycles_out_of_range(self):
        for value in ('0', '11', '-1'):
            port = FakePort()
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                self.run_main(port, extra=['--cycles', value])
            self.assertEqual(port.writes, [])

    def test_ctrl_c_during_start_still_stops(self):
        port = FakePort(interrupt=True)
        self.run_main(port, 'START J1')
        self.assertEqual(port.writes[-1][3], 0x40)

    def test_crc_split_coalesced_and_signed_counts(self):
        wire = host.encode(0x61, 255, b'1234')
        buf = bytearray(b'junk' + wire[:5])
        self.assertEqual(extract_frames(buf), [])
        buf.extend(wire[5:] + host.encode(1, 0))
        self.assertEqual(len(extract_frames(buf)), 2)
        corrupt = bytearray(wire); corrupt[-1] ^= 1
        self.assertEqual(extract_frames(corrupt), [])
        payload = pack_sample( 10, 0xffffffff, -2, -123, -.15, -.15, 3, 0, 1, 0, 200, 256, 256)
        row = host.decode_sample(payload)
        self.assertEqual(row['accumulated'], -123)
        self.assertEqual(row['delta'], -2)

    def test_csv_plot_mock_data(self):
        row = host.decode_sample(pack_sample( 10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 256, 256))
        with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
            path = Path(folder) / 'MOCK_ONLY.csv'
            host.save([row, dict(row, time_ms=30, accumulated=1, relative_position_counts=1, path_counts=3, cumulative_travel_counts=3)], path)
            self.assertTrue(path.is_file())
            self.assertTrue(path.with_suffix('.png').is_file())
            with path.open(newline='', encoding='utf-8') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(set(rows[0]), set(host.FIELDS))
            self.assertEqual(rows[1]['time_ms'], '30')
            self.assertEqual(rows[1]['accumulated'], '1')
            self.assertEqual(rows[1]['relative_position_counts'], '1')
            self.assertEqual(rows[1]['cumulative_travel_counts'], '3')


if __name__ == '__main__':
    unittest.main()
