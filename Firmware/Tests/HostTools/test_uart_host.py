"""Offline UART Host checks; fake serial only, no physical port."""
import contextlib
import io
import unittest
from unittest.mock import patch
import serial
import uart_ping
from test_j1_host import FakePort


class UartHostTests(unittest.TestCase):
    def test_multiple_ping_sequence_wrap_and_serial_config(self):
        port = FakePort()
        with patch('serial.Serial', return_value=port) as opened, \
             patch('sys.argv', ['uart_ping.py', 'FAKE', '--seq', '255', '--count', '3']), \
             contextlib.redirect_stdout(io.StringIO()) as output:
            uart_ping.main()
        self.assertEqual([f[4] for f in port.writes], [255, 0, 1])
        self.assertTrue(all(f[3] == 1 for f in port.writes))
        self.assertEqual(opened.call_args.kwargs['baudrate'], 115200)
        self.assertEqual(opened.call_args.kwargs['bytesize'], serial.EIGHTBITS)
        self.assertEqual(opened.call_args.kwargs['parity'], serial.PARITY_NONE)
        self.assertEqual(opened.call_args.kwargs['stopbits'], serial.STOPBITS_ONE)
        self.assertIn('next normal SEQ=2', output.getvalue())

    def test_bad_crc_retries_identical_request(self):
        class CorruptFirst(FakePort):
            def write(self, wire):
                result = super().write(wire)
                if len(self.writes) == 1:
                    self.incoming[-1] ^= 1
                return result
        port = CorruptFirst()
        with patch('serial.Serial', return_value=port), \
             patch('sys.argv', ['uart_ping.py', 'FAKE', '--count', '1']), \
             contextlib.redirect_stdout(io.StringIO()):
            uart_ping.main()
        self.assertEqual(len(port.writes), 2)
        self.assertEqual(port.writes[0], port.writes[1])

    def test_no_pong_times_out_without_motion(self):
        class Silent(FakePort):
            def write(self, wire):
                self.writes.append(wire)
                return len(wire)
        port = Silent()
        with patch('serial.Serial', return_value=port), \
             patch('sys.argv', ['uart_ping.py', 'FAKE', '--count', '1']), \
             self.assertRaises(TimeoutError):
            uart_ping.main()
        self.assertEqual(len(port.writes), 3)
        self.assertTrue(all(w == port.writes[0] for w in port.writes))
        self.assertTrue(all(w[3] == 1 for w in port.writes))


if __name__ == '__main__':
    unittest.main()
