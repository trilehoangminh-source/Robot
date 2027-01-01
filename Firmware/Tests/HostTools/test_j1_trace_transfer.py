"""Offline trace lifecycle tests; never opens a real serial port."""
import contextlib
import csv
import io
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch
import j1_smoke as host
import j1_kalman as trace
from test_j1_kalman import sample

class Port:
    def __init__(self, failure=None, count=1000):
        self.buffer=bytearray();self.writes=[];self.failure=failure;self.count=count;self.closed=False
    def __enter__(self):return self
    def __exit__(self,*args):self.closed=True
    def read(self,n):
        data=bytes(self.buffer[:n]);del self.buffer[:n];return data
    def write(self,wire):
        msg,seq=wire[3:5];self.writes.append(wire)
        if msg==1:self.buffer.extend(host.encode(0x82,seq))
        elif msg==0x60:self.buffer.extend(host.encode(0xb0,seq,b'J1B12'+b'1234'+struct.pack('<BBIIIII',10,10,30500,host.CONFIG_LIMIT,256,256,60500)))
        elif msg in (0x68,0x67):
            self.buffer.extend(host.encode(0x80,seq,bytes((msg,0))))
            if msg==0x67:self.buffer.extend(host.encode(0x92,0,sample()))
        elif msg==0x6A:
            payload=struct.pack('<IIIIIIIff',self.count,1000,1,1,0,0,1000,.1,5.93538762e-8)
            if self.failure=='metadata':payload=b'bad'
            self.buffer.extend(host.encode(0xB2,seq,payload))
        elif msg==0x69:
            index=struct.unpack('<H',wire[10:12])[0]
            if index==2:
                if self.failure=='interrupt':raise KeyboardInterrupt
                if self.failure=='silent':return len(wire)
                if self.failure=='serial':raise OSError('USB-UART disconnected')
            returned=index+1 if self.failure=='index' and index==2 else index
            self.buffer.extend(host.encode(0xB1,seq,struct.pack('<HIqfffiI',returned,1000+index,-index,0,0,0,0,3)))
        return len(wire)

class LifecycleTests(unittest.TestCase):
    def run_host(self,destination,port):
        with patch('serial.Serial',return_value=port),patch('builtins.input',return_value='START STEP J1'),patch('sys.argv',['j1_smoke.py','FAKE','--step-response','--kalman','--kalman-trace','--csv',str(destination)]),patch.object(host,'console_stop',return_value=False),contextlib.redirect_stdout(io.StringIO()) as output:
            code=host.main()
        return code,output.getvalue()

    def test_full_1000_auto_exit_close_and_progress_no_end_frame(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'FAKE.csv';port=Port()
            code,output=self.run_host(path,port)
            self.assertEqual(code,0);self.assertTrue(port.closed)
            for text in ('[STEP] Motor test completed successfully.','[TRACE] Receiving 1000 samples...','250/1000 (25%)','500/1000 (50%)','750/1000 (75%)','1000/1000 (100%)','[TRACE] Transfer verified.','[FILE] CSV and JSON saved.','[SESSION] Completed. Serial port closed.'):
                self.assertIn(text,output)
            self.assertLess(output.index('[TRACE] Transfer verified.'),output.index('[SESSION] Completed.'))
            self.assertNotIn('STOP requested by Ctrl+C',output)
            self.assertTrue(json.loads(path.with_suffix('.trace.json').read_text())['complete'])
            session=json.loads(path.with_suffix('.step.json').read_text())
            self.assertTrue(session['motor_complete'] and session['trace_complete'] and session['complete'] and session['serial_closed'])
            with path.with_suffix('.trace.csv').open() as stream:rows=list(csv.DictReader(stream))
            self.assertEqual(len(rows),1000);self.assertEqual(rows[-1]['index'],'999')
            self.assertEqual(sum(w[3]==0x69 for w in port.writes),1000)
            self.assertEqual(port.writes[-1][3],0x40)

    def test_partial_files_failure_and_serial_closed(self):
        for failure in ('interrupt','silent','index','serial','metadata'):
            with self.subTest(failure=failure),tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'FAKE.csv';port=Port(failure)
                code,output=self.run_host(path,port)
                self.assertEqual(code,1);self.assertTrue(port.closed)
                meta=json.loads(path.with_suffix('.trace.json').read_text());session=json.loads(path.with_suffix('.step.json').read_text())
                self.assertFalse(meta['complete']);self.assertIsNotNone(meta['error'])
                self.assertEqual(meta['received'],0 if failure=='metadata' else 2)
                self.assertTrue(session['motor_complete']);self.assertFalse(session['complete']);self.assertFalse(session['trace_complete'])
                self.assertNotIn('[SESSION] Completed.',output);self.assertIn('Serial port closed.',output)
                self.assertEqual(port.writes[-1][3],0x40)
                if failure=='silent':self.assertEqual(sum(w[3]==0x69 for w in port.writes),5) # 2 good + 3 exact retries

    def test_close_failure_is_not_reported_as_completed(self):
        class CloseError(Port):
            def __exit__(self,*args):raise OSError('driver close failed')
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'FAKE.csv'
            code,output=self.run_host(path,CloseError(count=2))
            self.assertEqual(code,1);self.assertNotIn('[SESSION] Completed.',output)
            self.assertIn('Serial port closure NOT confirmed.',output)
            session=json.loads(path.with_suffix('.step.json').read_text())
            self.assertTrue(session['trace_complete']);self.assertFalse(session['complete'])
            self.assertFalse(session['serial_closed']);self.assertEqual(session['phase'],'serial_close')

    def test_stop_during_trace_keeps_partial_and_sends_stop(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'FAKE.csv';port=Port();bench=host.Bench(port,0)
            def stop():return sum(w[3]==0x69 for w in port.writes)>=2
            with patch.object(host,'console_stop',side_effect=lambda _:stop()),contextlib.redirect_stdout(io.StringIO()),self.assertRaises(trace.TraceCancelled):
                trace.dump_trace(bench,b'1234',path)
            meta=json.loads(path.with_suffix('.trace.json').read_text())
            self.assertEqual(meta['phase'],'cancelled');self.assertFalse(meta['complete']);self.assertEqual(port.writes[-1][3],0x40)

    def test_total_deadline_is_not_extended_by_progress(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'FAKE.csv';port=Port();bench=host.Bench(port,0);now=[0]
            def clock():now[0]+=.001;return now[0]
            with patch.object(trace.time,'monotonic',side_effect=clock),patch.object(host,'console_stop',return_value=False),contextlib.redirect_stdout(io.StringIO()),self.assertRaises(TimeoutError):
                trace.dump_trace(bench,b'1234',path,total_timeout=.2,progress_timeout=10)
            meta=json.loads(path.with_suffix('.trace.json').read_text())
            self.assertGreater(meta['received'],0);self.assertLess(meta['received'],1000)
            self.assertFalse(meta['complete'])

    def test_total_and_no_progress_deadlines(self):
        for total,progress,message in ((.005,2,'total transfer'),(60,.005,'no accepted sample')):
            with tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'FAKE.csv';port=Port();bench=host.Bench(port,0);now=[0]
                def clock():now[0]+=.01;return now[0]
                with patch.object(trace.time,'monotonic',side_effect=clock),patch.object(host,'console_stop',return_value=False),contextlib.redirect_stdout(io.StringIO()),self.assertRaisesRegex(TimeoutError,message):
                    trace.dump_trace(bench,b'1234',path,total_timeout=total,progress_timeout=progress)
                self.assertFalse(json.loads(path.with_suffix('.trace.json').read_text())['complete'])

if __name__=='__main__':unittest.main()
