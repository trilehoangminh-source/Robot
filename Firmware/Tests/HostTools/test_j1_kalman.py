"""Offline only. Fixtures are synthetic; no COM is opened."""
import contextlib
import csv
import io
import json
import math
from pathlib import Path
from types import SimpleNamespace
import struct
import tempfile
import unittest
from unittest.mock import patch
import j1_kalman as tool
import j1_smoke as host
from j1_sysid import StepWriter, run_step
from test_j1_host import pack_sample


def sample(t=100,count=-10,state=14):
    return pack_sample(t,1234,-1,count,.15,0,state,0,0,0,10,25000,25000)+struct.pack('<ffffIIIIIfI',-.01,.8,-.01,.7,3|(state<<8),0,0,1000,2000,.00001,1)

class KalmanTests(unittest.TestCase):
    def test_extended_snapshot_and_actual_interval(self):
        row=host.decode_sample(sample());self.assertEqual(row['delta'],-1)
        self.assertEqual(row['raw'],1234);self.assertEqual(row['estimator_max_cycles'],2000)
        stream=io.StringIO();writer=StepWriter(stream,True)
        writer.writerow(host.decode_sample(sample(0xfffffff0,-10)))
        writer.writerow(host.decode_sample(sample(24,-20)))
        values=list(csv.DictReader(io.StringIO(stream.getvalue())))
        self.assertAlmostEqual(float(values[1]['omega_rad_s']),tool.RAD*-10/.04)
        self.assertNotEqual(float(values[1]['omega_rad_s']),row['omega_raw_1ms'])

    def test_trace_before_first_snapshot_alignment_and_wrap(self):
        values=tool.elapsed([dict(time_ms=0xfffffff8),dict(time_ms=2)],origin=12)
        self.assertAlmostEqual(values[0],-.020)
        self.assertAlmostEqual(values[1],-.010)
        rows=[dict(time_ms=i,relative_count=100 if i<10 else 0,status=3|((9 if i<10 else 11)<<8)) for i in range(25)]
        derivative=tool.window_velocity(rows,10)
        self.assertTrue(math.isnan(derivative[10]))
        self.assertEqual(derivative[20],0)

    def test_cli_invalid_never_opens_serial(self):
        for options in (['--kalman'], ['--kalman-trace'], ['--step-response','--kalman-sa','nan'], ['--step-response','--kalman-r','0']):
            with patch('sys.argv',['j1_smoke.py','FAKE',*options]),patch('serial.Serial') as port, contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):host.main()
            port.assert_not_called()

    def test_config_start_dump_order_and_streams_closed(self):
        class Port:
            def __init__(self):self.buffer=bytearray();self.writes=[]
            def read(self,n):data=bytes(self.buffer[:n]);del self.buffer[:n];return data
            def write(self,wire):
                msg,seq=wire[3:5];self.writes.append(wire)
                if msg==0x68 or msg==0x67:
                    self.buffer.extend(host.encode(0x80,seq,bytes((msg,0))))
                    if msg==0x67:self.buffer.extend(host.encode(0x92,0,sample()))
                elif msg==0x6A:self.buffer.extend(host.encode(0xB2,seq,struct.pack('<IIIIIIIff',2,1000,0,1,0,0,2000,.1,5.93538762e-8)))
                elif msg==0x69:
                    index=struct.unpack('<H',wire[10:12])[0]
                    self.buffer.extend(host.encode(0xB1,seq,struct.pack('<HIqfffiI',index,100+index,-index,0,.01,.02,0,3)))
                return len(wire)
        with tempfile.TemporaryDirectory() as directory:
            destination=Path(directory)/'FAKE.csv';port=Port();bench=host.Bench(port,0)
            args=SimpleNamespace(csv=destination,pwm=15,step_ms=2000,travel_limit=25000,position_limit=25000,kalman=True,kalman_sa=.1,kalman_r=5.93538762e-8,kalman_trace=True,kalman_trace_window='startup')
            with patch('builtins.input',return_value='START STEP J1'),patch.object(host,'console_stop',return_value=False),contextlib.redirect_stdout(io.StringIO()):run_step(bench,args,b'1234')
            ids=[w[3] for w in port.writes if w[3]!=0x50]
            self.assertEqual(ids,[0x68,0x67,0x6A,0x69,0x69,0x40]);self.assertTrue(bench.stream.closed)
            self.assertTrue(json.loads(destination.with_suffix('.trace.json').read_text())['complete'])
            self.assertEqual(len(destination.with_suffix('.trace.csv').read_text().splitlines()),3)
            self.assertTrue(json.loads(destination.with_suffix('.step.json').read_text())['complete'])

    def test_analysis_synthetic_only_and_missing_trace(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'SYNTHETIC.csv'
            with path.open('w',newline='') as stream:
                writer=StepWriter(stream,True)
                for i in range(200):
                    t=i*.02;u=.15 if .5<=t<2.5 else 0
                    row=host.decode_sample(sample(i*20,-i,state=11 if u else 9))
                    row.update(applied=u,requested=u,theta_raw=tool.RAD*-i,theta_hat=tool.RAD*-i,omega_hat=-tool.RAD/.02,omega_raw_1ms=0)
                    writer.writerow(row)
            path.with_suffix('.step.json').write_text(json.dumps(dict(complete=True)))
            with contextlib.redirect_stdout(io.StringIO()):result=tool.analyze(path)
            self.assertIsNone(result['trace']);self.assertFalse(result['hardware_accuracy_validated'])
            trace=path.with_suffix('.trace.csv')
            with trace.open('w',newline='') as stream:
                writer=csv.DictWriter(stream,tool.TRACE_FIELDS);writer.writeheader()
                for i in range(1000):
                    writer.writerow(dict(index=i,time_ms=i,relative_count=-i//20,applied=.15 if i>=500 else 0,theta_hat=tool.RAD*(-i//20),omega_hat=-tool.RAD/.02,delta=-1 if i%20==0 else 0,status=3))
            trace.with_suffix('.json').write_text(json.dumps(dict(complete=True,received=1000,samples=1000,truncated=1)))
            with contextlib.redirect_stdout(io.StringIO()):result=tool.analyze(path)
            self.assertTrue(result['trace']['trace_valid']);self.assertIsNone(result['trace']['steady']['kalman'])
            self.assertTrue(path.with_suffix('.kalman.png').exists())

if __name__=='__main__':unittest.main()
