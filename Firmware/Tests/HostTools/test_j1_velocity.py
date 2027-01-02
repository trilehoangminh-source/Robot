"""J1B10 offline fixtures only. No serial hardware or motor is accessed."""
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
import j1_velocity as velocity
from j1_sysid import StepWriter
from test_j1_kalman import sample
from test_j1_trace_transfer import Port


def velocity_packet(stamp,state=20,reference=0):
    return host.encode(0x93,0,struct.pack('<IffffffIIIII',stamp,.6,reference,0,0,0,0,6,100,200,15000,16000))

class VelocityPort(Port):
    def write(self,wire):
        msg,seq=wire[3:5]
        if msg==0x6B:
            self.writes.append(wire);self.buffer.extend(host.encode(0x80,seq,bytes((msg,0))))
            self.buffer.extend(host.encode(0x92,0,sample(4250,-1600,20)))
            self.buffer.extend(velocity_packet(4250))
            return len(wire)
        if msg==0x69:
            index=struct.unpack('<H',wire[10:12])[0];self.writes.append(wire)
            if index==2 and self.failure=='interrupt':raise KeyboardInterrupt
            if index==2 and self.failure=='silent':return len(wire)
            self.buffer.extend(host.encode(0xB1,seq,struct.pack('<HIqfffiIfffI',index,1000+index,-index,.1,.01,.1,-1,3|(16<<8),.6,.05,.1,8)))
            return len(wire)
        return super().write(wire)

class VelocityTests(unittest.TestCase):
    def run_host(self,path,port,extra=(),trace_enabled=True):
        args=['j1_smoke.py','FAKE','--velocity-control',*(['--velocity-trace'] if trace_enabled else []),'--csv',str(path),*extra]
        with patch('serial.Serial',return_value=port),patch('sys.argv',args),patch('builtins.input',return_value='ARM START VELOCITY J1'),patch.object(host,'console_stop',return_value=False),contextlib.redirect_stdout(io.StringIO()) as output:
            code=host.main()
        return code,output.getvalue()

    def test_default_config_full_1000_trace_and_auto_close(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'FAKE.csv';port=VelocityPort()
            code,output=self.run_host(path,port)
            self.assertEqual(code,0);self.assertTrue(port.closed)
            cfg=next(w[6:-2] for w in port.writes if w[3]==0x6B)
            values=struct.unpack('<fffffIIIB',cfg[4:]);self.assertAlmostEqual(values[0],.6)
            self.assertAlmostEqual(values[1],.09016);self.assertAlmostEqual(values[2],1.23614);self.assertEqual(values[5],2000)
            self.assertNotIn(0x68,[w[3] for w in port.writes]);self.assertNotIn(0x67,[w[3] for w in port.writes])
            self.assertIn('1000/1000 (100%)',output);self.assertIn('[SESSION] Completed. Serial port closed.',output)
            session=json.loads(path.with_suffix('.velocity.session.json').read_text());self.assertTrue(session['complete'] and session['serial_closed']);self.assertEqual(session['mode'],'velocity')
            self.assertFalse(path.with_suffix('.step.json').exists())
            trace=json.loads(path.with_suffix('.trace.json').read_text());self.assertEqual(trace['record_format'],'velocity48');self.assertTrue(trace['complete'])
            with path.with_suffix('.trace.csv').open() as stream:rows=list(csv.DictReader(stream))
            self.assertEqual(len(rows),1000);self.assertIn('omega_ref',rows[0]);self.assertIn('control_flags',rows[0])
            with path.open() as stream:rows=list(csv.DictReader(stream))
            self.assertEqual(rows[0]['state'],'20');self.assertIn('p_term',rows[0])

    def test_no_trace_mode_auto_closes_and_metadata_is_velocity_specific(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'FAKE.csv';port=VelocityPort()
            code,output=self.run_host(path,port,trace_enabled=False)
            self.assertEqual(code,0);self.assertTrue(port.closed)
            self.assertNotIn(0x6A,[w[3] for w in port.writes])
            session=json.loads(path.with_suffix('.velocity.session.json').read_text())
            self.assertTrue(session['complete']);self.assertFalse(session['trace_requested'])
            self.assertNotIn('pwm',session);self.assertNotIn('step_ms',session)
            self.assertEqual(session['control_period_s'],.001)

    def test_velocity_trace_cancel_and_timeout_keep_partial(self):
        for failure in ('interrupt','silent'):
            with tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'FAKE.csv';port=VelocityPort(failure=failure)
                code,output=self.run_host(path,port)
                self.assertEqual(code,1);self.assertTrue(port.closed);self.assertNotIn('[SESSION] Completed.',output)
                session=json.loads(path.with_suffix('.velocity.session.json').read_text());self.assertFalse(session['complete']);self.assertTrue(session['motor_complete'])
                trace=json.loads(path.with_suffix('.trace.json').read_text());self.assertFalse(trace['complete']);self.assertEqual(trace['received'],2)

    def test_invalid_config_rejected_before_port_open(self):
        for option,value in (('--kp','-1'),('--ki','nan'),('--target-omega','0.81'),('--pwm-limit','16'),('--accel-limit','3'),('--hold-ms','0'),('--kalman-sa','.3')):
            with patch('sys.argv',['j1_smoke.py','FAKE','--velocity-control',option,value]),patch('serial.Serial') as port,contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):host.main()
            port.assert_not_called()

    def test_snapshot_pairing_bounded_exact_timestamp(self):
        port=Port();bench=host.Bench(port,0);bench.velocity_mode=True
        port.buffer.extend(host.encode(0x92,0,sample(100,-10,16)));bench.read();self.assertEqual(bench.received,0)
        port.buffer.extend(velocity_packet(120));bench.read();self.assertEqual(bench.received,0)
        port.buffer.extend(host.encode(0x92,0,sample(120,-20,16)));bench.read()
        self.assertEqual(bench.received,1);self.assertEqual(bench.rows[0]['time_ms'],120);self.assertEqual(bench.rows[0]['host_pair_drops'],1)
        for i in range(30):port.buffer.extend(host.encode(0x92,0,sample(200+i*20,-i,16)));bench.read()
        self.assertLessEqual(len(bench.pending_snapshots),8)

    def test_analysis_excludes_idle_and_dump_from_metrics(self):
        def make(path,duration):
            with path.open('w',newline='') as stream:
                writer=StepWriter(stream,True,host.VELOCITY_FIELDS)
                for i in range(duration):
                    t=i*.02
                    state=15 if t<.65 else 16 if t<.95 else 17 if t<2.95 else 18 if t<3.25 else 19 if t<4.25 else 20
                    ref=0 if state in (15,19,20) else min(.6,max(0,(t-.65)*2)) if state==16 else .6 if state==17 else max(0,.6-(t-2.95)*2)
                    w=ref*.98;row=host.decode_sample(sample(i*20,-i,state))
                    row.update(dict.fromkeys(host.VELOCITY_FIELDS,0));row.update(omega_target=.6,omega_ref=ref,omega_hat=w,velocity_error=ref-w,applied=.1 if state in velocity.MOVING else 0,requested=.1 if state in velocity.MOVING else 0,theta_raw=i*.0001,theta_hat=i*.0001,control_flags=8 if state in velocity.MOVING else 6,estimator_status=3,host_pair_drops=0)
                    writer.writerow(row)
            path.with_suffix('.velocity.session.json').write_text(json.dumps(dict(complete=True,serial_closed=True,controller=dict(target_omega=.6,kp=.09016,ki=1.23614))))
        with tempfile.TemporaryDirectory() as folder:
            first=Path(folder)/'SYNTHETIC.csv';second=Path(folder)/'SYNTHETIC_WITH_DUMP.csv'
            make(first,220);make(second,720)
            with contextlib.redirect_stdout(io.StringIO()):a=velocity.analyze(first);b=velocity.analyze(second)
            self.assertEqual(a['tracking_ramped_reference'],b['tracking_ramped_reference'])
            self.assertEqual(a['saturation_ratio_moving'],b['saturation_ratio_moving'])
            self.assertAlmostEqual(a['steady_error_rad_s'],.012);self.assertAlmostEqual(a['steady_error_percent'],2)
            self.assertFalse(a['hardware_accuracy_validated']);self.assertEqual(a['settling_after_ramp_reaches_target_s'],0)
            self.assertTrue(first.with_suffix('.velocity.analysis.csv').exists());self.assertTrue(first.with_suffix('.velocity.png').exists())

if __name__=='__main__':unittest.main()
