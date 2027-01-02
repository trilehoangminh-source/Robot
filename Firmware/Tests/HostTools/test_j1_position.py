"""J1B11 offline fixtures only; no serial hardware."""
import contextlib
import csv
import io
import json
import math
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch
import j1_smoke as host
import j1_position as position
from j1_sysid import StepWriter
from test_j1_kalman import sample
from test_j1_velocity import VelocityPort

class PositionPort(VelocityPort):
    def write(self,wire):
        msg,seq=wire[3:5]
        if msg==0x6C:
            self.writes.append(wire);self.buffer.extend(host.encode(0x80,seq,bytes((msg,0))))
            payload=bytearray(sample(4000,-583,7 if self.failure=='stall' else 24))
            if self.failure=='stall':payload[29]=6
            self.buffer.extend(host.encode(0x92,0,payload))
            values=struct.pack('<IffffffIIIIIffffIIII',4000,.016,0,0,0,0,0,6,100,200,18000,20000,.5,.008,.016,.016,201,1,100,200)
            self.buffer.extend(host.encode(0x93,0,values));return len(wire)
        if msg==0x6D:
            if self.failure=='diagnostics':raise TimeoutError('FAKE diagnostic reply absent')
            self.writes.append(wire)
            self.buffer.extend(host.encode(0xB3,seq,struct.pack('<IBBBBIIIqqqqfffffffffffIII',3,0,0,0,0,0,2500,2600,0,-570,-583,-583,*([0.0]*11),0,0,4000)))
            return len(wire)
        if msg==0x69:
            index=struct.unpack('<H',wire[10:12])[0];self.writes.append(wire)
            if self.failure=='interrupt' and index==2:raise KeyboardInterrupt
            self.buffer.extend(host.encode(0xB1,seq,struct.pack('<HIqfffiIfffIfI',index,1000+index,-index,.1,.01,.1,-1,3|(22<<8),.6,.05,.1,8,.4,index//10)))
            return len(wire)
        return super().write(wire)

class PositionTests(unittest.TestCase):
    def test_missing_diagnostics_closes_port_and_preserves_trace(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'FAKE.csv';port=PositionPort(failure='diagnostics')
            with patch('serial.Serial',return_value=port),patch('sys.argv',['j1_smoke.py','FAKE','--position-control','--position-trace','--travel-limit','25000','--position-limit','25000','--csv',str(path)]),patch('builtins.input',return_value='ARM START POSITION J1'),patch.object(host,'console_stop',return_value=False),contextlib.redirect_stdout(io.StringIO()) as output:
                code=host.main()
            self.assertEqual(code,1);self.assertTrue(port.closed)
            session=json.loads(path.with_suffix('.position.session.json').read_text())
            self.assertFalse(session['complete']);self.assertTrue(session['motor_complete']);self.assertTrue(session['trace_complete'])
            self.assertIn('diagnostic reply absent',session['diagnostics_error'])
            self.assertIn('complete=false',output.getvalue())

    def test_braking_configuration_and_envelope(self):
        self.assertAlmostEqual(position.braking_threshold(.2,0,2,.012),.012)
        high=position.braking_threshold(.6,.3,2,.012)
        self.assertGreater(high,.11)
        self.assertGreater(position.braking_threshold(.2,.7,2,.012),high)
        self.assertEqual(high,position.braking_threshold(-.6,-.3,2,.012))
        for option,value in (('--target-position','.012'),('--min-moving-velocity','.15'),('--min-moving-velocity','.7'),('--braking-distance','.011'),('--braking-distance','nan'),('--velocity-limit','.8')):
            with patch('sys.argv',['j1_smoke.py','FAKE','--position-control','--travel-limit','25000','--position-limit','25000',option,value]),patch('serial.Serial') as port,contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):host.main()
            port.assert_not_called()

    def test_diagnostic_decoder_and_streamed_braking_columns(self):
        class Bench:
            def request(self,*args):
                return struct.pack('<IBBBBIIIqqqqfffffffffffIII',7,6,25,4,0,3000,2800,3000,570,560,570,571,*([.01]*11),0,1,4200)
        d=position.collect_diagnostics(Bench(),b'1234')
        self.assertEqual(d['first_fault_reason'],6)
        self.assertEqual(d['first_fault_state'],25)
        self.assertEqual(d['final_count'],571)
        self.assertEqual(d['estimator_failure_count'],0)
        self.assertEqual(d['estimator_lifecycle_invalid_count'],1)
        stream=io.StringIO();w=StepWriter(stream,True,host.VELOCITY_FIELDS+host.POSITION_FIELDS,position_config=dict(accel_limit=2,braking_distance=.012))
        row=host.decode_sample(sample(3000,-570,25));row.update(dict.fromkeys(host.VELOCITY_FIELDS+host.POSITION_FIELDS,0))
        row.update(control_flags=32,omega_ref=.15,omega_hat=.2);w.writerow(row)
        row=next(csv.DictReader(io.StringIO(stream.getvalue())))
        self.assertEqual(row['minimum_velocity_active'],'0');self.assertEqual(row['braking_active'],'1')

    def test_position_command_full_transfer_and_auto_close(self):
        for failure in (None,'interrupt','stall'):
            with tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'FAKE.csv';port=PositionPort(failure=failure)
                with patch('serial.Serial',return_value=port),patch('sys.argv',['j1_smoke.py','FAKE','--position-control','--position-trace','--travel-limit','25000','--position-limit','25000','--csv',str(path)]),patch('builtins.input',return_value='ARM START POSITION J1'),patch.object(host,'console_stop',return_value=False),contextlib.redirect_stdout(io.StringIO()) as output:
                    code=host.main()
                self.assertEqual(code,1 if failure else 0);self.assertTrue(port.closed)
                cfg=next(w[6:-2] for w in port.writes if w[3]==0x6C)
                self.assertEqual(len(cfg),53);self.assertEqual(struct.unpack('<f',cfg[4:8])[0],.5)
                session=json.loads(path.with_suffix('.position.session.json').read_text());self.assertEqual(session['mode'],'position')
                self.assertAlmostEqual(session['controller']['kp'],.18032);self.assertEqual(session['complete'],not bool(failure))
                meta=json.loads(path.with_suffix('.trace.json').read_text());self.assertEqual(meta['record_format'],'position56');self.assertEqual(meta['total_timeout_s'],180)
                self.assertEqual(meta['received'],2 if failure=='interrupt' else 1000)
                if failure=='stall':self.assertTrue(session['trace_complete']);self.assertEqual(session['motor_fault'],'NO_COUNTS')
                if not failure:self.assertIn('[SESSION] Completed. Serial port closed.',output.getvalue())
                self.assertNotIn(0x6B,[w[3] for w in port.writes])

    def test_invalid_position_config_never_opens_port(self):
        for option,value in (('--target-position','1.1'),('--position-kp','nan'),('--position-tolerance','.02'),('--arrival-velocity','.1'),('--kp','.1'),('--position-limit','256')):
            with patch('sys.argv',['j1_smoke.py','FAKE','--position-control','--travel-limit','25000','--position-limit','25000',option,value]),patch('serial.Serial') as port,contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):host.main()
            port.assert_not_called()

    def test_analysis_moving_only_and_final_outcome(self):
        def make(path,duration):
            with path.open('w',newline='') as stream:
                writer=StepWriter(stream,True,host.VELOCITY_FIELDS+host.POSITION_FIELDS)
                for i in range(duration):
                    time=i*.02;state=21 if time<.65 else 22 if time<2.65 else 23 if time<3.65 else 24
                    theta=0 if state==21 else .5*(1-math.exp(-2*(time-.65))) if state==22 else .492
                    omega=math.exp(-2*(time-.65)) if state==22 else 0
                    row=host.decode_sample(sample(i*20,-round(theta*7445/(2*math.pi)),state));row.update(dict.fromkeys(host.VELOCITY_FIELDS+host.POSITION_FIELDS,0))
                    row.update(theta_raw=theta,theta_hat=theta,omega_hat=omega,theta_target=.5,position_error=.5-theta,outer_request=2*(.5-theta),outer_limited=min(.6,2*(.5-theta)),omega_ref=min(.6,2*(.5-theta)) if state==22 else 0,applied=.1 if state==22 else 0,requested=.1 if state==22 else 0,estimator_status=3,arrival_candidate=int(state>=23))
                    writer.writerow(row)
            path.with_suffix('.position.session.json').write_text(json.dumps(dict(complete=True,serial_closed=True,controller=dict(target_position=.5,position_tolerance=.01,arrival_velocity=.05,velocity_limit=.6))))
        with tempfile.TemporaryDirectory() as folder:
            first=Path(folder)/'SYNTHETIC.csv';second=Path(folder)/'SYNTHETIC_DUMP.csv';make(first,200);make(second,700)
            with contextlib.redirect_stdout(io.StringIO()):a=position.analyze(first);b=position.analyze(second)
            self.assertEqual(a['position_rmse_moving'],b['position_rmse_moving']);self.assertTrue(a['arrival_success'])
            self.assertLess(a['absolute_final_error_rad'],.01);self.assertFalse(a['hardware_accuracy_validated'])
            self.assertTrue(first.with_suffix('.position.png').exists());self.assertTrue(first.with_suffix('.position.analysis.csv').exists())
            # Fault endpoint and post-dump observed position remain separate.
            meta=json.loads(first.with_suffix('.position.session.json').read_text());meta['complete']=False
            d=dict.fromkeys(position.DIAGNOSTIC_FIELDS,0)
            d.update(flags=7,first_fault_reason=16,first_fault_ms=3650,first_fault_count=-581,
                     braking_ms=2500,pwm_off_ms=2600,pwm_off_count=-581,final_count=-580,
                     estimator_lifecycle_invalid_count=1)
            meta['position_diagnostics']=d
            first.with_suffix('.position.session.json').write_text(json.dumps(meta))
            with first.open(newline='') as stream:rows=list(csv.DictReader(stream));fields=rows[0].keys()
            for row in rows:
                if row['state']=='24':row.update(state=7,reason=16,estimator_status=2)
            with first.open('w',newline='') as stream:
                writer=csv.DictWriter(stream,fields);writer.writeheader();writer.writerows(rows)
            with contextlib.redirect_stdout(io.StringIO()):failed=position.analyze(first)
            self.assertEqual(failed['first_fault']['reason'],16)
            self.assertFalse(failed['arrival_success']);self.assertIsNone(failed['final_estimated_error_rad'])
            self.assertEqual(failed['residual_observed_counts'],1)
            self.assertAlmostEqual(failed['final_observed_error_rad'],.0105107484)
            self.assertEqual(failed['braking_duration_ms'],100)

if __name__=='__main__':unittest.main()
