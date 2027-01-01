"""J1B14 offline test fixtures only; never opens a real COM port."""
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
import j1_scurve as tool
import j1_smoke as host
from j1_sysid import StepWriter
from test_j1_trajectory import TrajectoryPort,ROOT
from test_j1_kalman import sample

class SCurvePort(TrajectoryPort):
    def write(self,wire):
        msg,seq=wire[3:5]
        if msg==0x60:
            self.writes.append(wire);self.buffer.extend(host.encode(0xB0,seq,b'J1B14'+b'1234'+struct.pack('<BBIIIII',10,10,30500,host.CONFIG_LIMIT,256,256,60500)));return len(wire)
        if msg==0x6F:
            self.writes.append(wire);self.buffer.extend(host.encode(0x80,seq,bytes((msg,0))))
            state=7 if self.failure=='stall' else 6 if self.failure=='stop' else 30
            payload=bytearray(sample(4000,-583,state));payload[29]=6 if self.failure=='stall' else 1 if self.failure=='stop' else 0
            self.buffer.extend(host.encode(0x92,0,payload))
            data=struct.pack('<IffffffIIIIIffffIIIIfffIIIfII',4000,0,0,0,0,0,0,6,100,200,18000,20000,.5,.008,0,0,151,1,100,200,0,0,0,3000,100,200,0,8,2)
            self.buffer.extend(host.encode(0x93,0,data));return len(wire)
        if msg==0x6D:
            self.writes.append(wire)
            data=struct.pack('<IBBBBIIIqqqqfffffffffffIII',10,0,0,0,0,0,0,2500,0,0,-583,-583,*([0.0]*11),0,0,4000)+struct.pack('<II',1000,1500)
            self.buffer.extend(host.encode(0xB3,seq,data));return len(wire)
        if msg==0x70:
            self.writes.append(wire);data=struct.pack('<fffffffffffIIIq',.05,.15,.05,1,.05,.15,.05,1.6 if self.failure=="plan_bad" else 1.5,40,2,.4,3,1001,1064,-1)
            self.buffer.extend(host.encode(0xB4,seq,data));return len(wire)
        if msg==0x69 and self.failure=='silent' and struct.unpack('<H',wire[10:12])[0]==2:
            self.writes.append(wire);return len(wire)
        return super().write(wire)

class SCurveTests(unittest.TestCase):
    def test_golden_phase_cases_and_continuity(self):
        p=tool.plan(0,.5,.4,2,40)
        for a,b in zip(p['dt'],(.05,.15,.05,1,.05,.15,.05)):self.assertAlmostEqual(a,b,places=12)
        self.assertEqual(p['duration_ms'],1500);self.assertAlmostEqual(tool.evaluate(p,.15)[1],.25)
        with (ROOT/'Firmware/Tests/Fixtures/j1_scurve_golden.csv').open(newline='') as stream:
            for r in csv.DictReader(stream):
                p=tool.plan(0,float(r['target']),float(r['V']),float(r['A']),float(r['J']))
                values=tool.evaluate(p,float(r['elapsed_s']))
                for value,k in zip(values,('theta','omega','alpha','jerk')):self.assertAlmostEqual(value,float(r[k]),places=11)
        for target,V in ((.5,.4),(-.5,.4),(.05,.4),(.001,.4),(.02,.05),(0,.4)):
            p=tool.plan(0,target,V,2,40)
            for i in range(1,7):
                t=sum(p['dt'][:i])
                if t<=0 or t>=p['total_s']:continue
                l=tool.evaluate(p,t-1e-8);r=tool.evaluate(p,t+1e-8)
                for a,b in zip(l[:3],r[:3]):self.assertLess(abs(a-b),1e-6)
            self.assertEqual(tool.evaluate(p,p['total_s'])[:4],(target,0,0,0))

    def test_invalid_cli_never_opens_serial(self):
        for option,value in (('--profile-jerk','0'),('--profile-jerk','nan'),('--profile-jerk','1001'),('--profile-accel','3'),('--cruise-velocity','.7'),('--velocity-limit','inf'),('--target-position','1.1'),('--position-timeout-ms','1000'),('--position-limit','256')):
            with patch('sys.argv',['j1_smoke.py','FAKE','--s-curve-trajectory','--travel-limit','25000','--position-limit','25000',option,value]),patch('serial.Serial') as port,contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):host.main()
            port.assert_not_called()

    def test_host_transport_safety_partial_and_auto_close(self):
        for failure in (None,'stall','interrupt','stop','silent','plan_bad'):
            with tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'SYNTHETIC.csv';port=SCurvePort(failure=failure)
                args=['j1_smoke.py','FAKE','--s-curve-trajectory','--trajectory-trace','--travel-limit','25000','--position-limit','25000','--csv',str(path)]
                with patch('serial.Serial',return_value=port),patch('sys.argv',args),patch('builtins.input',return_value='ARM START SCURVE J1'),patch.object(host,'console_stop',return_value=False),contextlib.redirect_stdout(io.StringIO()):code=host.main()
                self.assertEqual(code,1 if failure else 0);self.assertTrue(port.closed)
                cfg=next(w[6:-2] for w in port.writes if w[3]==0x6F);self.assertEqual(len(cfg),57)
                self.assertNotIn(0x6E,[w[3] for w in port.writes]);self.assertNotIn(0x6C,[w[3] for w in port.writes])
                meta=json.loads(path.with_suffix('.scurve.session.json').read_text());self.assertEqual(meta['mode'],'s_curve_trajectory')
                self.assertTrue(meta['serial_closed']);self.assertEqual(meta['complete'],not bool(failure))
                if failure!='plan_bad':self.assertAlmostEqual(meta['scurve_diagnostics']['nominal_total_s'],1.5)
                with path.open(newline='') as stream:row=next(csv.DictReader(stream))
                self.assertEqual(row['profile_type'],'2');self.assertEqual(row['phase_id'],'8');self.assertIn('jerk_d',row)
                if failure in ('interrupt','silent'):self.assertFalse(json.loads(path.with_suffix('.trace.json').read_text())['complete'])

    def test_analysis_scope_startup_wrap_and_jerk(self):
        for partial in (False,True):
            with tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'SYNTHETIC.csv';p=tool.plan(0,.5,.4,2,40)
                with path.open('w',newline='') as stream:
                    w=StepWriter(stream,True,host.VELOCITY_FIELDS+host.POSITION_FIELDS+host.TRAJECTORY_FIELDS+host.SCURVE_FIELDS)
                    for i in range(7 if partial else 121):
                        q,v,a,j,phase=tool.evaluate(p,i*.025);state=27 if i<60 else 29 if i<100 else 30
                        row=host.decode_sample(sample(1000+i*25,-round(q*7445/(2*math.pi)),state))
                        row.update(dict.fromkeys(host.VELOCITY_FIELDS+host.POSITION_FIELDS+host.TRAJECTORY_FIELDS+host.SCURVE_FIELDS,0))
                        row.update(theta_d=q,theta_target=q,theta_hat=q,omega_hat=v,omega_ref=v,omega_d=v,alpha_d=a,jerk_d=j,phase_id=phase,profile_type=2,omega_cmd=v,estimator_status=3)
                        w.writerow(row)
                cfg=dict(target_position=.5,duration_ms=1500,cruise_velocity=.4,profile_accel=2,profile_jerk=40,position_tolerance=.01,arrival_velocity=.05)
                diag=dict(flags=10,trajectory_start_ms=1000,final_count=-592,pwm_off_count=-592)
                startup=dict(startup_flags=3,first_nonzero_pwm_ms=0xfffffff0,first_encoder_count_ms=0x10)
                path.with_suffix('.scurve.session.json').write_text(json.dumps(dict(complete=not partial,motor_complete=not partial,controller=cfg,position_diagnostics=diag,scurve_diagnostics=startup)))
                from j1_kalman import POSITION_TRACE_FIELDS
                with path.with_suffix('.trace.csv').open('w',newline='') as stream:
                    writer=csv.DictWriter(stream,POSITION_TRACE_FIELDS);writer.writeheader()
                    for index,phase in enumerate((1,2,2)):
                        row=dict.fromkeys(POSITION_TRACE_FIELDS,0);row.update(index=index,time_ms=1049+index,status=3|(27<<8),control_flags=8|(phase<<8)|(2<<12));writer.writerow(row)
                path.with_suffix('.trace.json').write_text(json.dumps(dict(complete=True,samples=3,received=3)))
                with contextlib.redirect_stdout(io.StringIO()):r=tool.analyze(path)
                self.assertEqual(r['metrics_scope'],'partial_tracking_window' if partial else 'full_nominal_tracking_window')
                self.assertEqual(r['startup_delay_ms'],32);self.assertEqual(r['position_tracking_rad']['rmse'],0)
                self.assertTrue(path.with_suffix('.scurve.jerk.png').exists());self.assertFalse(r['hardware_validated'])
                with path.with_suffix('.scurve.trace.analysis.csv').open(newline='') as stream:tr=list(csv.DictReader(stream))
                self.assertEqual(tr[0]['phase_id_mcu'],'1');self.assertEqual(float(tr[0]['nominal_jerk_from_phase']),40);self.assertEqual(float(tr[1]['nominal_jerk_from_phase']),0)

if __name__=='__main__':unittest.main()
