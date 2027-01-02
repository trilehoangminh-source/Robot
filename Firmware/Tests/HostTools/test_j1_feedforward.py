"""J1B15 software fixtures; no real motor/serial port."""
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
from j1_sysid import StepWriter
from j1_scurve import analyze
from test_j1_scurve import SCurvePort
from test_j1_kalman import sample

class FFPort(SCurvePort):
    def write(self,wire):
        msg,seq=wire[3:5]
        if msg==0x60:
            self.writes.append(wire);self.buffer.extend(host.encode(0xB0,seq,b'J1B15'+b'1234'+struct.pack('<BBIIIII',10,10,30500,host.CONFIG_LIMIT,256,256,60500)));return len(wire)
        if msg==0x71:
            self.writes.append(wire);self.buffer.extend(host.encode(0x80,seq,bytes((msg,0))))
            state=7 if self.failure=='stall' else 6 if self.failure=='stop' else 30
            payload=bytearray(sample(4000,-594,state));payload[29]=6 if self.failure=='stall' else 1 if self.failure=='stop' else 0
            self.buffer.extend(host.encode(0x92,0,payload))
            values=(4000,0,0,0,0,0,0,65536|10246,100,200,18000,20000,.5,.008,0,0,151,1,100,200,0,0,0,3000,100,200,0,8,2,0,0,0)
            self.buffer.extend(host.encode(0x93,0,struct.pack('<IffffffIIIIIffffIIIIfffIIIfIIfff',*values)));return len(wire)
        if msg==0x6D:
            self.writes.append(wire);data=struct.pack('<IBBBBIIIqqqqfffffffffffIII',10,0,0,0,0,0,0,2500,0,0,-594,-594,*([0.0]*11),0,0,4000)+struct.pack('<IIfff',1000,1500,.05,.01,.06)
            self.buffer.extend(host.encode(0xB3,seq,data));return len(wire)
        return super().write(wire)

class FeedforwardTests(unittest.TestCase):
    def test_ff_transport_and_shutdown(self):
        for failure in (None,'stall','interrupt','stop','silent'):
            with tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'SYNTHETIC.csv';port=FFPort(failure=failure)
                args=['j1_smoke.py','FAKE','--s-curve-trajectory','--model-feedforward','--trajectory-trace','--travel-limit','800','--position-limit','800','--csv',str(path)]
                with patch('serial.Serial',return_value=port),patch('sys.argv',args),patch('builtins.input',return_value='ARM START SCURVE FF J1'),patch.object(host,'console_stop',return_value=False),contextlib.redirect_stdout(io.StringIO()):code=host.main()
                self.assertEqual(code,1 if failure else 0);self.assertTrue(port.closed)
                self.assertNotIn(0x6F,[w[3] for w in port.writes]);self.assertEqual(len(next(w[6:-2] for w in port.writes if w[3]==0x71)),57)
                meta=json.loads(path.with_suffix('.scurve.session.json').read_text());self.assertTrue(meta['controller']['model_feedforward'])
                self.assertEqual(meta['controller']['model_K'],6.741397);self.assertAlmostEqual(meta['position_diagnostics']['first_fault_u_ff'],.06)
                with path.open(newline='') as stream:r=next(csv.DictReader(stream))
                self.assertIn('u_ff_velocity',r);self.assertIn('u_ff_acceleration',r);self.assertIn('u_ff',r)

    def test_invalid_ff_mode_gain_or_old_firmware_never_arms(self):
        for args in (['--model-feedforward'],['--s-curve-trajectory','--model-feedforward','--position-kp','2']):
            with patch('sys.argv',['j1_smoke.py','FAKE','--travel-limit','800','--position-limit','800',*args]),patch('serial.Serial') as port,contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):host.main()
            port.assert_not_called()
        port=SCurvePort()
        with patch('serial.Serial',return_value=port),patch('sys.argv',['j1_smoke.py','FAKE','--s-curve-trajectory','--model-feedforward','--travel-limit','800','--position-limit','800']),contextlib.redirect_stdout(io.StringIO()),self.assertRaises(RuntimeError):host.main()
        self.assertTrue(port.closed);self.assertNotIn(0x71,[w[3] for w in port.writes])

    def test_ff_analysis_and_matched_comparison(self):
        from j1_feedforward import compare
        with tempfile.TemporaryDirectory() as folder:
            paths=[]
            for ff in (False,True):
                path=Path(folder)/('SYNTHETIC_FF.csv' if ff else 'SYNTHETIC_BASE.csv');paths.append(path)
                with path.open('w',newline='') as stream:
                    writer=StepWriter(stream,True,host.VELOCITY_FIELDS+host.POSITION_FIELDS+host.TRAJECTORY_FIELDS+host.SCURVE_FIELDS+(host.FF_FIELDS if ff else ()))
                    for i in range(121):
                        from j1_scurve import plan,evaluate
                        p=plan(0,.5,.4,2,40);q,v,a,j,phase=evaluate(p,i*.025);state=27 if i<60 else 29 if i<100 else 30
                        row=host.decode_sample(sample(1000+i*25,-round(q*7445/6.28318530718),state))
                        row.update(dict.fromkeys(host.VELOCITY_FIELDS+host.POSITION_FIELDS+host.TRAJECTORY_FIELDS+host.SCURVE_FIELDS,0))
                        row.update(theta_d=q,theta_target=q,theta_hat=q,omega_d=v,omega_hat=v,omega_ref=v,alpha_d=a,jerk_d=j,phase_id=phase,profile_type=2,omega_cmd=v,estimator_status=3)
                        if ff:row.update(u_ff_velocity=v/6.741397 if state==27 else 0,u_ff_acceleration=.07293653*a/6.741397 if state==27 else 0,u_ff=(v+.07293653*a)/6.741397 if state==27 else 0)
                        row['u_unsaturated']=row.get('u_ff',0);writer.writerow(row)
                cfg=dict(target_position=.5,duration_ms=1500,cruise_velocity=.4,profile_accel=2,profile_jerk=40,position_tolerance=.01,arrival_velocity=.05,position_kp=3,velocity_limit=.6,accel_limit=2,pwm_limit=.15,travel_limit=800,position_limit=800,kp=.18032,ki=2.47229,model_feedforward=ff,model_K=6.741397,model_tau=.07293653)
                diag=dict(flags=10,trajectory_start_ms=1000,final_count=-592,pwm_off_count=-592)
                meta=dict(complete=True,motor_complete=True,controller=cfg,position_diagnostics=diag,kalman_sa=.1,kalman_r=5.93538762e-8,cpr=7445,encoder_sign=-1)
                path.with_suffix('.scurve.session.json').write_text(json.dumps(meta))
            with contextlib.redirect_stdout(io.StringIO()):result=compare(*paths,Path(folder)/'COMPARISON')
            self.assertTrue(result['matched_profile']);self.assertFalse(result['hardware_conditions_verified'])
            self.assertLess(result['feedforward']['feedforward']['component_consistency_peak'],1e-12)
            self.assertTrue(paths[1].with_suffix('.scurve.feedforward.png').exists())
            meta=json.loads(paths[1].with_suffix('.scurve.session.json').read_text());meta['controller']['profile_accel']=1.5;paths[1].with_suffix('.scurve.session.json').write_text(json.dumps(meta))
            with self.assertRaises(ValueError):compare(*paths,Path(folder)/'INVALID')

if __name__=='__main__':unittest.main()
