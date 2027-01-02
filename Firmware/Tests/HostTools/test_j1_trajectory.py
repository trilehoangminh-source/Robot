"""Offline J1B13 fixtures. No hardware/GUI Host import and no COM access."""
import ast
import contextlib
import csv
import io
import json
import math
from pathlib import Path
import struct
import tempfile
import typing
import unittest
from unittest.mock import patch
import numpy as np
import j1_smoke as host
import j1_trajectory as tool
from j1_sysid import StepWriter
from test_j1_position import PositionPort
from test_j1_kalman import sample

ROOT=Path(__file__).resolve().parents[3]

class TrajectoryPort(PositionPort):
    def write(self,wire):
        msg,seq=wire[3:5]
        if msg==0x60:
            self.writes.append(wire);self.buffer.extend(host.encode(0xB0,seq,b'J1B13'+b'1234'+struct.pack('<BBIIIII',10,10,30500,host.CONFIG_LIMIT,256,256,60500)));return len(wire)
        if msg==0x6E:
            self.writes.append(wire);self.buffer.extend(host.encode(0x80,seq,bytes((msg,0))))
            state=7 if self.failure=='stall' else 6 if self.failure=='stop' else 30
            payload=bytearray(sample(4000,-583,state));payload[29]=6 if self.failure=='stall' else 1 if self.failure=='stop' else 0
            self.buffer.extend(host.encode(0x92,0,payload))
            self.buffer.extend(host.encode(0x93,0,struct.pack('<IffffffIIIIIffffIIIIfffIII',4000,0,0,0,0,0,0,6,100,200,18000,20000,.5,.008,0,0,201,1,100,200,0,0,0,2000,100,200)))
            return len(wire)
        if msg==0x6D:
            self.writes.append(wire)
            payload=struct.pack('<IBBBBIIIqqqqfffffffffffIII',10,0,0,0,0,0,0,3000,0,0,-583,-583,*([0.0]*11),0,0,4000)+struct.pack('<II',1000,2000)
            self.buffer.extend(host.encode(0xB3,seq,payload));return len(wire)
        return super().write(wire)

class QuinticTests(unittest.TestCase):
    def test_host_golden_vectors_and_derivatives(self):
        source=ROOT/'Host/host_computer_spg30e/kinematics_spg30e.py'
        node=next(n for n in ast.walk(ast.parse(source.read_text(encoding='utf-8-sig'))) if isinstance(n,ast.FunctionDef) and n.name=='time_scaling_arrays')
        node.decorator_list=[];ns={'np':np,'Tuple':typing.Tuple}
        exec(compile(ast.Module(body=[node],type_ignores=[]),'<read-only Host formula>','exec'),ns)
        with (ROOT/'Firmware/Tests/Fixtures/j1_quintic_golden.csv').open(newline='') as stream:
            for r in csv.DictReader(stream):
                start,target=float(r['start']),float(r['target']);duration,elapsed=int(r['duration_ms']),int(r['elapsed_ms'])
                s,sd,sdd=ns['time_scaling_arrays'](np.array([min(elapsed/duration,1)]),duration/1000)
                expected=(start+(target-start)*s[0],(target-start)*sd[0],(target-start)*sdd[0])
                for a,b,c in zip(tool.evaluate(start,target,duration,elapsed),expected,(float(r['theta']),float(r['omega']),float(r['alpha']))):
                    self.assertAlmostEqual(a,b,places=12);self.assertAlmostEqual(a,c,places=12)
        self.assertEqual(tool.evaluate(0,.5,2000,2000),(.5,0,0))
        for bad in (0,-1,10001,float('nan')):
            with self.assertRaises(ValueError):tool.evaluate(0,.5,bad,0)

    def test_infeasible_invalid_never_opens_serial(self):
        for option,value in (('--trajectory-duration-ms','1000'),('--trajectory-duration-ms','0'),('--target-position','1.1'),('--target-position','nan'),('--velocity-limit','.7'),('--accel-limit','.1'),('--position-timeout-ms','2000'),('--position-limit','256')):
            with patch('sys.argv',['j1_smoke.py','FAKE','--quintic-trajectory','--travel-limit','25000','--position-limit','25000',option,value]),patch('serial.Serial') as port,contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):host.main()
            port.assert_not_called()

    def test_trajectory_lifecycle_transfer_stop_and_partial(self):
        for failure in (None,'stall','interrupt','stop'):
            with tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'SYNTHETIC.csv';port=TrajectoryPort(failure=failure)
                args=['j1_smoke.py','FAKE','--quintic-trajectory','--trajectory-trace','--travel-limit','25000','--position-limit','25000','--csv',str(path)]
                with patch('serial.Serial',return_value=port),patch('sys.argv',args),patch('builtins.input',return_value='ARM START QUINTIC J1'),patch.object(host,'console_stop',return_value=False),contextlib.redirect_stdout(io.StringIO()):code=host.main()
                self.assertEqual(code,1 if failure else 0);self.assertTrue(port.closed)
                cfg=next(w[6:-2] for w in port.writes if w[3]==0x6E);self.assertEqual(len(cfg),49)
                self.assertEqual(struct.unpack('<f',cfg[8:12])[0],3)
                self.assertNotIn(0x6C,[w[3] for w in port.writes]);self.assertNotIn(0x6B,[w[3] for w in port.writes])
                meta=json.loads(path.with_suffix('.trajectory.session.json').read_text())
                self.assertEqual(meta['mode'],'quintic_trajectory');self.assertEqual(meta['telemetry_period_ms'],25)
                self.assertEqual(meta['complete'],not bool(failure));self.assertTrue(meta['serial_closed'])
                self.assertEqual(meta['position_diagnostics']['trajectory_start_ms'],1000)
                if failure=='stall':self.assertEqual(meta['motor_fault'],'NO_COUNTS');self.assertTrue(meta['trace_complete'])
                if failure=='interrupt':self.assertEqual(json.loads(path.with_suffix('.trace.json').read_text())['received'],2)
                with path.open(newline='') as stream:row=next(csv.DictReader(stream))
                self.assertIn('theta_d',row);self.assertEqual(float(row['trajectory_elapsed_ms']),2000)

    def test_analysis_tracking_metrics_and_no_upsampling(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'SYNTHETIC_ONLY.csv'
            with path.open('w',newline='') as stream:
                writer=StepWriter(stream,True,host.VELOCITY_FIELDS+host.POSITION_FIELDS+host.TRAJECTORY_FIELDS)
                for i in range(151):
                    stamp=1000+i*25;dt=min(i*25,2000);theta,omega,alpha=tool.evaluate(0,.5,2000,dt)
                    state=27 if i<80 else 29 if i<120 else 30
                    row=host.decode_sample(sample(stamp,-round(theta*7445/(2*math.pi)),state))
                    row.update(dict.fromkeys(host.VELOCITY_FIELDS+host.POSITION_FIELDS+host.TRAJECTORY_FIELDS,0))
                    row.update(theta_d=theta,theta_target=theta,omega_d=omega,alpha_d=alpha,omega_hat=omega,theta_hat=theta,
                        estimator_status=3,omega_ref=omega,trajectory_elapsed_ms=dt,omega_cmd=omega)
                    writer.writerow(row)
            cfg=dict(target_position=.5,duration_ms=2000,position_tolerance=.01,arrival_velocity=.05)
            diag=dict(flags=10,trajectory_start_ms=1000,final_count=-592,pwm_off_count=-592)
            path.with_suffix('.trajectory.session.json').write_text(json.dumps(dict(complete=True,motor_complete=True,controller=cfg,position_diagnostics=diag)))
            from j1_kalman import POSITION_TRACE_FIELDS
            with path.with_suffix('.trace.csv').open('w',newline='') as stream:
                writer=csv.DictWriter(stream,POSITION_TRACE_FIELDS);writer.writeheader()
                for index in range(3):
                    row=dict.fromkeys(POSITION_TRACE_FIELDS,0);row.update(index=index,time_ms=1000+index,status=3|(27<<8) if index<2 else 2|(7<<8));writer.writerow(row)
            path.with_suffix('.trace.json').write_text(json.dumps(dict(complete=True,received=3,samples=3)))
            with contextlib.redirect_stdout(io.StringIO()):r=tool.analyze(path)
            self.assertEqual(r['tracking_samples'],80);self.assertEqual(r['position_tracking_rad']['rmse'],0)
            self.assertEqual(r['velocity_tracking_vs_omega_d_rad_s']['rmse'],0)
            self.assertEqual(r['velocity_tracking_vs_omega_ref_rad_s']['rmse'],0)
            self.assertTrue(r['arrival_success']);self.assertEqual(r['confirmed_done_time_from_trajectory_start_s'],3)
            self.assertTrue(path.with_suffix('.trajectory.png').exists())
            self.assertTrue(r['trace']['verified'])
            with path.with_suffix('.trajectory.trace.analysis.csv').open(newline='') as stream:derived=list(csv.DictReader(stream))
            self.assertEqual(len(derived),3);self.assertEqual(derived[2]['theta_d'],'')

if __name__=='__main__':unittest.main()
