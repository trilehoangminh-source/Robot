import contextlib
import csv
import io
import math
from pathlib import Path
import tempfile
import unittest
import json
from j1_sysid import StepWriter, analyze

class SysIdTests(unittest.TestCase):
    def test_actual_interval_and_wrap(self):
        from j1_smoke import FIELDS
        stream=io.StringIO(); writer=StepWriter(stream)
        def row(t,c):
            r=dict.fromkeys(FIELDS,0);r.update(time_ms=t,accumulated=c,relative_position_counts=c,state=11);return r
        writer.writerow(row(0xfffffff0,0));writer.writerow(row(14,-30))
        rows=list(csv.DictReader(io.StringIO(stream.getvalue())))
        self.assertAlmostEqual(float(rows[1]['omega_rad_s']),2*math.pi/7445*1000)

    def test_synthetic_first_order_and_rejection(self):
        # Synthetic fixture only: never presented as motor measurement.
        from j1_smoke import FIELDS
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'SYNTHETIC.csv'
            fields=FIELDS+('theta_rad','omega_rad_s','omega_rpm')
            with path.open('w',newline='') as stream:
                w=csv.DictWriter(stream,fields);w.writeheader()
                for i in range(180):
                    t=i*.02; u=.15 if .5<=t<2.5 else 0
                    v=3*(1-math.exp(-(t-.5)/.15)) if t>=.5 else 0
                    if t>=2.5:v=3*math.exp(-(t-2.5)/.15)
                    r=dict.fromkeys(fields,0);r.update(time_ms=i*20,applied=u,requested=u,omega_rad_s=v,state=11 if u else 9)
                    w.writerow(r)
            meta=path.with_suffix('.step.json');meta.write_text(json.dumps(dict(complete=True,pwm=.15,step_ms=2000)))
            with contextlib.redirect_stdout(io.StringIO()): result=analyze(path)
            self.assertTrue(result['valid']);self.assertAlmostEqual(result['K'],20,delta=1)
            self.assertAlmostEqual(result['tau_s'],.15,delta=.04)
            meta.write_text(json.dumps(dict(complete=False)))
            with contextlib.redirect_stdout(io.StringIO()): result=analyze(path)
            self.assertFalse(result['valid'])

if __name__=='__main__':unittest.main()
