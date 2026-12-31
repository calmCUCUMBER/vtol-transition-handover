"""Run ArduPilot SITL only, with frozen QuadPlane parameters and matched cases."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pilot import ROOT, run_batch
import sys,subprocess
if __name__=='__main__':
    dst=(ROOT/sys.argv[1]).resolve()
    cases=[(f'{name}_w{wind}_r{i}',wind,param,dwell)
        for i,dwell in enumerate([3.5,4,4.5,5,5.5],1)
        for wind in [0,4]
        for name,param in [('default',None),('calibrated',ROOT/'calibrated.parm')]]
    run_batch(dst,cases,4)
    subprocess.run([sys.executable,str(ROOT/'measure.py'),str(dst)],check=True)
