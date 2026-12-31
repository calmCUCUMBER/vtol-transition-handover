"""Two one-timescale controls matched to r3 of the original 14x verification."""
from pathlib import Path
import subprocess,sys,os
from concurrent.futures import ThreadPoolExecutor
os.environ['OPENBLAS_NUM_THREADS']='1'
ROOT=Path(__file__).resolve().parent

def run(wind):
    name=f'calibrated_w{wind}_r3'
    port=21620 if wind==0 else 21640
    with (dst/(name+'.txt')).open('x') as f:
        cmd=[sys.executable,'-u','simulate.py',str(dst/name),'--speedup','1','--port',str(port),'--wind',str(wind),'--settle','4.5','--params',str(ROOT/'calibrated.parm')]
        subprocess.run(cmd,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT,check=True)
if __name__=='__main__':
    dst=(ROOT/sys.argv[1]).resolve()
    dst.mkdir(parents=True)
    with ThreadPoolExecutor(2) as pool:
        list(pool.map(run,[0,4]))
    subprocess.run([sys.executable,str(ROOT/'measure.py'),str(dst)],check=True)
