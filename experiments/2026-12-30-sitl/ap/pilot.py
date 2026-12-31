"""Dedicated local simulation. Each sweep uses new directories and four ports."""
from pathlib import Path
import subprocess,sys,os
from concurrent.futures import ThreadPoolExecutor
import measure
ROOT=Path(__file__).resolve().parent
def run_batch(dest,cases,workers=4):
    dest.mkdir(parents=True)
    def run_chain(slot):
        port=21610+slot*10
        for name,wind,params,settle in cases[slot::workers]:
            cmd=[sys.executable,'-u','simulate.py',str(dest/name),'--speedup','14','--port',str(port),'--wind',str(wind),'--settle',str(settle)]
            if params:
                cmd.extend(['--params',str(params)])
            with (dest/(name+'.txt')).open('w') as f:
                subprocess.run(cmd,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT,check=True)
            metrics=measure.measure(dest/name)
            print(name+' '+str(metrics['passed']),flush=True)
    with ThreadPoolExecutor(workers) as pool:
        list(pool.map(run_chain,range(workers)))
