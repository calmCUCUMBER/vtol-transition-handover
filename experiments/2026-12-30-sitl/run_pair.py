"""Repeat the calibrated baseline at 1x on the two local software simulators only."""
from pathlib import Path
import os, argparse,subprocess as sp,sys,csv,concurrent.futures as cf,time
root=Path(__file__).resolve().parent
def simulate(job):
    platform,wind=job
    cwd=root/platform
    dest=out/platform
    name='calibrated_w%d_r3'%wind
    path=dest/name
    if platform=='ap':
        cmd=['simulate.py',str(path),'--speedup','1','--port',str(21620+5*wind),'--params',str(cwd/'calibrated.parm'),'--settle','4.5','--wind',str(wind)]
    else:
        time.sleep(1 if wind==0 else 3)
        cmd=['fly.py',str(path),'--inst',str(6+wind//4),'--sensor','--params',(cwd/'calibrated.json').read_text(),'--wind',str(wind),'--speed','1','--seed',str(opt.seed)]
    with (dest/(name+'.txt')).open('x') as log:
        sp.run([sys.executable,'-u']+cmd,cwd=cwd,check=True,stdout=log,stderr=sp.STDOUT)
    return platform,wind
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('new_output',type=Path)
    parser.add_argument('--seed',type=int,default=916,help='Gazebo and pressure RNG only')
    opt=parser.parse_args()
    if not os.environ.get('ARDUPILOT_ROOT') or not os.environ.get('CH3_PX4_ROOT'):
        parser.error('Set ARDUPILOT_ROOT and CH3_PX4_ROOT first. See README.md.')
    sp.run([sys.executable, 'check_external.py'],cwd=root/'px4',check=True)
    out=opt.new_output.resolve();out.mkdir(exist_ok=False,parents=True)
    for p in ['ap','px4']:
        (out/p).mkdir()
        sp.run(['sha256sum','-c','checksums.txt'],cwd=root/p,check=True)
    with cf.ThreadPoolExecutor(4) as ex:
        for platform,w in ex.map(simulate,[(k,w) for k in ['ap','px4'] for w in (0,4)]):
            print(platform,w,'finished',flush=True)
    passed=[]
    for p in ['ap','px4']:
        sp.run([sys.executable,'measure.py',str(out/p)],cwd=root/p,check=True)
        with (out/p/'metrics.csv').open() as f:
            rows=list(csv.DictReader(f));assert len(rows)==2
            for row in rows:
                print(p,row['case'],'pass',row['passed'],'low',round(float(row['min_h_all']),3),'high',round(float(row['max_h_all']),3))
                passed.append(row['passed']=='True')
    if not all(passed):raise SystemExit('A check failed. See metrics.csv in each platform subfolder.')
