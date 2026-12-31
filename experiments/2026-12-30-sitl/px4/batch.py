from fly import *
import concurrent.futures as cf,traceback
def batch(spec,jobs=3,speed=3,offset=0,stagger=0):
 def job(i):
  time.sleep(stagger*i)
  for name,w,seed,pars in spec[i::jobs]:
   try:
    execute(Path(name),i+1+offset,w,seed,speed,pars,True)
    from screen import analyze
    print(name,' '.join('%.2f'%x for x in analyze(Path(name))),flush=True)
   except Exception:
    print(name,'failed',flush=True);traceback.print_exc()
 with cf.ThreadPoolExecutor(jobs) as pool:list(pool.map(job,range(jobs)))
