from pathlib import Path
from pyulog import ULog
import numpy as np,sys,json
def analyze(p,verbose=False):
 u=ULog(str(next((p/'run/log').glob('*/*.ulg'))))
 def d(k):return u.get_dataset(k).data
 def t(k):return d(k)['timestamp']*1e-6
 s=d('vehicle_status');ts=t('vehicle_status')
 T=ts[s['in_transition_to_fw']>0][0]
 H=ts[(s['vehicle_type']==2)&(s['in_transition_mode']==0)&(ts>T)][0]
 x=np.arange(-6,30.01,.04)
 def v(key,k): return np.interp(H+x,t(key),d(key)[k])
 def g(k):return v('vehicle_local_position_groundtruth',k)
 z=-g('z')+d('vehicle_local_position_groundtruth')['z'][0]
 ve=g('vy');vn=g('vx')
 va=v('airspeed_validated','calibrated_airspeed_m_s')
 roll,pitch,yaw=ang=[np.rad2deg(x) for x in euler(*[v('vehicle_attitude_groundtruth',f'q[{i}]') for i in range(4)])]
 post=x>=-1e-4; win=(x>=T-H);end=x>25
 if verbose:
  print('sample min max',T,H,ts[-1]);print('t,h,vD,Va,roll,pitch,pitch_sp,est_h,east,Vn,Ve')
  for i in range(0,len(x),10):
   if x[i]<8 or i%50==0: print(' '.join('%6.2f'%k[i] for k in (x,z,g('vz'),va,roll,pitch,v('vehicle_attitude_setpoint','pitch_body')*57.296,-v('vehicle_local_position','z'),g('y'),vn,ve)))
 return [H-T,z[post][0],min(z[win]),max(z[win]),max(g('vz')[win]),max(abs(roll[win])),min(pitch[win]),max(pitch[win]),min(va[post]),max(va[post]),z[-1],pitch[-1],g('y')[-1],np.ptp(z[end]),np.ptp(pitch[end]),ts[-1]-H]
def euler(w,x,y,z):return np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y)),np.arcsin(np.clip(2*(w*y-z*x),-1,1)),np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))
if __name__=='__main__':
 print('name    T  hH   hmin   hmax  sink rollmax pmin pmax Vmin Vmax hend pend eastend hp-p pp-p len')
 for p in sys.argv[1:]:
  try:print(Path(p).name,' '.join('%.2f'%a for a in analyze(Path(p),len(sys.argv)==2)))
  except Exception as e: print(p,'ERROR',e)
