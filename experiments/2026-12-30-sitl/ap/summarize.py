"""Review independently booted cases; heights in metres, time in seconds, angles in degrees."""
import csv,sys
from pathlib import Path
from statistics import mean
d=Path(sys.argv[1])
data=list(csv.DictReader((d/'metrics.csv').open()))
assert len(data)==20
for name in ('default','calibrated'):
 for w in ('0','4'):
  seg=[x for x in data if x['case'].startswith(name+'_w'+w+'_')]
  assert len(seg)==5
  print(name,w, sum(x['passed']=='True' for x in seg),'of',len(seg))
  keys='transition_s loss_all max_abs_h_all loss30 drop30 sink30 min_h_all max_h_all min_margin30 vmin30 vmax30 abs_roll_max max_pitch30 max_roll_all max_pitch_all h_ptp_tail pitch_ptp_tail roll_ptp_tail sim_roll_ptp_tail sim_pitch_ptp_tail h_tail_error v_err_tail cross_max30 course_peak30 capture_s cross_tail course_tail rotor_peak_1_30 max_abs_h_est max_abs_h_bias'
  for key in keys.split():
    vals=[float(z[key]) for z in seg]
    print('%20s %.4f %.4f %.4f'%(key,min(vals),mean(vals),max(vals)))
  if (name,w) != ('calibrated','4'): print()
