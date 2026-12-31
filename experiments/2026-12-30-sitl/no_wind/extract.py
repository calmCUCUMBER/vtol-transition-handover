from pathlib import Path
import sys,csv,json,statistics as st
import numpy as np
from pymavlink import mavutil
ap=Path(sys.argv[1]); root=ap/'validation'; out=Path('records');out.mkdir(exist_ok=True)
rows=[r for r in csv.DictReader((root/'metrics.csv').open()) if float(r['wind'])==0]
cal=[r for r in rows if r['case'].startswith('calibrated')]
def save(file,rows):
 with (out/file).open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
save('wind0_metrics.csv',rows)
marks=[]; main=None
for row in cal:
 path=root/row['case'];b=mavutil.mavlink_connection(str(next((path/'logs').glob('*.BIN'))))
 groups={k:[] for k in ('SIM2','ARSP','ATT','MODE','MSG','ERR','PARM')}
 while m:=b.recv_match(type=list(groups)):groups[m.get_type()].append(m)
 b.close()
 assert not groups['ERR']
 params={a.Name:a.Value for a in groups['PARM']}
 assert params['SIM_WIND_SPD']==0
 modes=groups['MODE'];assert [a.ModeNum for a in modes]==[19,10]
 events=[a for a in groups['MSG'] if a.Message.startswith('Transition')]
 assert len(events)==3
 Q,AU,T,A,H=[a.TimeUS/1e6 for a in modes+events]
 assert abs(float(row['transition_s'])-(H-T))<6e-5
 ep=[Q,AU,T,A,H,H+5,H+30]
 labels=['QLOITER first MODE','AUTO','Transition started','Transition airspeed reached','Transition done','H + 5 s','H + 30 s']
 tm=lambda k:np.array([a.TimeUS/1e6 for a in groups[k]])
 ti=tm('SIM2');h=-np.array([a.PD for a in groups['SIM2']]);h-=np.median(h[:25])
 def signal(t,k,f):return np.interp(t,tm(k),[getattr(a,f) for a in groups[k]])
 al=signal(ti,'ARSP','Airspeed');pt=signal(ti,'ATT','Pitch')
 post=(ti>=H)&(ti<=H+30);tail=post&(ti>=H+25)
 i0=np.nonzero(post)[0][0]; imin=np.nonzero(post)[0][np.argmin(h[post])]
 print(row['case'],*[round(x,5) for x in (AU,T,A,H,H-T,h[i0],al[i0],pt[i0],h[imin],ti[imin]-H,np.ptp(pt[tail]),np.mean(pt[tail]))])
 assert all(abs(float(row[k])-v)<6e-5 for k,v in dict(h0=h[i0],v0=al[i0],pitch0=pt[i0],minimum30=h[imin],pitch_ptp_tail=np.ptp(pt[tail]),drop30=h[i0]-h[imin]).items())
 for j,(name,t) in enumerate(zip(labels,ep)):
  k=np.searchsorted(ti,t) if j<5 else np.searchsorted(ti,t,side='right')-1
  marks.append(dict(run=row['case'],event=name,TimeUS=int(round(t*1e6)),seconds=round(t,6),relative_to_H_s=round(t-H,6),sample_s=round(ti[k],6),airspeed_mps=round(al[k],5) if j else '',height_m=round(h[k],5),pitch_deg=round(pt[k],5) if j else ''))
 if row['case']=='calibrated_w0_r3':
  main=marks[-7:]
  np.savetxt(out/'r3_series.csv',np.c_[ti,ti-H,np.where(ti>=tm('ARSP')[0],al,np.nan),h,np.where(ti>=tm('ATT')[0],pt,np.nan)],fmt='%.6f',delimiter=',',header='sim_time_s,time_from_handover_s,airspeed_mps,height_m,pitch_deg',comments='')
  for f,fn in ((h,np.argmin),(al,np.argmax),(pt,np.argmin)):
   i=np.where(post)[0][fn(f[post])];print('extreme',ti[i],ti[i]-H,al[i],h[i],pt[i])
  print('tail',np.mean(h[tail]),np.mean(al[tail]),np.mean(pt[tail]),np.ptp(h[tail]))
  print(*main,sep='\n')
save('transition_events.csv',marks)
for seq in [cal,[r for r in rows if r['case'].startswith('default')]]:
 print(seq[0]['case'])
 for k in 'transition_s loss30 drop30 h0 v0 pitch0 pitch_ptp_tail h_ptp_tail sink30 vmin30 vmax30 h_rmse30 max_pitch30'.split():
  vals=[float(r[k]) for r in seq];print(k,*[round(f(vals),5) for f in [min,st.mean,max]])
