"""Supplement raw time-domain metrics. Positive peak-to-later-trough loss."""
from pathlib import Path
import csv,sys
import numpy as np
from pymavlink import mavutil
from pyulog import ULog
root=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else Path(__file__).resolve().parent
def evaluate(plat,group):
    path=root/plat/group; rows=[]
    for row in csv.DictReader((path/'metrics.csv').open()):
        run=path/row['case']; T=float(row['transition_start']); H=float(row['done'])
        if plat=='ap':
            reader=mavutil.mavlink_connection(str(next((run/'logs').glob('*.BIN'))))
            samples=[]
            while m:=reader.recv_match(type=['SIM2','MSG']):
                if m.get_type()=='SIM2':samples.append([m.TimeUS/1e6,m.PD,m.PE])
                elif m.Message=='Transition done':H=m.TimeUS/1e6
                elif m.Message.startswith('Transition started'):T=m.TimeUS/1e6
            ti,down,cross=np.array(samples).T
            reader.close()
        else:
            u=ULog(str(next((run/'run').rglob('*.ulg'))))
            a=u.get_dataset('vehicle_local_position_groundtruth').data
            ti=a['timestamp'].astype(float)/1e6;down=a['z'];cross=a['y']
        t=ti-H;z=np.median(down[:25])-down
        mask=(t>=0)&(t<=30)
        s=t[mask];h=z[mask]
        if plat=='px4':
            s=np.unique(np.r_[0,s,30]);h=np.interp(s,t,z)
        assert abs(np.min(h)-float(row['minimum30']))<.001
        k=np.argmax(np.maximum.accumulate(h)-h);j=np.argmax(h[:k+1])
        last=np.flatnonzero(abs(h-10)>.3)
        settled=0 if len(last)==0 else s[last[-1]+1] if last[-1]+1<len(s) else np.nan
        a=dict(platform=plat,group=group,case=row['case'],post_max_decline_m=h[j]-h[k],
               peak_time_s=s[j],trough_time_s=s[k],peak_h_m=h[j],trough_h_m=h[k],
               settle_pm03_s=settled,trans_max_cross_m=max(abs(cross[(ti>=T)&(ti<H)])),
               post_ptp_0_5_m=np.ptp(h[s<=5]),post_ptp_10_30_m=np.ptp(h[s>=10]))
        rows.append(a)
    for cal in (False,True):
        sel=[r for r in rows if r['case'].startswith('calibrated')==cal]
        if sel:print(plat,group,cal,max(sel,key=lambda r:r['post_max_decline_m'])['case'],*[f'{k}={max(r[k] for r in sel):.4f}' for k in ('post_max_decline_m','settle_pm03_s','trans_max_cross_m','post_ptp_0_5_m','post_ptp_10_30_m')],flush=True)
    return rows
if __name__=='__main__':
    records=[]
    for p,g in [('px4','validation'),('ap','realtime'),('ap','validation')]+[('px4',g) for g in sys.argv[2:]]:
        records.extend(evaluate(p,g))
    with (root/'transient.csv').open('w',newline='') as out:
        wr=csv.DictWriter(out,fieldnames=list(records[0]));wr.writeheader();wr.writerows(records)
