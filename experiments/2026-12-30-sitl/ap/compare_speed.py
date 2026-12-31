"""Read-only with respect to the 14x validation. Compare r3 two timescales."""
import csv,json,sys
from pathlib import Path
import numpy as np
from pymavlink import mavutil
def read(d):
    return {r['case']:r for r in csv.DictReader((d/'metrics.csv').open())}
def audit(dirname, stats):
    reader=mavutil.mavlink_connection(str(next((dirname/'logs').glob('*.BIN'))))
    start=float(stats['transition_start'])
    end=float(stats['done'])+30
    rows=[]
    while m:=reader.recv_match(type=['SIM2']):
        if start<=m.TimeUS/1e6<=end:rows.append((m.TimeUS/1e6,m.ASpdU))
    reader.close()
    times,speeds=map(np.array,zip(*rows))
    return {'sim2_n':len(rows),'sim2_gap_max_ms':round(np.max(np.diff(times))*1000,3),
            'achieved_speedup_median':round(float(np.median(speeds)),3)}
if __name__=='__main__':
    a,b=map(lambda x:Path(x).resolve(),sys.argv[1:3])
    data=read(a),read(b)
    out=[]
    cols='case transition_s loss_all max_abs_h_all loss30 drop30 sink30 h0 h0_down v0 vmin30 vmax30 h_rmse30 v_rmse30 max_roll_all max_pitch_all abs_roll_max max_pitch30 h_ptp_tail pitch_ptp_tail roll_ptp_tail h_tail_error capture_s track_held_after10 vtol_sequence errors passed'
    for w in [0,4]:
        key=f'calibrated_w{w}_r3'
        sa,sb=[json.loads((d/key/'settings.json').read_text()) for d in (a,b)]
        assert sa['speedup']==1 and sb['speedup']==14
        for k in sa.keys()-{'folder','speedup','params'}:
            assert sa[k]==sb[k],k
        for file in ['extra.parm','test.parm']:
            assert (a/key/file).read_bytes()==(b/key/file).read_bytes()
        for d,par,tab in zip([a,b],[sa,sb],data):
            row=tab[key]
            rec={'speedup':par['speedup'],**audit(d/key,row),**{k:row[k] for k in cols.split()}}
            out.append(rec)
            print(' '.join(str(rec[k]) for k in rec))
    with (a/'matched.csv').open('w') as f:
        writer=csv.DictWriter(f,list(out[0]))
        writer.writeheader()
        writer.writerows(out)
