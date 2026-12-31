import csv,statistics as st
from pathlib import Path
for k in ('ap','px4'):
    arr=list(csv.DictReader(open(Path(__file__).resolve().parent/k/'validation/metrics.csv')))
    for cal in [False,True]:
        sub=[r for r in arr if r['case'].startswith('calibrated')==cal]
        print(k,cal,sum(x['passed']=='True' for x in sub),len(sub))
        for w in (0,4):
            sw=[r for r in sub if float(r['wind'])==w]
            print(w,'avg',' '.join(f'{name}={st.mean(float(r[name]) for r in sw):.3f}' for name in 'transition_s h0 loss30 drop30 sink30 h_rmse30 v0'.split()))
        print('max',' '.join(f'{name}={max(float(r[name]) for r in sub):.4f}' for name in 'max_h_all loss_all drop30 sink30 h_ptp_tail pitch_ptp_tail roll_ptp_tail max_roll_all max_pitch_all abs_roll_max max_pitch30 cross_tail course_tail vmax30 v_err_tail capture_s sim_roll_ptp_tail sim_pitch_ptp_tail'.split()))
        print('min',' '.join(f'{name}={min(float(r[name]) for r in sub):.4f}' for name in 'min_h_all vmin30 min_margin30'.split()))
    if k=='px4':
        print('range',' '.join(f'{n}={min(float(r[n]) for r in arr):.4f} to {max(float(r[n]) for r in arr):.4f}' for n in 'valid_index1_frac axial_truth_rmse_mps logged_gap_max_s gt_gap ulog_dropouts status_lag'.split()))
        print('matched',sum(int(r['matched_within_20ms']) for r in arr),sum(int(r['samples']) for r in arr))
