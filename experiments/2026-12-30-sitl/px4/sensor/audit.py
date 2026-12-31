"""Run python3 sensor/audit.py <run directory> [...]. Reads completed ULogs only."""
import sys
import csv
import json
from pathlib import Path

import numpy as np
from pyulog import ULog


def audit(run):
    run = Path(run)
    cfg = json.loads((run / 'run.json').read_text())
    if not cfg['sensor']:
        raise ValueError('no synthetic differential-pressure bridge in this run')
    [log] = (run/'run').rglob('*.ulg')
    ul = ULog(str(log))
    d = lambda k: ul.get_dataset(k).data
    vt, dp, va, gt, att = map(d, ('vtol_vehicle_status', 'differential_pressure',
        'airspeed_validated','vehicle_local_position_groundtruth','vehicle_attitude_groundtruth'))
    trans = vt['timestamp'][vt['vehicle_vtol_state']==1][0]
    fw = vt['timestamp'][np.logical_and(vt['vehicle_vtol_state']==4,vt['timestamp']>trans)][0]
    end = fw+30_000_000
    window = lambda t:(t>=trans)&(t<=end)
    s = np.genfromtxt(run/'pitot_sensor.csv',delimiter=',',names=True)
    ts = np.rint(s['time_s']*1.e6).astype(np.int64)
    keep = window(ts)
    dp_t = dp['timestamp_sample'].astype(np.int64)
    v = dp['differential_pressure_pa']
    # The CDR serializer stores pressure as float32. Pair by sample time and
    # rounded value, allowing minor clock clamping on the receiving side.
    keys = {}
    for t,x in zip(dp_t,v):
        keys.setdefault(x,[]).append(int(t))
    match_dt = np.array([min((abs(w-int(t)) for w in keys.get(x,())),default=np.inf)
                          for x,t in zip(np.float32(s['pressure_noisy_pa'][keep]),ts[keep])])
    delta = s['pressure_noisy_pa'][keep]-s['pressure_ideal_pa'][keep]
    east,north,up = cfg['wind_enu']
    # IMU convention: FRD forward vector rotated into NED. Independent check
    # against body odometry projected from GZ's FLU and ENU conventions.
    q = [np.interp(ts[keep],att['timestamp'],att['q[%d]'%i]) for i in range(4)]
    w,x,y,z = q/np.linalg.norm(q, axis=0)
    forward = np.array([1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)])
    vel = np.array([np.interp(ts[keep],gt['timestamp'],gt[key])-wind
                    for key,wind in zip(('vx','vy','vz'),(north,east,-up))])
    residual = np.sum(forward*vel,axis=0)-s['relative_axial_mps'][keep]
    a = window(va['timestamp'])
    f = window(dp_t)
    return dict(run=str(run),samples=int(keep.sum()),
                matched_within_20ms=int((match_dt <= 20_000).sum()),
                logged_gap_max_s=round(np.diff(dp_t[f]).max()*1.e-6,4),
                correct_device=bool(np.all(dp['device_id'][f]==1377548)),
                airspeed_samples=int(a.sum()),
                valid_index1_frac=round(np.mean((va['selected_airspeed_index'][a]==1)&
                    (va['airspeed_sensor_measurement_valid'][a]==1)),5),
                noise_sd_pa=round(np.std(delta),4),
                axial_truth_rmse_mps=round(np.sqrt(np.mean(residual**2)),4),
                axial_truth_max_abs_mps=round(np.max(np.abs(residual)),4))


if __name__ == '__main__':
    writer = None
    for run in sys.argv[1:]:
        result = audit(run)
        if writer is None:
            writer = csv.DictWriter(sys.stdout, fieldnames=list(result))
            writer.writeheader()
        writer.writerow(result)
