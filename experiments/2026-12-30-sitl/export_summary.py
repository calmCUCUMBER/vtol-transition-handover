"""Aggregate time series and allowlisted parameters from a local SITL replay.

Only group statistics and selected controller settings are exported. Never
copy run.json, parameters.json, machine paths or raw sensor logs into Git.
"""
import argparse
import csv
import json
from pathlib import Path
from statistics import mean

AP_KEYS = """AIRSPEED_CRUISE AIRSPEED_MIN Q_ASSIST_SPEED Q_TRANSITION_MS
TRIM_THROTTLE TECS_SPDWEIGHT TECS_PTCH_DAMP TECS_TIME_CONST PTCH_TRIM_DEG""".split()
PX4_KEYS = """VT_NATIVE_STOCK VT_UNLD_TEST_EN VT_UNLD_FB_GAIN FW_HO_MODE
VT_ARSP_BLEND VT_ARSP_TRANS FW_AIRSPD_MIN FW_AIRSPD_TRIM FW_AIRSPD_MAX
VT_F_TRANS_THR VT_PSHER_SLEW VT_TRANS_MIN_TM VT_FWD_THRUST_EN FW_THR_MAX
FW_T_CLMB_MAX MPC_THR_HOVER THR_MDL_FAC VT_PSH_SIG_COMP WEIGHT_BASE
WEIGHT_GROSS FW_USE_AIRSPD EKF2_EV_CTRL EKF2_HGT_REF EKF2_GPS_CTRL
EKF2_BARO_NOISE EKF2_GPS_DELAY EKF2_GND_EFF_DZ SENS_EN_ARSPDSIM
CA_SV_CS2_TRIM FW_THR_TRIM""".split()


def export(root, output):
    import numpy as np

    parameters = {}
    curves = []
    for platform, baseline, keys in [('ap', 'default', AP_KEYS), ('px4', 'project', PX4_KEYS)]:
        folder = root / platform / 'validation'
        parameters[platform] = {}
        # Use a common grid for each platform within all five runs' support.
        grid = np.arange(-50 if platform == 'ap' else -35, 150) / 5
        for group in (baseline, 'calibrated'):
            for wind in (0, 4):
                samples = []
                for i in range(1, 6):
                    run = folder / f'{group}_w{wind}_r{i}'
                    values = json.loads((run / 'parameters.json').read_text())
                    subset = {key: round(float(values[key]), 7) for key in keys}
                    if parameters[platform].setdefault(group, subset) != subset:
                        raise ValueError(f'Inconsistent settings in {run.name}')
                    trace = np.genfromtxt(run / 'trace.csv', names=True, delimiter=',')
                    t = trace['t']
                    if t[0] > grid[0] or t[-1] < grid[-1] or np.any(np.diff(t) < 0):
                        raise ValueError(f'Invalid time axis in {run.name}')
                    samples.append([np.interp(grid, t, trace[k]) for k in ('h', 'airspeed', 'roll', 'pitch')])
                samples = np.asarray(samples)
                if not np.all(np.isfinite(samples)):
                    raise ValueError('Missing values in flight traces')
                for j, instant in enumerate(grid):
                    h, va, roll, pitch = samples[:, :, j].T
                    metrics = (mean(h), min(h), max(h), mean(va), mean(roll), mean(pitch))
                    curves.append([platform, group, wind, instant, *[round(v, 6) for v in metrics]])

    output.mkdir(parents=True, exist_ok=False)
    (output / 'parameters_by_group.json').write_text(json.dumps(parameters, indent=2, allow_nan=False) + '\n')
    with (output / 'mean_response.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['platform', 'config', 'wind_mps', 't_from_handover_s', 'height_mean_m',
                         'height_min_m', 'height_max_m', 'airspeed_mean_mps', 'roll_mean_deg', 'pitch_mean_deg'])
        writer.writerows(curves)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path, help='Local replay tree containing ap/validation and px4/validation')
    parser.add_argument('output', type=Path, help='New output directory for public summaries')
    args = parser.parse_args()
    export(args.root, args.output)
