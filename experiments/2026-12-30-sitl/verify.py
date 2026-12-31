"""Validate the archived batch offline with the Python standard library."""
import csv
import json
from math import isclose, isfinite
from pathlib import Path
from statistics import mean

ROOT = Path(__file__).resolve().parent


def read(name):
    with (ROOT / name).open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def require(condition, label):
    if not condition:
        raise ValueError(label)


def main():
    groups = {}
    combined = {(r['platform'], r['case']): r for r in read('all_runs.csv')}
    require(len(combined) == len(read('all_runs.csv')) == 40, 'expected 40 unique runs')
    for platform, baseline in [('ap', 'default'), ('px4', 'project')]:
        detail = read(f'{platform}/validation/metrics.csv')
        require(len(detail) == len({r['case'] for r in detail}) == 20, platform)
        for r in detail:
            tag = r['case']
            config, w, rep = tag.split('_')
            wind = int(float(r['wind']))
            require(config in (baseline, 'calibrated') and wind in (0, 4)
                    and w == f'w{wind}' and rep in ('r1','r2','r3','r4','r5'), tag)
            for field, value in combined[platform, tag].items():
                if field != 'platform':
                    require(value == r[field], f'{platform}/{tag}/{field}')
            require(r['vtol_sequence'].endswith('3-1-4'), tag)
            require(abs(float(r['done']) - float(r['transition_start']) - float(r['transition_s'])) < 0.0002, tag)
            require(isclose(max(0, 10 - float(r['minimum30'])), float(r['loss30']), abs_tol=.00011), tag)
            require(isclose(float(r['h0']) - float(r['minimum30']), float(r['drop30']), abs_tol=.0002), tag)
            groups.setdefault((platform, config, wind), []).append(r)
    require(len(groups) == 8 and all(len(rs) == 5 for rs in groups.values()), 'group sizes')
    summary = read('summary.csv')
    require(len(summary) == 8, 'summary length')
    seen = set()
    for row in summary:
        key = row['platform'], row['config'], int(row['wind'])
        seen.add(key)
        rows = groups[key]
        passed = sum(r['passed']=='True' for r in rows)
        require(len(rows)==int(row['n']) and passed==int(row['passed']), key)
        for col, value in list(row.items())[5:]:
            field, agg = col.rsplit('_', 1)
            result = {'min':min,'max':max,'avg':mean}[agg](float(r[field]) for r in rows)
            require(isclose(result, float(value), abs_tol=.00000501), f'{key}/{col}')
        print(*key, f'passed={passed}/5', 'mean loss30 (m) =', row['loss30_avg'])
    require(seen==set(groups), 'summary coverage')
    params = json.loads((ROOT / 'public/parameters_by_group.json').read_text())
    for platform, baseline in [('ap','default'),('px4','project')]:
        if platform=='ap':
            overrides = dict(line.split() for line in (ROOT/'ap/calibrated.parm').read_text().splitlines())
        else:
            overrides = json.loads((ROOT/'px4/calibrated.json').read_text())
        settings = params[platform]
        changed = {k for k,v in settings[baseline].items() if settings['calibrated'][k] != v}
        require(changed == set(overrides), platform+' overrides')
        for k,v in overrides.items():
            require(isclose(float(v),settings['calibrated'][k],abs_tol=1e-6), k)
    samples = read('public/mean_response.csv')
    expected = {(k,j) for k in groups for j in range(-50 if k[0]=='ap' else -35,150)}
    for r in samples:
        k = (r['platform'], r['config'], int(r['wind_mps']))
        expected.remove((k, round(5*float(r['t_from_handover_s']))))
        require(all(isfinite(float(v)) for v in list(r.values())[3:]), k)
        require(float(r['height_min_m'])<=float(r['height_mean_m'])<=float(r['height_max_m']),k)
    require(not expected, 'response coverage')
    require(len(read('no_wind/transition_events.csv'))==35, 'event count')
    for group in ('ap/realtime','paired_check/ap','paired_check/px4'):
        rows=read(group+'/metrics.csv')
        require(len(rows)==2 and all(r['passed']=='True' for r in rows), group)
    print('OK: 40 formal runs, 6 separate repeats, 8 groups,',len(samples),'response samples')


if __name__=='__main__':
    main()
