"""Measure SITL truth relative to the resting height, aligned to Transition done."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from pymavlink import mavutil


def measure(folder):
    config = json.loads((folder/'settings.json').read_text())
    reader = mavutil.mavlink_connection(str(next((folder/'logs').glob('*.BIN'))))
    data = {key: [] for key in ['SIM2','ATT','ARSP','POS','RCOU','NTUN','SIM','TECS']}
    messages, modes, params, errors = [], [], {}, []
    while msg := reader.recv_match(type=list(data)+['MSG','MODE','PARM','ERR']):
        kind = msg.get_type()
        t = msg.TimeUS/1e6
        if kind in data:
            data[kind].append(msg)
        elif kind == 'MSG':
            messages.append((t,msg.Message))
        elif kind == 'MODE':
            modes.append((t,msg.ModeNum))
        elif kind == 'ERR':
            errors.append(str(msg))
        elif kind == 'PARM':
            params[msg.Name]=msg.Value
    reader.close()
    events=[(t,s) for t,s in messages if s.startswith('Transition')]
    if len(events)!=3 or errors:
        print(folder.name,events,errors)
    start = next(t for t,s in modes if s==10)
    handoff = next(t for t,s in events if t>start and s=='Transition done')
    stop = config['seconds']
    times=np.array([m.TimeUS/1e6 for m in data['SIM2']])
    t=times-handoff
    if t[-1]<stop or np.max(np.diff(times[times>=start])) > .1:
        raise ValueError(f'{folder}: incomplete SIM2 coverage')
    def series(field):
        return np.array([getattr(m,field) for m in data['SIM2']])
    def at_time(source,field):
        rows=data[source]
        if not rows:
            return np.full_like(t,np.nan)
        return np.interp(times,[m.TimeUS/1e6 for m in rows],[getattr(m,field) for m in rows])
    init = np.median(series('PD')[:25])
    h=init-series('PD')
    vz=series('VD')
    v=at_time('ARSP','Airspeed')
    roll=at_time('ATT','Roll')
    pitch=at_time('ATT','Pitch')
    h_est=at_time('POS','RelHomeAlt')
    yaw=at_time('ATT','Yaw')
    true_roll=at_time('SIM','Roll')
    true_pitch=at_time('SIM','Pitch')
    motor_max=np.max(np.stack([at_time('RCOU','C'+str(i)) for i in range(5,9)]),axis=0)
    bearing=np.deg2rad(config['bearing'])
    east=series('PE')
    north=series('PN')-(config.get('leg_start') or 0)
    leg_active = start
    if config.get('leg_start') is not None:
        leg_active = next(time for time,s in messages if 'Mission: 2 WP' in s)
    along=north*np.cos(bearing)+east*np.sin(bearing)
    cross=east*np.cos(bearing)-north*np.sin(bearing)
    course=(np.degrees(np.arctan2(series('VE'),series('VN'))-bearing)+180)%360-180
    pre=(times>=start-2)&(times<start)
    onset=next(ti for ti,msg in events if msg.startswith('Transition started'))
    trans=(times>=onset)&(t<0)
    post=(t>=0)&(t<=stop)
    tail=(t>=stop-5)&post
    five=post&(t<=5)
    fw=np.where(post)[0][0]
    target=config['height']
    ok=(times>=leg_active)&(np.abs(cross)<=3)&(np.abs(course)<=5)&(along>0)&(along<1500)
    entered=None
    capture=np.nan
    for index in np.where(post)[0]:
        if not ok[index]:
            entered=None
        elif entered is None:
            entered=index
        elif t[index]-t[entered]>=3:
            capture=t[entered]
            break
    results=dict(case=folder.name,model=config['model'],wind=config['wind'],bearing=config['bearing'],
        leg_active_s=leg_active-handoff,target=target,hover=np.mean(h[pre]),hover_vmax=np.max(abs(vz[pre])),
        transition_s=handoff-onset,auto_to_done=handoff-start,transition_start=onset,done=handoff,transition_min=np.min(h[trans]),transition_max=np.max(h[trans]),
        h0=h[fw],minimum5=np.min(h[five]),minimum30=np.min(h[post]),loss30=max(0,target-np.min(h[post])),
        drop30=h[fw]-np.min(h[post]),sink5=np.max(vz[five]),sink30=np.max(vz[post]),
        max_abs_error30=np.max(abs(h[post]-target)),vmin30=np.min(v[post]),vmax30=np.max(v[post]),
        speed_floor=params['AIRSPEED_MIN'],v_target=params['AIRSPEED_CRUISE'],
        abs_roll_max=np.max(abs(roll[post])),h_tail_error=np.max(abs(h[tail]-target)),
        speed_tail=np.mean(v[tail]),cross0=cross[fw],course0=course[fw],capture_s=capture,
        cross_tail=np.max(abs(cross[tail])),course_tail=np.max(abs(course[tail])),
        repeat_transitions=sum(time>handoff for time,s in events),
        mode_changes=sum(time>start for time,mode in modes),errors=len(errors),
        speed_weight=params['TECS_SPDWEIGHT'],trim=params['TRIM_THROTTLE'])
    monitor=trans | post
    post10=post & (t>=10)
    if len(events)!=3 or abs(params['SIM_WIND_SPD']-config['wind'])>1e-5 or params['SIM_WIND_T']!=1 or params['SIM_WIND_DIR']!=90:
        raise ValueError('Incorrect wind or transitions '+str(folder))
    out=folder.parent/(folder.name+'.txt')
    states=[int(x.split()[2]) for x in out.read_text().splitlines() if x.startswith('VTOL ')]
    results.update(
        vtol_sequence='-'.join(map(str,states)),
        h0err=h[fw]-target, h0_estimated=h_est[fw], h0_down=vz[fw], v0=v[fw],
        roll0=roll[fw],pitch0=pitch[fw],yaw0=yaw[fw],
        min_h_all=np.min(h[monitor]), max_h_all=np.max(h[monitor]),
        max_abs_h_all=np.max(abs(h[monitor]-target)),
        max_abs_h_est=np.max(abs(h_est[monitor]-target)),
        max_abs_h_bias=np.max(abs(h_est[monitor]-h[monitor])),
        loss_all=max(0,target-np.min(h[monitor])),loss_trans=max(0,target-np.min(h[trans])),
        loss5=max(0,target-np.min(h[five])), drop5=max(0,h[fw]-np.min(h[five])),
        cross_max30=np.max(abs(cross[post])),course_peak30=np.max(abs(course[post])),
        h_rmse30=np.mean((h[post]-target)**2)**.5, h_ptp30=np.ptp(h[post]),
        v_rmse30=np.mean((v[post]-params['AIRSPEED_CRUISE'])**2)**.5,
        min_margin30=np.min(v[post])-params['AIRSPEED_MIN'],
        track_held_after10=bool(np.all(ok[post10])),
        max_pitch30=np.max(abs(pitch[post])),pitch_ptp30=np.ptp(pitch[post]),
        roll_ptp30=np.ptp(roll[post]), max_roll_all=np.max(abs(roll[monitor])),
        max_pitch_all=np.max(abs(pitch[monitor])),
        sim_roll_all=np.max(abs(true_roll[monitor])),sim_pitch_all=np.max(abs(true_pitch[monitor])),
        sim_roll30=np.max(abs(true_roll[post])),sim_pitch30=np.max(abs(true_pitch[post])),
        roll_ptp_tail=np.ptp(roll[tail]), pitch_ptp_tail=np.ptp(pitch[tail]),
        sim_roll_ptp_tail=np.ptp(true_roll[tail]), sim_pitch_ptp_tail=np.ptp(true_pitch[tail]),
        h_ptp_tail=np.ptp(h[tail]),vz_abs_tail=np.max(abs(vz[tail])),
        v_ptp_tail=np.ptp(v[tail]),vz_abs_all=np.max(abs(vz[monitor])),v_err_tail=np.max(abs(v[tail]-params['AIRSPEED_CRUISE'])),
        rotor_peak_1_30=np.max(motor_max[post & (t>=1)]),transition_ms=params['Q_TRANSITION_MS'],
        T_const=params['TECS_TIME_CONST'],pitch_trim=params['PTCH_TRIM_DEG'],pitch_damping=params['TECS_PTCH_DAMP'],
        settle=config['settle'])
    results.update(passed=bool(results['max_abs_h_all'] <= 1 and results['loss_all']<=.5
        and results['h_tail_error']<=.3 and results['h_ptp_tail']<=.3
        and results['roll_ptp_tail']<=2 and results['pitch_ptp_tail']<=2
        and results['max_roll_all']<=15 and results['max_pitch_all']<=10
        and results['min_margin30']>0 and results['v_err_tail']<=1
        and results['rotor_peak_1_30']<=1001
        and results['track_held_after10'] and np.isfinite(capture)
        and states[-3:]==[3,1,4] and not errors and results['mode_changes']==0 and not results['repeat_transitions']))
    (folder/'parameters.json').write_text(json.dumps(params,sort_keys=True,indent=2))
    columns=dict(t=t,h=h,v_down=vz,airspeed=v,roll=roll,pitch=pitch,along=along,cross=cross,
                 course_err=course,est_h=h_est,yaw=yaw,sim_roll=true_roll,sim_pitch=true_pitch,rotor_max=motor_max,pitot=series('As'),v_n=series('VN'),v_e=series('VE'),target_airspeed=at_time('NTUN','TAsp'),
                 nav_xt=at_time('NTUN','XT'),rotor_5=at_time('RCOU','C5'),throttle=at_time('RCOU','C3'))
    np.savetxt(folder/'trace.csv',np.column_stack(list(columns.values()))[::5],delimiter=',',
               header=','.join(columns),comments='',fmt='%.5f')
    (folder/'events.txt').write_text('\n'.join(f'{time:.4f} {s}' for time,s in messages))
    return {key:round(float(value),4) if isinstance(value,(float,np.floating)) else value for key,value in results.items()}


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('root',type=Path)
    args=parser.parse_args()
    results=[]
    for config in sorted(args.root.glob('*/settings.json')):
        row=measure(config.parent)
        results.append(row)
        print(row['case'],*(row[key] for key in ['h0','minimum30','sink5','vmin30','vmax30','h_tail_error','cross_tail','capture_s','speed_weight','trim']))
    if not results:
        parser.error("No local simulations found. For published metrics use summarize.py validation.")
    with (args.root/'metrics.csv').open('w') as output:
        writer=csv.DictWriter(output,fieldnames=results[0].keys())
        writer.writeheader()
        writer.writerows(results)
