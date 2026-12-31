"""Evaluate native standard_vtol missions from the raw ULog. SI units, angles in degrees."""
import sys,csv,json
from pathlib import Path
from pyulog import ULog
import numpy as np
from screen import euler
from sensor.audit import audit
from xml.etree import ElementTree as ET

def measure(p):
    cfg=json.loads((p/'run.json').read_text())
    [log]=(p/'run').rglob('*.ulg')
    u=ULog(str(log)); prm=u.initial_parameters
    if not all(np.isclose(prm.get(k,1e8),v) for k,v in cfg['params'].items()):
        raise ValueError(f'{p} parameter mismatch')
    if not (prm['VT_NATIVE_STOCK']==1 and prm['VT_UNLD_TEST_EN']==prm['VT_UNLD_FB_GAIN']==prm['FW_HO_MODE']==prm['SENS_EN_ARSPDSIM']==0 and cfg['sensor']):
        raise ValueError(f'{p} unexpected configuration')
    world=ET.parse(next((p/'condition/worlds').glob('*.sdf')))
    wind=list(map(float,world.findtext('.//wind/linear_velocity').split()))
    if wind!=cfg['wind_enu'] or wind!=json.loads((p/'pitot.ready').read_text())['wind']:
        raise ValueError(f'{p} inconsistent wind')
    def D(k):return u.get_dataset(k).data
    def S(k):return D(k)['timestamp'].astype(float)/1e6
    V='vtol_vehicle_status'; F='vehicle_status'; M='mission_result'; G='vehicle_local_position_groundtruth'
    A='vehicle_attitude_groundtruth'; P='position_setpoint_triplet'; R='actuator_motors'; B='airspeed_validated'
    states=D(V)['vehicle_vtol_state']; ts=S(V)
    seq=states[np.r_[True,np.diff(states)!=0]].tolist()
    T=ts[states==1][0]; H=ts[(states==4)&(ts>T)][0]
    tf=S(F); st=D(F); flight=(tf>=T-.5)&(tf<=H+30)
    H2=tf[(tf>T)&(st['vehicle_type']==2)&(st['in_transition_mode']==0)][0]
    def mask(k):return (S(k)>=T)&(S(k)<=H+30)
    def gap(k):
        ts=S(k)
        if ts[0]>T-2 or ts[-1]<H+30:raise ValueError(f'{p} incomplete {k}')
        return np.diff(ts)[(ts[:-1]<H+30)&(ts[1:]>T-2)].max()
    gap_pos=gap(G); gap_att=gap(A); gap_vt=gap(V); gap_air=gap(B);gap_act=gap(R)
    mr=D(M);leg=S(M)[(S(M)>T)&(mr['seq_current']==4)][0]
    trip=D(P); valid=(trip['previous.valid']>0)&np.isclose(trip['previous.lat'],47.3985107,atol=.000002,rtol=0)&np.isclose(trip['current.lat'],47.4114609,atol=.000002,rtol=0)&(np.abs(trip['current.lon']-trip['previous.lon'])<.000002)
    leg=max(leg,S(P)[valid&(S(P)>T)][0])
    ti=S(G); times=np.unique(np.r_[ti[(ti>=T-3)&(ti<=H+30)],T,H,H+5,H+10,H+25,H+30]);t=times-H
    def val(k,x):return np.interp(times,S(k),D(k)[x])
    def g(x):return val(G,x)
    h=np.median(D(G)['z'][:25])-g('z'); vz=g('vz'); he=-val('vehicle_local_position','z')
    v=val(B,'calibrated_airspeed_m_s')
    def angles(k):
        q=np.array([val(k,'q[%i]'%i) for i in range(4)])
        return np.rad2deg(euler(*(q/np.linalg.norm(q,axis=0))))
    r,pitch,yaw=angles('vehicle_attitude'); rt,pt,yt=angles(A)
    north,cross=g('x'),g('y');course=np.rad2deg(np.arctan2(g('vy'),g('vx')))
    pre=(times>=T-2)&(times<T); allwin=times>=T;trans=allwin&(t<0); post=t>=0;tail=t>=25;five=post&(t<=5)
    i=np.searchsorted(times,H); target=10; vtar=prm['FW_AIRSPD_TRIM']; vmin=prm['FW_AIRSPD_MIN']
    ok=post&(times>=leg)&(np.abs(cross)<=3)&(np.abs(course)<=5)&(north>0)&(north<1500)
    entry=None;cap=np.nan
    for j in np.where(post)[0]:
        if not ok[j]:entry=None
        elif entry is None:entry=t[j]
        elif t[j]-entry>=3:cap=entry;break
    motors=np.array([D(R)['control[%d]'%n] for n in range(4)])
    rotor_window=(S(R)>=H+1)&(S(R)<=H+30)
    rotor_peak=np.max(np.abs(np.nan_to_num(motors[:,rotor_window],nan=0.0)))
    sensor=audit(p); sensor.pop('run')
    errors=bool(np.any(st['failsafe'][flight]) or np.any(D(V)['fixed_wing_system_failure'][mask(V)]) or
        np.any(mr['failure'][S(M)>=T]) or np.any(st['arming_state'][flight]!=2))
    mode_change=np.any(st['nav_state'][flight]!=3)
    health=bool(gap_pos<=.1 and gap_att<=.1 and gap_vt<=.1 and gap_air<=.22 and gap_act<=.1 and len(u.dropouts)==0
        and sensor['correct_device'] and sensor['valid_index1_frac']==1 and sensor['logged_gap_max_s']<.2
        and sensor['axial_truth_rmse_mps']<.1 and abs(H-H2)<.1 and np.isfinite(v[post]).all())
    met=dict(case=p.name,wind=int(-wind[0]),seed=cfg['seed'],transition_s=H-T,transition_start=T,done=H,
        vtol_sequence='-'.join(map(str,seq)),leg_active_s=leg-H,hover=h[pre].mean(),hover_vmax=max(abs(vz[pre])),
        h0=h[i],h0_down=vz[i],v0=v[i],roll0=r[i],pitch0=pitch[i],yaw0=yaw[i],cross0=cross[i],course0=course[i],
        min_h_all=min(h[allwin]),max_h_all=max(h[allwin]),loss_all=max(0,10-min(h[allwin])),
        max_abs_h_all=max(abs(h[allwin]-10)),max_abs_h_bias=max(abs(he[allwin]-h[allwin])),
        minimum5=min(h[five]),minimum30=min(h[post]),loss5=max(0,10-min(h[five])),loss30=max(0,10-min(h[post])),
        drop5=h[i]-min(h[five]),drop30=h[i]-min(h[post]),sink5=max(vz[five]),sink30=max(vz[post]),
        h_rmse30=np.sqrt(np.mean((h[post]-10)**2)),vmin30=min(v[post]),vmax30=max(v[post]),
        speed_floor=vmin,v_target=vtar,min_margin30=min(v[post])-vmin,
        abs_roll_max=max(abs(r[post])),max_pitch30=max(abs(pitch[post])),max_pitch_all=max(abs(pitch[allwin])),max_roll_all=max(abs(r[allwin])),
        sim_roll_all=max(abs(rt[allwin])),sim_pitch_all=max(abs(pt[allwin])),sim_roll30=max(abs(rt[post])),sim_pitch30=max(abs(pt[post])),
        h_tail_error=max(abs(h[tail]-10)),h_ptp_tail=np.ptp(h[tail]),roll_ptp_tail=np.ptp(r[tail]),pitch_ptp_tail=np.ptp(pitch[tail]),
        sim_roll_ptp_tail=np.ptp(rt[tail]),sim_pitch_ptp_tail=np.ptp(pt[tail]),speed_tail=v[tail].mean(),v_err_tail=max(abs(v[tail]-vtar)),
        vz_abs_tail=max(abs(vz[tail])),capture_s=cap,cross_max30=max(abs(cross[post])),course_peak30=max(abs(course[post])),
        cross_tail=max(abs(cross[tail])),course_tail=max(abs(course[tail])),track_held_after10=bool(ok[t>=10].all()),
        rotor_peak_1_30=rotor_peak,errors=errors,mode_changes=mode_change,
        elev_trim=prm['CA_SV_CS2_TRIM'],thr_trim=prm['FW_THR_TRIM'],status_lag=H2-H,gt_gap=gap_pos,att_gap=gap_att,vt_gap=gap_vt,va_gap=gap_air,act_gap=gap_act,
        ulog_dropouts=len(u.dropouts),data_ok=health,**sensor)
    m=met
    tests=dict(height=m['max_abs_h_all']<=1 and m['loss_all']<=.5,
        tail_height=m['h_tail_error']<=.3 and m['h_ptp_tail']<=.3,
        attitude=m['roll_ptp_tail']<=2 and m['pitch_ptp_tail']<=2 and m['max_roll_all']<=15 and m['max_pitch_all']<=10,
        speed=m['min_margin30']>0 and m['v_err_tail']<=1,rotors=rotor_peak<=1.e-5,
        tracking=m['track_held_after10'] and np.isfinite(cap),
        status=seq==[3,1,4] and not errors and not mode_change,logging=health,
        hover=max(abs(vz[pre]))<=.25 and max(abs(h[pre]-target))<=.30)
    met.update(passed=bool(all(tests.values())),failed_checks='|'.join(k for k,vv in tests.items() if not vv))
    cols=dict(t=t,h=h,v_down=vz,airspeed=v,roll=r,pitch=pitch,along=north,cross=cross,course_err=course,est_h=he,yaw=yaw,sim_roll=rt,sim_pitch=pt,
        sim_yaw=yt,v_n=g('vx'),v_e=g('vy'),pitch_sp=np.rad2deg(val('vehicle_attitude_setpoint','pitch_body')),elevator=val('actuator_servos','control[2]'))
    np.savetxt(p/'trace.csv',np.column_stack(list(cols.values())),delimiter=',',header=','.join(cols),comments='',fmt='%.7f')
    (p/'parameters.json').write_text(json.dumps(prm,sort_keys=True,indent=2,default=float))
    return met
if __name__=='__main__':
    root=Path(sys.argv[1]);rows=[]
    for p in sorted(root.glob('*_w*_r*')) if len(sys.argv)==2 else map(Path,sys.argv[2:]):
        if not p.is_dir():continue
        row=measure(p);rows.append(row)
        print(p.name,row['failed_checks'] or 'pass',*[round(row[k],3) for k in ('min_h_all','max_h_all','drop30','h_tail_error','capture_s','cross_tail','gt_gap','valid_index1_frac')])
    if len(sys.argv)==2 and rows:
        with (root/'metrics.csv').open('w',newline='') as f:
            wr=csv.DictWriter(f,fieldnames=list(rows[0]));wr.writeheader();wr.writerows(rows)
