"""Isolated localhost PX4 SITL only. One fresh directory per run."""
import os,sys,subprocess as sp,signal,shutil,time,json,math,argparse,hashlib,uuid,socket
import xml.etree.ElementTree as ET
from pathlib import Path
os.environ['MAVLINK20']='1'
from pymavlink import mavutil
M=mavutil.mavlink
from check_external import external_paths
here=Path(__file__).resolve().parent
base=dict(VT_NATIVE_STOCK=1,VT_UNLD_TEST_EN=0,VT_UNLD_FB_GAIN=0,FW_HO_MODE=0,
    VT_ARSP_BLEND=8,VT_ARSP_TRANS=13,FW_AIRSPD_MIN=12,FW_AIRSPD_TRIM=15,FW_AIRSPD_MAX=20,
    VT_F_TRANS_THR=.45,VT_PSHER_SLEW=.33,VT_TRANS_MIN_TM=2,VT_FWD_THRUST_EN=4,FW_THR_MAX=.45,
    FW_T_CLMB_MAX=3,MPC_THR_HOVER=.27043076,THR_MDL_FAC=1,VT_PSH_SIG_COMP=1,
    WEIGHT_BASE=5.025,WEIGHT_GROSS=5.025,FW_USE_AIRSPD=1,EKF2_EV_CTRL=0,
    EKF2_HGT_REF=0,EKF2_GPS_CTRL=5,EKF2_BARO_NOISE=.05,EKF2_GPS_DELAY=0,EKF2_GND_EFF_DZ=0)
def execute(path,i,wind,seed,speed,extra,sensor=False):
    deps=external_paths()
    build,bin=deps['build'],deps['px4']
    if not 1 <= i <= 8:
        raise ValueError('instance must be in 1..8')
    path=path.resolve()
    path.mkdir(parents=True,exist_ok=False)
    model='standard_vtol_ch3'
    params={**base,**extra,'SENS_EN_ARSPDSIM':int(not sensor)}
    if any(params[k] != base[k] for k in ('VT_NATIVE_STOCK','VT_UNLD_TEST_EN','VT_UNLD_FB_GAIN','FW_HO_MODE')):
        raise ValueError('native PX4 transition only')
    runpath=path/'run';runpath.mkdir()
    rom=path/'rom';shutil.copytree(build/'etc',rom/'etc')
    env=dict(os.environ, GZ_PARTITION='ch3_'+uuid.uuid4().hex[:16],GZ_IP='127.0.0.1',
        PX4_GZ_STANDALONE='1',PX4_GZ_MODEL_NAME=model,PX4_GZ_WORLD='default',
        PX4_SYS_AUTOSTART='4004',PX4_SIM_SPEED_FACTOR=str(speed),PX4_UXRCE_DDS_SYNCT='0',
        PX4_UXRCE_DDS_PORT=str(19300+i),ROS_DOMAIN_ID=str(60+i),ROS_LOCALHOST_ONLY='0')
    env['PX4_MSG_PREFIX']=str(deps['messages'])
    cfg=dict(instance=i,params=params,seed=seed,speed=speed,wind_enu=[-wind,0,0],sensor=sensor,
             binary='bin/px4',binary_sha256=hashlib.sha256(bin.read_bytes()).hexdigest(),partition=env['GZ_PARTITION'])
    (path/'run.json').write_text(json.dumps(cfg,indent=2))
    sp.run(['python3',str(deps['generator']),str(path/'condition'),
            '--template-world',str(deps['template']),'--source-model',str(deps['model'].parent),
            '--model-name',model,'--wind-enu',str(-wind),'0','0'],stdout=(path/'generator.log').open('w'),check=True)
    env['GZ_SIM_RESOURCE_PATH']=str(path/'condition/models')+':'+str(deps['model'].parents[1])
    w=next((path/'condition/worlds').glob('*.sdf')); tree=ET.parse(w)
    tree.find('.//include/pose').text='0 0 0.3 0 0 1.5707963267948966'
    tree.find('.//real_time_factor').text=str(speed)
    tree.find('.//real_time_update_rate').text=str(250*speed)
    tree.write(w)
    if sensor:
        sdf=path/'condition/models'/model/'model.sdf'
        st=ET.parse(sdf); node=ET.SubElement(st.find('model'),'plugin',filename="gz-sim-odometry-publisher-system",name="gz::sim::systems::OdometryPublisher")
        for k,v in dict(odom_topic=f'/model/{model}/odometry_gt',odom_covariance_topic=f'/model/{model}/offline_only_covariance',odom_frame='world',robot_base_frame='base_link',odom_publish_frequency='100',dimensions='3').items():
            ET.SubElement(node,k).text=v
        st.write(sdf)
    init=rom/'etc/init.d-posix'
    with (init/'px4-rc.params').open('a') as f:
        for k,v in params.items():
            assert k.replace('_','').isalnum() and math.isfinite(v)
            f.write(f'\nparam set {k} {v} || exit 1\nparam show {k}\n')
    # isolated local GCS. No physical ports or additional links
    port=19600+i
    (init/'px4-rc.mavlink').write_text(f'mavlink start -x -u {19500+i} -o {port} -t 127.0.0.1 -r 4000000 -f\nmavlink stream -r 20 -s GLOBAL_POSITION_INT -u {19500+i}\nmavlink stream -r 10 -s EXTENDED_SYS_STATE -u {19500+i}\n')
    logdir=runpath/'etc/logging'
    # PX4 maps 'etc' to the private copy
    logdir=rom/'etc/logging';logdir.mkdir(exist_ok=True)
    (logdir/'logger_topics.txt').write_text('vtol_vehicle_status 0\nvehicle_status 0\nvehicle_local_position_groundtruth 10\nvehicle_attitude_groundtruth 10\nvehicle_local_position 20\nvehicle_attitude 10\nmission_result 50\nairspeed_validated 0\nposition_setpoint_triplet 0\ntecs_status 20\nvehicle_attitude_setpoint 20\nactuator_motors 20\nactuator_servos 20\nvehicle_command 0\nvehicle_air_data 0\ndifferential_pressure 0\nwind 0\n')
    c=mavutil.mavlink_connection(f'udpin:127.0.0.1:{port}',source_system=252,source_component=190)
    procs=[]
    def launch(name,cmd):
        p=sp.Popen(cmd,env=env,cwd=runpath,start_new_session=True,stdin=sp.DEVNULL,stdout=(path/(name+'.log')).open('w'),stderr=sp.STDOUT)
        procs.append(p)
    try:
        if sensor:
            launch('dds',['MicroXRCEAgent','udp4','-p',env['PX4_UXRCE_DDS_PORT']])
            launch('pitot',['bash',str(here/'sensor/start.sh'),'--instance',str(i),'--model',model,'--wind',str(-wind),'0','0','--seed',str(seed),'--out',str(path)])
        launch('gz',['gz','sim','-s','-r','--seed',str(seed),'-v','2',str(w)])
        time.sleep(1.6)
        launch('px4',[str(bin),'-d','-s',str(init/'rcS'),str(rom/'etc'),'-i',str(i),'-w',str(runpath)])
        t0=time.monotonic();beat=0;sim=0;sysid=0;started=fw=trans=0;uploaded=False;sent=0;seq=-1;last=-1
        items=None;armed=False
        with (path/'events.log').open('w',buffering=1) as out:
            def log(*msg):print(round(sim,3),*msg,file=out)
            while time.monotonic()-t0<155:
                if any(p.poll() is not None for p in procs):raise RuntimeError('child process stopped')
                if time.monotonic()>beat:
                    c.mav.heartbeat_send(6,8,0,0,4);beat=time.monotonic()+0.18
                m=c.recv_match(blocking=True,timeout=.05)
                if not m:continue
                ty=m.get_type()
                if ty=='HEARTBEAT' and m.autopilot==12:
                    sysid=m.get_srcSystem();armed=bool(m.base_mode&128)
                    if m.custom_mode!=last:log('mode',m.custom_mode,'armed',armed,sysid);last=m.custom_mode
                elif ty=='GLOBAL_POSITION_INT':
                    sim=m.time_boot_ms*.001
                    if sysid and (not sensor or (path/"pitot.ready").exists()) and sim>14 and not items and m.lat!=0:
                        lat,lon=473979711,85461637
                        # level hover, waypoint hold, switch to FW, 1.5 km straight at 10 m
                        items=[(22,0,lat),(16,8,lat),(3000,4,0),(16,0,lat+5396),(16,0,lat+134898),(85,0,lat+179864)]
                        log('upload',m.lat,m.lon)
                        (path/'mission.json').write_text(json.dumps(dict(items=items,lon=lon,height=10)))
                        c.mav.mission_count_send(sysid,1,len(items))
                    if uploaded and sim>uploaded+1 and not armed and sim-sent>2:
                        log('start')
                        c.mav.command_long_send(sysid,1,300,0,0,0,0,0,0,0,0)
                        sent=sim
                    if armed and not started:started=sim
                    if fw and sim-fw>31:log('end');return
                    if (not started and sim>46) or (started and sim-started>74):raise RuntimeError('flight deadline')
                elif ty in ('MISSION_REQUEST_INT','MISSION_REQUEST') and items:
                    k=m.seq; cmd,v,la=items[k];log(ty,k)
                    c.mav.mission_item_int_send(sysid,1,k,2 if cmd==3000 else 6,cmd,int(k==0),1,v,0,0,0,la,lon if la else 0,10 if la and cmd!=85 else 0)
                elif ty=='MISSION_ACK':
                    log(ty,m.type)
                    if m.type!=0:raise ValueError(m)
                    uploaded=sim
                elif ty=='MISSION_CURRENT' and m.seq!=seq:seq=m.seq;log(ty,seq)
                elif ty=='EXTENDED_SYS_STATE':
                    if m.vtol_state==1 and not trans:trans=sim;log('transition')
                    if m.vtol_state==4 and trans and not fw:fw=sim;log('fw')
                    if fw and m.vtol_state!=4:raise RuntimeError('FW fallback')
                elif ty=='COMMAND_ACK':log(ty,m.command,m.result)
                elif ty=='STATUSTEXT':log(m.text)
            raise TimeoutError()
    finally:
        for p in reversed(procs):
            for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGKILL):
                try:os.killpg(p.pid,sig)
                except ProcessLookupError:break
                try:p.wait(3);break
                except sp.TimeoutExpired:pass
        c.close()
if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('path',type=Path);a.add_argument('--inst',type=int,default=2)
    a.add_argument('--wind',type=float,default=0);a.add_argument('--seed',type=int,default=401)
    a.add_argument('--speed',type=int,default=4);a.add_argument('--params',type=json.loads,default={})
    a.add_argument('--sensor',action='store_true')
    x=a.parse_args(); execute(x.path,x.inst,x.wind,x.seed,x.speed,x.params,x.sensor)
