"""Run an isolated local ArduPlane SITL hover -> AUTO mission. No external vehicle connection."""
import argparse
import math
import os
import signal
import socket
import subprocess
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

LAT, LON = -35.363262, 149.165237
M = mavutil.mavlink


def run_mission(link, height, bearing, seconds, leg_start, settle):
    mav = link.mav
    pos = None
    last_rc = last_hb = -1
    throttle = 1000
    latest_state = None
    finish = None
    deadline = time.monotonic() + 240

    def receive():
        nonlocal pos, last_rc, last_hb, latest_state, finish
        while time.monotonic() < deadline:
            message = link.recv_match(blocking=True, timeout=2)
            if message is None:
                continue
            kind = message.get_type()
            t = pos.time_boot_ms * .001 if pos else 0
            if kind == 'GLOBAL_POSITION_INT':
                pos = message
                if int(t) != message.time_boot_ms // 1000:
                    print('POS %.2f h=%.2f yaw=%.1f' % (t, pos.relative_alt/1000, pos.hdg/100))
                if t - last_rc > 0.09:
                    mav.rc_channels_override_send(1, 1, 1500, 1500, throttle, 1500, 65535, 65535, 65535, 65535)
                    last_rc = t
                if t - last_hb > 0.5:
                    mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                    last_hb = t
            if kind == 'STATUSTEXT':
                print('MSG %.3f' % t, message.text)
                if message.text == 'Transition done' and finish is None:
                    finish = t
            if kind == 'EXTENDED_SYS_STATE' and latest_state != message.vtol_state:
                latest_state = message.vtol_state
                print('VTOL %.3f' % t, latest_state)
            if kind == 'HEARTBEAT' and message.type != M.MAV_TYPE_FIXED_WING:
                if message.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA:
                    raise RuntimeError("Unexpected SITL heartbeat")
            return message
        raise TimeoutError('MAVLink deadline')

    def command(number, *args):
        mav.command_long_send(1, 1, number, 0, *args, *([0]*(7-len(args))))

    def wait_for(kind, check, limit):
        start = pos.time_boot_ms if pos else 0
        while pos is None or pos.time_boot_ms < start + limit*1000:
            msg = receive()
            if msg.get_type() == kind and check(msg):
                return msg
        raise TimeoutError(kind)

    def switch(mode):
        code = link.mode_mapping()[mode]
        mav.set_mode_send(1, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, code)
        wait_for('HEARTBEAT', lambda m: m.custom_mode == code, 6)
        print('MODE', mode, pos.time_boot_ms/1000)

    wait_for('HEARTBEAT', lambda m: m.autopilot == M.MAV_AUTOPILOT_ARDUPILOTMEGA, 15)
    for number, hz in [(33,20),(245,20),(74,10)]:
        command(M.MAV_CMD_SET_MESSAGE_INTERVAL, number, 1000000//hz)
    wait_for('GLOBAL_POSITION_INT',lambda m: m.lat and m.time_boot_ms > 26000,60)
    switch('QLOITER')
    angle = math.radians(bearing)
    coords = [(LAT, LON, 0)]
    start_lat = LAT
    if leg_start is not None:
        start_lat += leg_start/111319.49
        coords.append((start_lat, LON, height))
    coords.append((start_lat + 1500*math.cos(angle)/111319.49,
               LON + 1500*math.sin(angle)/(111319.49*math.cos(math.radians(LAT))),height))
    mav.mission_count_send(1,1,len(coords))
    while True:
        req = receive()
        if req.get_type() in ('MISSION_REQUEST','MISSION_REQUEST_INT'):
            lat,lon,alt = coords[req.seq]
            mav.mission_item_int_send(1,1,req.seq,M.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                M.MAV_CMD_NAV_WAYPOINT,0,1,0,15 if req.seq==1 and leg_start is not None else 0,0,0,round(lat*1e7),round(lon*1e7),alt)
        if req.get_type() == 'MISSION_ACK':
            if req.type != M.MAV_MISSION_ACCEPTED:
                raise RuntimeError(str(req))
            break
    for attempt in range(10):
        command(M.MAV_CMD_COMPONENT_ARM_DISARM,1)
        ack = wait_for('COMMAND_ACK',lambda m: m.command==M.MAV_CMD_COMPONENT_ARM_DISARM,5)
        if ack.result == 0:
            break
        wait_for('GLOBAL_POSITION_INT',lambda m: m.time_boot_ms >= 29000 + 3000*attempt,8)
    else:
        raise RuntimeError("Arming refused")
    start = pos.time_boot_ms
    steady = None
    while pos.time_boot_ms < start + 65000:
        receive()
        error = height-pos.relative_alt/1000
        throttle = round(1500 + max(-370,min(400,210*error + 0.45*pos.vz)))
        if abs(error) < .3 and abs(pos.vz) < 25:
            if steady is None:
                steady = pos.time_boot_ms
            if pos.time_boot_ms-steady > settle*1000:
                break
        else:
            steady = None
    else:
        raise RuntimeError('Hover not stabilized')
    throttle = 1500
    switch('AUTO')
    auto = pos.time_boot_ms/1000
    while pos.time_boot_ms/1000 < (finish+seconds+6 if finish else auto+45):
        receive()
        if pos.relative_alt < 800:
            raise RuntimeError('Near ground after AUTO')
    if finish is None:
        raise RuntimeError("Missing Transition done")
    print("Finished",finish,latest_state)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('folder', type=Path)
    parser.add_argument('--height',type=float,default=10)
    parser.add_argument('--leg-start',type=float,default=0,help='Start of the tracked leg, metres north of home')
    parser.add_argument('--bearing',type=float,default=0)
    parser.add_argument('--wind',type=float,default=0)
    parser.add_argument('--speedup',type=float,default=8)
    parser.add_argument('--model',choices=['native'],default='native')
    parser.add_argument('--port',type=int,default=16260)
    parser.add_argument('--params',type=Path)
    parser.add_argument('--seconds',type=float,default=30)
    parser.add_argument('--settle',type=float,default=3.5)
    opt = parser.parse_args()
    if not os.getenv("ARDUPILOT_ROOT"):
        parser.error("Set ARDUPILOT_ROOT to your ArduPilot source directory")
    ap = Path(os.environ["ARDUPILOT_ROOT"]).expanduser().resolve()
    binary = ap / "build/sitl/bin/arduplane"
    baseline = ap / "Tools/autotest/default_params/quadplane.parm"
    if not binary.is_file() or not os.access(binary, os.X_OK) or not baseline.is_file():
        parser.error("Check the SITL build and QuadPlane defaults under ARDUPILOT_ROOT")
    folder = opt.folder.resolve()
    folder.mkdir(parents=True)
    import json
    (folder/'settings.json').write_text(json.dumps(vars(opt),default=str,indent=2))
    print(vars(opt))
    processes = []
    defaults = [baseline]
    config = folder/'test.parm'
    config.write_text(f'SIM_WIND_SPD {opt.wind}\nSIM_WIND_DIR 90\nSIM_WIND_T 1\n')
    with socket.socket() as check:
        check.bind(('127.0.0.1',opt.port))
    try:
        model='quadplane'
        if opt.params:
            (folder/'extra.parm').write_text(opt.params.read_text())
            defaults.append(folder/'extra.parm')
        params=','.join(map(str,defaults+[config]))
        cmd=[str(binary),'--model',model,'--defaults',params,
             '--home',f'{LAT},{LON},584,0','--speedup',str(opt.speedup),'--base-port',str(opt.port)]
        if model=='quadplane':
            cmd.extend(['-I',str(opt.port % 100 + 10)])
        print(cmd)
        proc=subprocess.Popen(cmd,cwd=folder, start_new_session=True,
                stdout=(folder/'sitl.log').open('w'),stderr=subprocess.STDOUT)
        processes.append(proc)
        for attempt in range(60):
            if proc.poll() is not None:
                raise RuntimeError('SITL exited')
            try:
                link=mavutil.mavlink_connection(f'tcp:127.0.0.1:{opt.port}',retries=1)
                break
            except OSError:
                time.sleep(.1)
        else:
            raise RuntimeError('No connection')
        try:
            run_mission(link,opt.height,opt.bearing,opt.seconds,opt.leg_start,opt.settle)
        finally:
            link.close()
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGTERM)
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGKILL)
                    process.wait()

if __name__=='__main__':
    main()
