"""Offline SITL only. Steady ENU wind, body-x Pitot reading, no control outputs."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import queue
import signal
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from px4_msgs.msg import DifferentialPressure
from gz.transport13 import Node as GzNode
from gz.msgs10.odometry_pb2 import Odometry


def pressure(u, q, wind, z):
    # Same pressure, atmosphere and sign as scripts/paper_wind_pitot.py.
    norm = math.hypot(*q)
    if norm < 1.e-12 or not math.isfinite(norm):
        raise ValueError('invalid attitude')
    x, y, v, w = (j / norm for j in q)
    axis = (1 - 2 * (y*y + v*v), 2 * (x*y + w*v), 2 * (x*v - w*y))
    axial = u - sum(a*b for a,b in zip(axis,wind))
    temp = 288.15 - .0065*z
    if not math.isfinite(axial) or not math.isfinite(temp) or temp <= 0:
        raise ValueError('invalid air data')
    rho = 1.225 / (288.15/temp)**4.256
    return math.copysign(.5*rho*axial**2, axial), temp-273.15, axial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--instance', type=int, required=True)
    ap.add_argument('--model', required=True)
    ap.add_argument('--wind', type=float, nargs=3, required=True)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--seed', type=int, required=True)
    args = ap.parse_args()
    if not os.environ.get('GZ_PARTITION') or not os.environ.get('ROS_DOMAIN_ID'):
        raise RuntimeError('use isolated GZ_PARTITION and ROS_DOMAIN_ID for SITL')
    args.out.mkdir(exist_ok=True, parents=True)
    ns = os.environ.get('PX4_UXRCE_DDS_NS') or (f'px4_{args.instance}' if args.instance else '')
    output = ('/' + ns.strip('/') if ns else '') + '/fmu/in/differential_pressure'
    input_topic = f'/model/{args.model}/odometry_gt'
    rng = np.random.default_rng(args.seed)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    ros = rclpy.create_node('sitl_pitot_' + str(args.instance))
    pub = ros.create_publisher(DifferentialPressure, output, qos_profile_sensor_data)
    gz = GzNode()
    inbox = queue.SimpleQueue()
    active = True

    def stop(*_):
        nonlocal active
        active = False

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    gz.subscribe(Odometry, input_topic, inbox.put)
    print(f'SITL {input_topic} -> {output} ROS_DOMAIN_ID={os.environ["ROS_DOMAIN_ID"]}')
    ready = args.out / 'pitot.ready'
    ok = 0
    prev = None
    sent = 0
    try:
        with (args.out / 'pitot_sensor.csv').open('x', newline='', buffering=1) as f:
            writer = csv.writer(f)
            writer.writerow(['time_s','body_u_mps','wind_e','wind_n','wind_u','relative_axial_mps','pressure_ideal_pa','pressure_noisy_pa','temperature_c','subscribers','z_enu','q_x','q_y','q_z','q_w'])
            while active:
                try:
                    m = inbox.get(timeout=.2)
                except queue.Empty:
                    continue
                t = m.header.stamp.sec * 1_000_000 + m.header.stamp.nsec // 1000
                if prev is not None and t < prev:
                    raise RuntimeError('clock rollback')
                if prev is not None and t - prev < 124999:
                    continue
                prev = t
                q = m.pose.orientation
                z = m.pose.position.z
                u = m.twist.linear.x
                quat = (q.x, q.y, q.z, q.w)
                ideal, temp, axial = pressure(u, quat, args.wind, z)
                noisy = ideal + float(rng.normal(0, 1.0))
                sample = DifferentialPressure(timestamp=t, timestamp_sample=t, device_id=1377548,
                    differential_pressure_pa=noisy, temperature=temp)
                pub.publish(sample)
                n = pub.get_subscription_count()
                sent += 1
                writer.writerow([t*1.e-6,u,*args.wind,axial,ideal,noisy,temp,n,z,*quat])
                ok = ok+1 if n>0 else 0
                if ok == 5 and not ready.exists():
                    temp_path = args.out / 'pitot.status.tmp'
                    temp_path.write_text(json.dumps(dict(topic=output,seed=args.seed,wind=args.wind,subscribers=n,t_us=t))+'\n')
                    temp_path.rename(ready)
                    print('SITL pitot publishing', t, n)
    finally:
        print('SITL pitot sent', sent)
        gz.unsubscribe(input_topic)
        ros.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
