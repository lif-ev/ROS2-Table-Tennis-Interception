#!/usr/bin/env python3
"""Stage 08 measurement of the mounted TurtleBot3 candidate in Gazebo."""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import time

import numpy as np

from check_intercept import crossing, truth
from check_physics import read_messages
from check_vision import ROOT, WORLD, gz_stamp, run_gz, save, service, stop, wait_for
from robot_world import PLANE, robot_world


def check(out):
    out.mkdir(parents=True)
    os.environ['GZ_PARTITION'] = f'hw4_burger_test_{os.getpid()}'
    world=out/'world.sdf'
    robot_world(world,'burger',(-10.,0,1.15),stationary=True)
    run_gz('sdf','-k',str(world))
    procs=[]
    try:
        def launch(file,*args):
            with (out/file).open('w') as log:
                procs.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        launch('server.log','gz','sim','-s','-v','3',str(world))
        wait_for(lambda: WORLD+'/control' in run_gz('service','-l'),'Burger world')
        for file,topic in [('pose','/model/turtlebot3_burger/pose'),('odom','/hw4/burger_odom')]:
            launch(file+'.jsonstream','stdbuf','-oL','gz','topic','-e','--json-output','-t',topic)
        time.sleep(.8)
        def trace():
            return list(read_messages(out/'pose.jsonstream'))
        def step(to,steps):
            service('/control','gz.msgs.WorldControl',f'pause: true multi_step: {steps}')
            wait_for(lambda: bool(trace()) and gz_stamp(trace()[-1])/1e9>=to-.006,'Burger pose samples')
        def command(velocity,turn):
            run_gz('topic','-t','/hw4/burger_cmd','-m','gz.msgs.Twist','-p',
                   f'linear: {{x: {velocity}}} angular: {{z: {turn}}}')
            time.sleep(.2)
        step(.5,500)
        command(.22,0)
        step(1.27,770)
        command(0,0)
        step(1.62,350)
        command(0,1.6)
        step(2.37,750)
        command(0,0)
        step(2.72,350)
        time.sleep(.3)
    finally:
        for proc in reversed(procs): stop(proc)
    rows=trace()
    t=np.array([gz_stamp(m)/1e9 for m in rows]); y=np.array([m['position'].get('y',0.) for m in rows])
    x=np.array([m['position'].get('x',0.) for m in rows])
    z=np.array([m['position'].get('z',0.) for m in rows])
    dt=np.diff(t); v=np.diff(y)/dt
    forward=(t[:-1]>.50)&(t[:-1]<1.27)
    rolling=np.convolve(v,np.ones(8)/8,mode='valid')
    start=np.flatnonzero((t[:-1]>.50)&(v>.025))
    angle=lambda o: math.atan2(2*(o.get('w',1)*o.get('z',0)+o.get('x',0)*o.get('y',0)),1-2*(o.get('y',0)**2+o.get('z',0)**2))
    at=lambda s: int(np.argmin(abs(t-s)))
    def lead_target(name,folder,r):
        tt,p,table,_=truth(folder)
        v=crossing(tt,p,0,PLANE,table[0][0],table[1][0] if len(table)>1 else 1.25,True)
        return {'case':name,'y_m':float(v[1][1]),'z_m':float(v[1][2]),'time_s':v[0],
                'lead_s':v[0]-r['events'][0]['pub_s']} if v else None
    source=ROOT/'results/stage07_extension/validation_final'
    archived=json.loads((source/'summary.json').read_text())
    targets=[lead_target(r['case'],source/r.get('data_dir',r['case']),r) for r in archived['cases'] if r['case'].startswith('valid_')]
    targets=[p for p in targets if p]
    for p in targets:
        p['travel_lower_bound_m']=max(0.,abs(p['y_m'])-.09)
        p['optimistic_allowed_m']=.22*p['lead_s']
    measured={'peak_velocity_m_s':float(np.max(v[forward])),
              'startup_to_0_025_s':float(t[start[0]]-.5) if len(start) else None,
              'smoothed_peak_accel_m_s2':float(np.max(np.diff(rolling)[(t[8:-1]>.52)&(t[8:-1]<.82)]/.005)),
              'smoothed_peak_decel_m_s2':float(np.min(np.diff(rolling)[(t[8:-1]>1.27)&(t[8:-1]<1.58)]/.005)),
              'displacement_0_77s_m':float(y[at(1.27)]-y[at(.5)]),
              'braking_distance_m':float(y[at(1.62)]-y[at(1.27)]),
              'x_drift_before_turn_m':float(np.ptp(x[at(.5):at(1.62)])),
              'z_range_before_turn_m':float(np.ptp(z[at(.5):at(1.62)])),
              'yaw_change_0_75s_rad':float(np.unwrap([angle(m['orientation']) for m in rows])[at(2.37)]-np.unwrap([angle(m['orientation']) for m in rows])[at(1.62)]),
              'targets':targets}
    save(out/'summary.json',measured)
    print(json.dumps(measured,indent=2))
    if measured['displacement_0_77s_m']<.02:
        raise SystemExit('No valid physical drive response in this test')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    check(parser.parse_args().out.resolve())
