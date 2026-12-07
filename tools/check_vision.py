#!/usr/bin/env python3
"""Run the online ROS vision node and independently score its published points."""

import argparse
from contextlib import ExitStack
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from check_rgbd import POSITIONS, ROOT, WORLD, run_gz, service, stop

BUILD = ROOT / 'install/hw4_ball_vision/lib/hw4_ball_vision'
PARAMS = ROOT / 'src/hw4_ball_vision/config/vision.yaml'
SCENE = ROOT / 'worlds/table_tennis_rgbd.sdf'


def wait_for(condition, description, seconds=22):
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(0.03)
    raise RuntimeError(f'Timed out: {description}')


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+'\n')


def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def read_json_stream(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def gz_stamp(msg):
    t = msg['header']['stamp']
    return int(t.get('sec',0))*10**9+int(t.get('nsec',0))


def validate_calibration():
    configured = yaml.safe_load(PARAMS.read_text())['hw4_ball_vision']['ros__parameters']
    world = ET.parse(SCENE).getroot().find('world')
    model = world.find("model[@name='hw4_rgbd_mount']")
    pose = [float(x) for x in model.findtext('pose').split()]
    assert pose == configured['camera_xyz_m']+configured['camera_rpy_rad']
    assert world.get('name') == configured['world_frame']
    assert model.findtext('link/sensor/camera/optical_frame_id') == configured['optical_frame']


def run_case(mode, output, monitor_visuals=False):
    output.mkdir(parents=True,exist_ok=False)
    os.environ['GZ_PARTITION'] = f'hw4_vision_eval_{os.getpid()}_{mode}'
    scene = SCENE
    if mode != 'dynamic':
        scene = output/'static_test.sdf'
        subprocess.run([sys.executable,str(ROOT/'tools/rgbd_world.py'),str(scene),'--static-test'],check=True)
    all_windows = []
    monitor = output/'monitor'
    evidence = output/'vision'
    subprocess_args = ['--ros-args','--params-file',str(PARAMS),'-p',f'evidence_dir:={evidence}',
                       '-p',f'evidence_stride:={8 if mode == "dynamic" else 13}']
    if mode == 'invalid':
        for original, renamed in (('image','rgb'),('depth_image','depth'),('camera_info','info')):
            subprocess_args.extend(['-r',f'/hw4/rgbd/{original}:=/hw4/test/{renamed}'])

    with ExitStack() as stack:
        def launch(name,args):
            log = stack.enter_context((output/name).open('w'))
            child = subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            stack.callback(stop,child)
            return child

        gazebo = ['gz','sim','-s','-v','3']
        if mode != 'dynamic': gazebo.append('-r')
        launch('gazebo.log',[*gazebo,str(scene.resolve())])
        wait_for(lambda: WORLD+'/control' in run_gz('service','-l'),'Gazebo world ready')
        launch('bridge.log',['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge','--ros-args','-p',
                             f'config_file:={ROOT / "config/rgbd_bridge.yaml"}'])
        launch('vision.log',[str(BUILD/'ball_vision'),*subprocess_args])
        monitor_mode = 'visual' if monitor_visuals and mode!='invalid' else mode
        launch('monitor.log',[str(BUILD/'vision_monitor'),str(monitor),monitor_mode])
        launch('truth_pose.jsonstream',['stdbuf','-oL','gz','topic','-e','--json-output','-t','/model/ping_pong_ball/pose'])
        if mode == 'dynamic':
            launch('contact.jsonstream',['stdbuf','-oL','gz','topic','-e','--json-output','-t','/hw4/table_contact'])
        wait_for(lambda: (monitor/'ready.txt').exists(),'independent ROS graph discovery')

        def clock():
            path = monitor/'clock.txt'
            return int(path.read_text().strip() or 0) if path.exists() else 0

        if mode == 'dynamic':
            time.sleep(0.7)
            run_gz('topic','-t',WORLD+'/wrench','-m','gz.msgs.EntityWrench','-p',
                   'entity: {name: "ping_pong_ball::ball_link" type: LINK} wrench: {force: {x: 3.24 z: 0.81}}')
            service('/control','gz.msgs.WorldControl','pause: false')
            wait_for(lambda: clock() >= 730_000_000,'complete low-speed throw')
        else:
            planned = (list(POSITIONS.items())+[('no_ball',(-10.0,0.0,1.13))] if mode=='static'
                       else [('invalid_depth',POSITIONS['mid'])])
            wait_for(lambda: clock() > 0,'ROS clock sample')
            for name,(x,y,z) in planned:
                service('/set_pose','gz.msgs.Pose', f'name: "ping_pong_ball" position: {{x: {x} y: {y} z: {z}}} orientation: {{w: 1}}')
                start = clock()
                all_windows.append((name,start+220_000_000,start+520_000_000,(x,y,z)))
                wait_for(lambda: clock() >= start+570_000_000,f'{name} test frames')
        service('/control','gz.msgs.WorldControl','pause: true')
        time.sleep(0.45)
    if mode == 'dynamic':
        contacts = read_json_stream(output/'contact.jsonstream')
        contact = next(c for message in contacts for c in message['contact']
                       if {'playing_surface','ball_collision'} == {c[key]['name'].split('::')[-1] for key in ('collision1','collision2')})
        all_windows.append(('pre_contact',1,gz_stamp(contact),None))
        save(output/'first_contact.json',contact)
    return score(mode,output,all_windows)


def vector(row, keys):
    return np.array([float(row[k]) for k in keys])


def errors(values):
    error = np.array(values)*1000
    length = np.linalg.norm(error,axis=1)
    return {'samples':len(length),'axis_bias_mm':error.mean(axis=0).tolist(),
            'axis_mae_mm':np.abs(error).mean(axis=0).tolist(),'mean_euclidean_mm':float(length.mean()),
            'rmse_euclidean_mm':float(np.sqrt(np.mean(length**2))),
            'max_euclidean_mm':float(length.max())}


def score(mode,output,windows):
    inputs = rows(output/'monitor/inputs.csv')
    stamps = {stream:{int(r['stamp_ns']) for r in inputs if r['stream']==stream} for stream in ('rgb','depth','info')}
    triplets = set.intersection(*stamps.values())
    observations = {int(r['stamp_ns']):r for r in rows(output/'vision/observations.csv')}
    ros_points = rows(output/'monitor/points.csv')
    output_times = [int(p['stamp_ns']) for p in ros_points]
    assert all(s < t for s,t in zip(output_times,output_times[1:])), 'ROS output stamps must strictly increase'
    assert all(p['frame']=='hw4_table_tennis' for p in ros_points), 'incorrect world frame'
    assert all(s in observations and observations[s]['status']=='ok' for s in output_times), 'ROS point without same-stamp detection'
    for ros_point,t in zip(ros_points,output_times):
        assert np.max(np.abs(vector(ros_point,'xyz')-vector(observations[t],'xyz'))) < 1e-8
    truth = read_json_stream(output/'truth_pose.jsonstream')
    truth_times = np.array([gz_stamp(m) for m in truth],dtype=np.int64)
    truth_xyz = np.array([[m['position'].get(ax,0) for ax in 'xyz'] for m in truth])
    cases = {}
    combined_raw,combined_corrected = [],[]
    with (output/'errors.csv').open('w') as errors_file:
        writer = csv.writer(errors_file)
        writer.writerow(['case','stamp_ns','truth_x','truth_y','truth_z','raw_ex_mm','raw_ey_mm','raw_ez_mm',
                         'ex_mm','ey_mm','ez_mm','raw_norm_mm','norm_mm'])
        for name,start,end,posed in windows:
            in_window = lambda t: start<=t<end
            observed = [r for t,r in observations.items() if in_window(t)]
            points = [r for r in ros_points if in_window(int(r['stamp_ns']))]
            indices = [t for t in output_times if in_window(t)]
            counts = {state:sum(r['status']==state for r in observed) for state in sorted({r['status'] for r in observed})}
            monitor_triplets = sum(in_window(t) for t in triplets)
            expected_stamps = {t for t in triplets if in_window(t)} | {int(r['stamp_ns']) for r in observed}
            gap = np.diff(indices)/1e9
            wall = [float(r['wall_s']) for r in points]
            stats = {'received_by_monitor':{k:sum(in_window(t) for t in v) for k,v in stamps.items()},
                     'monitor_same_stamp_triplets':monitor_triplets,'observed_triplets_union':len(expected_stamps),
                     'node_processed':len(observed),'status_counts':counts,'published_received':len(points),
                     'detection_rate':sum(r['status']=='ok' for r in observed)/len(observed) if observed else None,
                     'output_per_observed_triplet':len(points)/len(expected_stamps) if expected_stamps else None,
                     'input_window_s':[start/1e9,end/1e9],
                     'mean_process_ms':float(np.mean([float(r['process_ms']) for r in observed])) if observed else None,
                     'p95_process_ms':float(np.percentile([float(r['process_ms']) for r in observed],95)) if observed else None,
                     'first_output_s':indices[0]/1e9 if indices else None,'last_output_s':indices[-1]/1e9 if indices else None,
                     'mean_output_sim_hz':float(1/gap.mean()) if gap.size else None,
                     'max_output_gap_ms':float(gap.max()*1000) if gap.size else None,
                     'mean_output_wall_hz':(len(wall)-1)/(wall[-1]-wall[0]) if gap.size else None}
            if not observed:
                raise RuntimeError(f'No frames processed in {name}')
            if name in ('no_ball','invalid_depth'):
                rejection = 'no_ball' if name=='no_ball' else 'invalid_depth'
                assert not points and counts.get(rejection)==len(observed), f'{name} negative control failed: {stats}'
            elif indices:
                raw, corrected = [],[]
                for ros,t in zip(points,indices):
                    if posed is None:
                        if truth_times.size<2 or not truth_times[0]<=t<=truth_times[-1]:
                            continue
                        actual = np.array([np.interp(t,truth_times,truth_xyz[:,i]) for i in range(3)])
                    else:
                        actual = np.array(posed)
                    raw_error = vector(observations[t],('raw_x','raw_y','raw_z'))-actual
                    fixed_error = vector(ros,'xyz')-actual
                    raw.append(raw_error); corrected.append(fixed_error)
                    writer.writerow([name,t,*actual,*(raw_error*1000),*(fixed_error*1000),
                                     np.linalg.norm(raw_error)*1000,np.linalg.norm(fixed_error)*1000])
                if not corrected:
                    raise RuntimeError(f'No independent truth coverage for {name}')
                stats.update({'raw':errors(raw),'corrected':errors(corrected)})
                if posed is not None:
                    mask = (truth_times>=start) & (truth_times<end)
                    assert mask.any() and np.max(np.abs(truth_xyz[mask]-actual)) < 1e-5, f'{name} actual pose differs from test fixture'
                combined_raw.extend(raw); combined_corrected.extend(corrected)
            cases[name] = stats
    scorecard = {'test':mode,'cases':cases}
    if combined_corrected:
        scorecard['raw']=errors(combined_raw)
        scorecard['corrected']=errors(combined_corrected)
    visual_file = output/'monitor/visual_messages.csv'
    if visual_file.exists():
        messages = rows(visual_file)
        overlay_stamps, mask_stamps = set(), set()
        for msg in messages:
            t = int(msg['stamp_ns'])
            assert t in observations, 'visualization timestamp missing from processed frames'
            if msg['stream']=='marker':
                assert msg['frame']=='hw4_table_tennis'
                if msg['format']=='add': assert observations[t]['status']=='ok'
            else:
                assert msg['frame']=='hw4_rgbd_optical' and int(msg['bytes'])>0
                if msg['stream']=='annotated':
                    assert msg['format']=='bgr8'
                    overlay_stamps.add(t)
                else:
                    assert msg['format']=='mono8'
                    mask_stamps.add(t)
        assert overlay_stamps & mask_stamps and any(m['stream']=='marker' and m['format']=='add' for m in messages)
        scorecard['visual_messages']={stream:sum(m['stream']==stream for m in messages) for stream in ('annotated','mask','marker')}
    save(output/'summary.json',scorecard)
    for name,stats in cases.items():
        print(name, stats['status_counts'], 'ROS outputs',stats['published_received'],
              'mean corrected mm',stats.get('corrected',{}).get('mean_euclidean_mm'),flush=True)
    return scorecard


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=['all','static','dynamic','invalid'])
    parser.add_argument('output',type=Path)
    parser.add_argument('--check-visual',action='store_true',help='also subscribe to annotated images, masks and markers')
    args = parser.parse_args()
    validate_calibration()
    args.output.mkdir(parents=True,exist_ok=True)
    for case in ('static','dynamic','invalid') if args.mode=='all' else (args.mode,):
        run_case(case,args.output.resolve()/case,args.check_visual)
