#!/usr/bin/env python3
"""Stage 08–10 ROS/Gazebo evaluator; only the evaluator reads Gazebo truth."""

import argparse
from collections import Counter
from contextlib import ExitStack
from dataclasses import replace
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np

from check_intercept import CONFIG, EXEC, TRIALS, Trial, crossing, events, fit_truth, truth, verify_launch
from check_vision import BUILD, PARAMS, ROOT, WORLD, rows, run_gz, save, service, stop, wait_for
from robot_world import HOME_Z, PLANE, robot_world

ROBOT = ROOT/'install/hw4_paddle_control/lib/hw4_paddle_control/paddle_control'
ROBOT_CONFIG = ROOT/'src/hw4_paddle_control/config/control.yaml'
BRIDGE = '/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge'
MOTION = Trial((-10.,0.,1.2),(0.,0.,0.),PLANE,'no_ball')
REFERENCE = replace(TRIALS['valid_2'],plane=PLANE)
NORMAL = {name:replace(TRIALS[name],plane=PLANE) for name in ('valid_1','valid_2','valid_3','valid_4','valid_6')}
NORMAL.update({
    'offset_left': Trial((-1.33,-.35,1.46),(2.58,-.14,.30),PLANE),
    'offset_right': Trial((-1.32,.29,1.43),(2.65,.22,.32),PLANE),
    'low_left': Trial((-1.31,-.32,1.46),(2.46,.06,.31),PLANE),
    'high_right': Trial((-1.50,.20,1.64),(2.76,.28,.10),PLANE),
    'near_center': Trial((-1.39,-.01,1.50),(2.61,.05,.26),PLANE),
    'reverse_y': Trial((-1.38,.35,1.51),(2.62,-.54,.23),PLANE),
    'cross_left': Trial((-1.28,.10,1.47),(2.55,-.52,.26),PLANE),
})
ABNORMAL = {name:replace(TRIALS[name],plane=PLANE) for name in ('no_ball','stationary','net_hit','no_clear','early_table','interruption')}
ABNORMAL.update({
    'out_of_range':Trial((-1.25,.38,1.58),(2.27,.38,.20),PLANE,'range'),
    'late':replace(NORMAL['valid_6'],expected='late'),
})


def run(name, trial, out, mode='online', demo=None):
    out.mkdir()
    os.environ['GZ_PARTITION']=f'hw4_robot_{os.getpid()}_{name}'
    scene=out/'world.sdf'
    robot_world(scene,'rail',trial.start,stationary=trial.expected in ('stationary','no_ball'))
    ball_xml=None
    if any(trial.velocity):
        tree=ET.parse(scene)
        world=tree.find('world')
        ball=world.find("model[@name='ping_pong_ball']")
        ball_xml='<sdf version="1.9">'+ET.tostring(ball,encoding='unicode')+'</sdf>'
        world.remove(ball)
        tree.write(scene,encoding='utf-8',xml_declaration=True)
        (out/'launch_ball.sdf').write_text(ball_xml)
    with ExitStack() as stack:
        def start(logname,*args):
            stream=stack.enter_context((out/logname).open('w'))
            proc=subprocess.Popen([str(x) for x in args],stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
            stack.callback(stop,proc)
            return proc

        server=start('gazebo.log','gz','sim','-s','-v','3',scene)
        def alive():
            if server.poll() is not None:
                raise RuntimeError(f'Gazebo stopped; see {out / "gazebo.log"}')
        wait_for(lambda: WORLD+'/control' in run_gz('service','-l'),'robot world ready')
        for filename,topic in [('pose','/model/ping_pong_ball/pose'),('table','/hw4/table_contact'),
                               ('net','/hw4/net_contact'),('paddle','/hw4/paddle_contact')]:
            start(filename+'.jsonstream','stdbuf','-oL','gz','topic','-e','--json-output','-t',topic)
        for config,name_ in [('rgbd_bridge.yaml','bridge'),('paddle_bridge.yaml','paddle_bridge')]:
            start(name_+'.log',BRIDGE,'--ros-args','-p',f'config_file:={ROOT / "config" / config}')
        control_args=['--ros-args','--params-file',ROBOT_CONFIG,'-p',f'log_path:={out / "control.csv"}']
        if mode in ('motion','physical','passive'):
            control_args+=['-p','test_mode:=true']
        if trial.expected=='late':
            control_args+=['-p','max_speed_y:=0.12']
        start('control.log',ROBOT,*control_args)
        if mode in ('online','passive'):
            vis=[BUILD/'ball_vision','--ros-args','--params-file',PARAMS]
            if name.removesuffix('_retry') in ('valid_2','offset_left','high_right','reference') or demo:
                vis += ['-p',f'evidence_dir:={out / "vision"}','-p','evidence_stride:=4']
            start('vision.log',*vis)
            predictor=[EXEC/'ball_intercept','--ros-args','--params-file',CONFIG,'-p',f'plane_x_m:={PLANE}']
            if trial.expected=='interruption':
                predictor+=['-r','/hw4/ball/position:=/hw4/test/intercept_interrupted']
            start('intercept.log',*predictor)
            start('monitor.log',EXEC/'intercept_monitor',out,trial.expected,'--ros-args','-p','use_sim_time:=true')
            wait_for(lambda:(out/'ready.txt').exists(),'online ROS listeners')
        if demo:
            start('gazebo_gui.log','gz','sim','-g','--gui-config',ROOT/'worlds/view.config','-v','3')
            start('rviz.log','/opt/ros/jazzy/lib/rviz2/rviz2','-d',ROOT/'config/paddle.rviz','--ros-args','-p','use_sim_time:=true')
            with (out/'topics.txt').open('w') as graph:
                subprocess.run(['ros2','topic','list','--no-daemon','--spin-time','1','-t'],
                               stdout=graph,stderr=subprocess.STDOUT,timeout=12,check=True)
        time.sleep(1.3 if demo else .65)

        def goal(y,z):
            payload=f'{{header: {{frame_id: hw4_table_tennis}}, point: {{x: {PLANE}, y: {y}, z: {z}}}}}'
            with (out/'manual_goals.log').open('a') as log:
                subprocess.run(['ros2','topic','pub','--once','--keep-alive','0.2','/hw4/test/paddle_goal',
                                'geometry_msgs/msg/PointStamped',payload],stdout=log,stderr=subprocess.STDOUT,
                               timeout=15,check=True)

        def clock():
            alive()
            if (out/'clock.txt').exists():
                return int((out/'clock.txt').read_text())/1e9
            path=out/'control.csv'
            if not path.exists(): return 0.
            with path.open('rb') as stream:
                size=stream.seek(0,2)
                stream.seek(max(0,size-1024))
                lines=stream.read().splitlines()
            for line in reversed(lines[1:]):
                if line.startswith(b'sample,'): return int(line.split(b',')[1])/1e9
            return 0.

        if mode=='physical':
            goal(-.174,1.06)
        vx,vy,vz=trial.velocity
        def launch_ball():
            run_gz('topic','-t',WORLD+'/wrench','-m','gz.msgs.EntityWrench','-p',
                   ('entity: {name: "ping_pong_ball::ball_link" type: LINK} '
                    f'wrench: {{force: {{x: {vx*2.7:g} y: {vy*2.7:g} z: {vz*2.7:g}}}}}'))
            time.sleep(.12)
        if any(trial.velocity):
            # Wait for physical joint feedback before creating the test ball.
            for _ in range(8):
                service('/control','gz.msgs.WorldControl','pause: true multi_step: 10')
                time.sleep(.35)
                if '\nsample,' in (out/'control.csv').read_text(): break
            else:
                raise RuntimeError(f'joint feedback not ready: {out}')
            service('/create','gz.msgs.EntityFactory','sdf: '+json.dumps(ball_xml))
            service('/control','gz.msgs.WorldControl','pause: true multi_step: 1')
            time.sleep(.20)
            launch_start=clock()
            save(out/'launch_fixture.json',{'start_s':launch_start})
            launch_ball()
        else:
            launch_start=0.
        if demo=='pause':
            checkpoints=[(210,'A accepted and paddle moving'),(380,'Before first table contact'),
                         (525,'Bounce and net crossing'),(670,'B correction and revised goal'),(868,'Physical paddle contact')]
            elapsed=0
            for until,label in checkpoints:
                while elapsed<until:
                    advance=min(30,until-elapsed)
                    service('/control','gz.msgs.WorldControl',f'pause: true multi_step: {advance}')
                    elapsed+=advance
                    time.sleep(.13)
                input(f'{launch_start+elapsed/1000:.3f} s | {label}. Enter to continue. ')
        else:
            service('/control','gz.msgs.WorldControl','pause: false')
            if mode=='motion':
                wait_for(lambda:clock()>.10,'joint feedback')
                for y,z,slot in [(0.32,1.20,.65),(-.25,.93,1.05)]:
                    goal(y,z)
                    start_time=clock()
                    wait_for(lambda:clock()>start_time+slot,'joint test following goal')
            else:
                wait_for(lambda:clock()>launch_start+(1.75 if name.startswith('two_throws') else 1.27),
                         'end of simulated flight and return',seconds=75)
            service('/control','gz.msgs.WorldControl','pause: true')
            if name.startswith('two_throws'):
                service('/remove','gz.msgs.Entity','name: "ping_pong_ball" type: MODEL')
                service('/control','gz.msgs.WorldControl','pause: false')
                wait_for(lambda:clock()>2.8,'same-process quiet period')
                service('/control','gz.msgs.WorldControl','pause: true')
                service('/create','gz.msgs.EntityFactory','sdf: '+json.dumps(ball_xml))
                service('/control','gz.msgs.WorldControl','pause: true multi_step: 1')
                time.sleep(.36)
                launch_ball()
                starts=clock()
                save(out/'second_fixture.json',{'start_s':starts})
                service('/control','gz.msgs.WorldControl','pause: false')
                wait_for(lambda:clock()>starts+1.27,'second shot on same clock')
                service('/control','gz.msgs.WorldControl','pause: true')
            if demo=='play': input('Flight complete. Enter to close the two windows. ')
        time.sleep(.35)
    if mode=='motion':
        return motion_score(out)
    if name.startswith('two_throws'):
        return repeat_score(out,trial)
    return evaluate(name,trial,out,mode)


def point(row,prefix):
    return [float(row[f'{prefix}_y']),float(row[f'{prefix}_z'])]


def motion_score(out):
    log=rows(out/'control.csv')
    goals=[r for r in log if r['state']=='test_target']
    samples=[r for r in log if r['kind']=='sample']
    transfers=[]
    for i,r in enumerate(goals):
        t=int(r['sim_ns'])
        end=int(goals[i+1]['sim_ns']) if i+1<len(goals) else int(samples[-1]['sim_ns'])+1
        nearby=[s for s in samples if t<=int(s['sim_ns'])<end]
        desired=point(r,'goal')
        settled=next((s for s in nearby if math.dist(point(s,'pos'),desired)<.008 and
                      math.hypot(float(s['vel_y']),float(s['vel_z']))<.10),None)
        transfers.append({'goal_yz_m':desired,'settled_s':(int(settled['sim_ns'])-t)/1e9 if settled else None,
                          'end_error_mm':math.dist(point(nearby[-1],'pos'),desired)*1000})
    motion={'moves':transfers,'max_velocity_m_s':[max(abs(float(r[k])) for r in samples) for k in ('vel_y','vel_z')],
            'max_command_m_s':[max(abs(float(r[k])) for r in samples) for k in ('cmd_y','cmd_z')]}
    motion['passed']=len(transfers)==2 and all(r['settled_s'] is not None and r['end_error_mm']<8 for r in transfers)
    return motion


def repeat_score(out,trial):
    t,p,table,net=truth(out)
    start=json.loads((out/'second_fixture.json').read_text())['start_s']
    launch_ok,initial=initial_measurement(out,t,p,trial)
    second_velocity=fit_truth(t,p,start,1)[1]
    launch_ok &= bool(np.linalg.norm(second_velocity-np.asarray(trial.velocity))<.035)
    paddle=events(out/'paddle.jsonstream','paddle_face')
    log=[r for r in rows(out/'control.csv') if r['kind']=='event']
    a=[r for r in log if r['state']=='accepted_a']; b=[r for r in log if r['state']=='accepted_b']
    spans=((0.,start),(start,start+1.27))
    qualified=[]
    for lower,upper in spans:
        first=next((item for item in table if lower<item[0]<upper and item[1][0]<0),None)
        hit=next((item for item in paddle if lower<item[0]<upper),None)
        qualified.append(bool(first and hit and first[0]<hit[0] and
                              crossing(t,p,0,.0265,first[0],hit[0],True) and
                              not any(first[0]<m[0]<hit[0] for m in net)))
    passes=launch_ok and all(qualified) and len(a)==len(b)==2 and [r['throw_id'] for r in a]==[r['throw_id'] for r in b]
    passes &= len({r['throw_id'] for r in a})==2
    return {'case':'two_throws','mode':'online','expected':'repeat','passed':passes,'fixture_launch':launch_ok,
            'initial_velocity_m_s':initial,'second_velocity_m_s':second_velocity.tolist(),'second_start_s':start,
            'contact_s':[hit[0] for hit in paddle],'qualified_each':qualified,
            'a_ids':[r['throw_id'] for r in a],'b_ids':[r['throw_id'] for r in b],
            'controller_states':dict(Counter(r['state'] for r in log))}


def evaluate(name,trial,out,mode):
    t,p,table,net=truth(out)
    launched,initial=initial_measurement(out,t,p,trial)
    paddle=events(out/'paddle.jsonstream','paddle_face')
    first=table[0][0] if table else None
    contact=paddle[0] if paddle else None
    net_exit=crossing(t,p,0,.0265,first or 0,contact[0] if contact else 1.27,True) if first else None
    log=rows(out/'control.csv')
    samples=[r for r in log if r['kind']=='sample']
    ctl_events=[r for r in log if r['kind']=='event']
    a=next((r for r in ctl_events if r['state']=='accepted_a'),None)
    b=next((r for r in ctl_events if r['state']=='accepted_b'),None)
    contact_ok=bool(contact and first and table[0][1][0]<0 and net_exit and not any(first<c[0]<contact[0] for c in net)
                    and (len(table)==1 or contact[0]<table[1][0]))
    result={'case':name,'mode':mode,'expected':trial.expected,'fixture_launch':launched,'initial_velocity_m_s':initial,
            'first_contact_s':first,'net_exit_s':net_exit[0] if net_exit else None,'net_contact_count':len(net),
            'contact_s':contact[0] if contact else None,'contact_xyz_m':contact[1].tolist() if contact else None,
            'contact_pair':['ping_pong_ball::ball_link::ball_collision','hw4_paddle::paddle_slide::paddle_face'] if contact else None,
            'qualified_contact':contact_ok,'a':a,'b':b,'controller_states':dict(Counter(r['state'] for r in ctl_events)),
            'online_hit':bool(a and contact_ok),'feedback_samples':len(samples)}
    if (out/'events.csv').exists():
        arrived=rows(out/'events.csv')
        result['prediction_events']={r['phase']:r for r in arrived}
    if a:
        accepted=int(a['sim_ns'])
        deadline=int((b or a)['deadline_ns'])
        during=[r for r in samples if accepted<=int(r['sim_ns'])<=int(contact[0]*1e9 if contact else deadline)]
        cmd=next((r for r in during if max(abs(float(r[k])) for k in ('cmd_y','cmd_z'))>.01),None)
        moved=next((r for r in during if math.hypot(float(r['vel_y']),float(r['vel_z']))>.035),None)
        at_eta=min(samples,key=lambda r:abs(int(r['sim_ns'])-deadline)) if samples else None
        at_contact=min(samples,key=lambda r:abs(int(r['sim_ns'])-round(contact[0]*1e9))) if samples and contact else None
        goal_yz=point(b or a,'goal')
        def settled_after(event, limit):
            after=int(event['sim_ns'])
            target=point(event,'goal')
            return next((int(r['sim_ns']) for r in samples if after<=int(r['sim_ns'])<=limit and
                         math.dist(target,point(r,'pos'))<.008 and
                         math.hypot(float(r['vel_y']),float(r['vel_z']))<.10),None)
        a_settled=settled_after(a,int(b['sim_ns']) if b else deadline)
        final_settled=settled_after(b or a,deadline)
        result.update(command_delay_ms=(int(cmd['sim_ns'])-int(a['pred_pub_ns']))/1e6 if cmd else None,
                      motion_delay_ms=(int(moved['sim_ns'])-int(a['pred_pub_ns']))/1e6 if moved else None,
                      motion_time_to_eta_s=(deadline-int(moved['sim_ns']))/1e9 if moved else None,
                      a_settle_s=(a_settled-accepted)/1e9 if a_settled is not None else None,
                      b_settle_s=(final_settled-int(b['sim_ns']))/1e9 if b and final_settled is not None else None,
                      tracking_error_mm=math.dist(goal_yz,point(at_eta,'pos'))*1e3 if at_eta else None,
                      paddle_yz_at_eta_m=point(at_eta,'pos') if at_eta else None,
                      paddle_yz_at_contact_m=point(at_contact,'pos') if at_contact else None,
                      correction_mm=math.dist(point(a,'goal'),point(b,'goal'))*1e3 if b else None,
                      distance_m=sum(math.dist(point(r,'pos'),point(s,'pos')) for r,s in zip(during,during[1:])))
    observed_motion=max((math.dist(point(r,'pos'),[0.,HOME_Z]) for r in samples),default=0.)
    result['max_displacement_m']=observed_motion
    result['passed']=launched and bool(samples)
    if mode=='physical': result['passed'] &= contact_ok
    if mode=='passive': result['passed'] &= not contact_ok and observed_motion<.01
    if mode=='online':
        if trial.expected in ('valid','interruption'):
            result['passed'] &= bool(a and b and contact_ok and observed_motion>.025)
        else:
            result['passed'] &= not a and not b and not contact_ok and observed_motion<.01
            if trial.expected=='range': result['passed'] &= bool(result['controller_states'].get('out_of_range'))
            if trial.expected=='late': result['passed'] &= bool(result['controller_states'].get('late_or_unreachable'))
    if not result['passed']:
        result['failure_reason']=('launch not delivered' if not launched else 'insufficient feedback' if not samples else
            'no accepted A event' if mode=='online' and not a and trial.expected in ('valid','interruption') else
            'no accepted B update' if a and not b else 'no qualifying flight contact' if not contact_ok else 'unexpected motion/contact')
    return result


def initial_measurement(out,t,p,trial):
    fixture=out/'launch_fixture.json'
    if not fixture.exists(): return verify_launch(t,p,trial)
    start=json.loads(fixture.read_text())['start_s']
    initial=fit_truth(t,p,start,1)[1]
    return bool(np.linalg.norm(initial-np.asarray(trial.velocity))<.035),initial.tolist()


def check(out,entries,demo=None):
    out.mkdir(parents=True)
    result=[]
    for name,trial,mode in entries:
        path=out/name
        try:
            report=run(name,trial,path,mode,demo)
        except (RuntimeError, subprocess.SubprocessError) as error:
            report={'case':name,'mode':mode,'expected':trial.expected,'passed':False,
                    'online_hit':False,'failure_reason':str(error),'controller_states':{}}
        save(path/'summary.json',report)
        if report.get('fixture_launch') is False:
            path=out/(name+'_retry')
            report=run(name+'_retry',trial,path,mode,demo)
            report['case']=name
            report['data_dir']=path.name
            report['fixture_failure_dir']=name
            save(path/'summary.json',report)
        result.append(report)
        print(name,report['passed'],report.get('contact_s'),report.get('controller_states',report.get('moves')),flush=True)
    normals=[r for r in result if r.get('expected')=='valid' and r.get('mode')=='online']
    overall={'case_count':len(result),'passed':sum(r['passed'] for r in result),
             'normal_contact_successes':sum(r['online_hit'] for r in normals),'normal_count':len(normals),'cases':result}
    for field in ('command_delay_ms','motion_delay_ms','motion_time_to_eta_s','a_settle_s','b_settle_s',
                  'distance_m','tracking_error_mm','correction_mm'):
        data=[r[field] for r in normals if r.get(field) is not None]
        if data: overall[field]={'mean':float(np.mean(data)),'min':min(data),'max':max(data)}
    save(out/'summary.json',overall)
    return overall


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    parser.add_argument('--suite',choices=['stage08','stage09','stage10'],default='stage10')
    parser.add_argument('--case',action='append',choices=list(NORMAL)+list(ABNORMAL))
    parser.add_argument('--demo',choices=['pause','play'])
    opts=parser.parse_args()
    if opts.demo:
        jobs=[('reference',REFERENCE,'online')]
    elif opts.case:
        cases=NORMAL|ABNORMAL
        jobs=[(n,cases[n],'online') for n in opts.case]
    elif opts.suite=='stage08':
        jobs=[('independent_motion',MOTION,'motion'),('independent_contact',REFERENCE,'physical')]
    elif opts.suite=='stage09':
        jobs=[('reference',REFERENCE,'online'),('repeat_reference',REFERENCE,'online'),('right',NORMAL['valid_6'],'online')]
    else:
        jobs=[(n,t,'online') for n,t in (NORMAL|ABNORMAL).items()]
        jobs.append(('two_throws',REFERENCE,'online'))
        jobs.extend((name+'_fixed',NORMAL[name],'passive') for name in ('valid_2','valid_6'))
    result=check(opts.out.resolve(),jobs,opts.demo)
    if opts.demo:
        reference=result['cases'][0]
        print(json.dumps({key:reference.get(key) for key in ('contact_s','contact_xyz_m','contact_pair',
              'command_delay_ms','motion_delay_ms','correction_mm','tracking_error_mm')},indent=2))
        print('Full records:', opts.out.resolve())
    if result['case_count']!=result['passed']:
        raise SystemExit('See individual and aggregate results for the failed cases.')
