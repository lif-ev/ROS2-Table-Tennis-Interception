#!/usr/bin/env python3
"""Course evidence figures drawn directly from recorded ROS and Gazebo data."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from check_intercept import truth
from check_robot import PLANE, point
from check_vision import rows


def plot(out):
    summary=json.loads((out/'summary.json').read_text())
    cases=summary['cases']
    valid=[c for c in cases if c.get('expected')=='valid' and c.get('mode')=='online']
    if not valid: return
    preferred=next((c for c in valid if c['case']=='valid_2' and c['online_hit']),None)
    example=preferred or next((c for c in valid if c['online_hit']),valid[0])
    example_path=out/example.get('data_dir',example['case'])
    t,p,_,_=truth(example_path)
    log=rows(example_path/'control.csv')
    samples=[e for e in log if e['kind']=='sample']
    fig,axes=plt.subplots(2,2,figsize=(12.4,8),layout='constrained')
    (arc,motion),(frame,stats)=axes
    end=(example['contact_s'] or 1.0)+.035
    keep=t<=end
    arc.plot(p[keep,0],p[keep,2],color='#234c67',label='Gazebo ball center')
    arc.vlines(0,.76,.9125,color='#515b66',lw=5,label='Physical net')
    arc.axhline(.76,color='#a4aab1',lw=1)
    arc.axvline(PLANE,color='#728ed4',ls='--',label='Virtual plane')
    for key,color in [('1','#8a4ec1'),('2','#228654')]:
        event=example.get('prediction_events',{}).get(key)
        if not event: continue
        dt=np.linspace(0,(int(event['second_ns'])-int(event['trajectory_ns']))/1e9,100)
        arc.plot(float(event['traj_x'])+float(event['traj_vx'])*dt,
                 float(event['traj_z'])+float(event['traj_vz'])*dt-4.905*dt**2,color=color,alpha=.8,label='A estimate' if key=='1' else 'B update')
    if example['contact_xyz_m']:
        x,y,z=example['contact_xyz_m']
        arc.scatter(x,z,c='#d84d32',zorder=6,label='Ball–paddle contact')
    arc.set(xlabel='World X (m)',ylabel='World Z (m)',title=f'{example["case"]} | Physical ball flight')
    arc.legend(fontsize=8)
    for axis,color,i in [('Y','#276aaf',0),('Z','#32976b',1)]:
        stamps=[int(r['sim_ns'])/1e9 for r in samples]
        motion.plot(stamps,[point(r,'pos')[i] for r in samples],color=color,label=f'Actual {axis}')
        motion.plot(stamps,[point(r,'goal')[i] for r in samples],color=color,ls='--',label=f'Target {axis}')
    for key in ('a','b'):
        e=example.get(key)
        if e: motion.axvline(int(e['sim_ns'])/1e9,color='#656d76',ls=':',lw=1)
    if example['contact_s']: motion.axvline(example['contact_s'],color='#d84d32',ls='-.',label='Physical contact')
    motion.set(xlabel='Simulation time (s)',ylabel='World coordinate (m)',title='ROS joint feedback and commanded targets')
    motion.legend(fontsize=8,ncol=2)
    images=list((example_path/'vision').glob('*_annotated.png'))
    if images:
        capture=min(images,key=lambda f:abs(int(f.name.split('_')[0])/1e9-(example['contact_s'] or .84)))
        frame.imshow(plt.imread(capture))
        frame.set_title(f'Actual Gazebo RGB camera at {int(capture.name.split("_")[0])/1e9:.3f} s')
    frame.axis('off')
    times=[c.get('tracking_error_mm',0.) or 0. for c in valid]
    stats.barh([c['case'] for c in valid],times,color=['#357965' if c['online_hit'] else '#b65c4a' for c in valid])
    stats.set(xlabel='Position tracking error at predicted ETA (mm)',title=f'{summary["normal_contact_successes"]}/{len(valid)} normal shots made actual contact')
    for ax in (arc,motion,stats): ax.grid(alpha=.19)
    fig.savefig(out/'system_evidence.png',dpi=145)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    plot(parser.parse_args().out)
