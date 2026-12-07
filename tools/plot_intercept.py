#!/usr/bin/env python3
"""Render the published trajectory models against independent Gazebo pose samples."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from check_intercept import G, truth
from check_vision import rows

COLORS = ['#8055b3', '#138154']


def model(ax, row, phase):
    origin = np.array([float(row['traj_'+axis]) for axis in 'xyz'])
    v = np.array([float(row['traj_v'+axis]) for axis in 'xyz'])
    duration = (int(row['second_ns'])-int(row['trajectory_ns']))/1e9
    dt = np.linspace(0, duration, 120)[:, None]
    path = origin + dt*v
    path[:, 2] -= .5*G*dt[:, 0]**2
    label = ('A. Before bounce', 'B. Visual correction')[phase]
    ax.plot(path[:, 0], path[:, 2], color=COLORS[phase], linewidth=1.8, label=label)
    ax.scatter(float(row['x']), float(row['z']), marker='x', s=80, color=COLORS[phase], zorder=4)


def trajectory(output, cases):
    selected = [c for c in cases if c['case'] in ('valid_2','valid_4') and c['truth_intercept']]
    if not selected:
        selected = [c for c in cases if c['truth_intercept']][:2]
    if not selected:
        return
    fig, axes = plt.subplots(2, len(selected), squeeze=False, figsize=(6.8*len(selected), 7.2), layout='constrained')
    for case, (top, bottom) in zip(selected, axes.T):
        folder = output/case.get('data_dir', case['case'])
        t, p, _, _ = truth(folder)
        valid_t = t < (case['second_s'] or case['truth_intercept']['time_s']+.12)
        top.plot(p[valid_t, 0], p[valid_t, 2], color='#222e38', linewidth=1.4, linestyle='--', label='Gazebo truth')
        point = case['truth_intercept']['point_m']
        top.axhline(.76, color='#a9b1b8', linewidth=1)
        top.vlines(0, .76, .9125, color='#536574', linewidth=4, label='Physical net')
        top.axvline(point[0], color='#829cb2', linestyle=':', linewidth=1.25, label='Intercept plane')
        events = rows(folder/'events.csv')
        for phase in range(2):
            row = next((r for r in events if int(r['phase']) == phase+1), None)
            if row:
                model(top, row, phase)
        observed = [r for r in rows(folder/'points.csv') if int(r['stamp_ns'])/1e9 < t[valid_t][-1]]
        top.scatter([float(r['x']) for r in observed], [float(r['z']) for r in observed], color='#eab45d',
                    s=9, alpha=.85, label='ROS ball centers')
        top.scatter(point[0], point[2], facecolors='none', edgecolors='#2b5671', s=120, zorder=5, label='True interception')
        top.set(title=f'{case["case"]} | X = {point[0]:.2f} m | True crossing {case["truth_intercept"]["time_s"]:.3f} s',
                xlabel='World X (m)', ylabel='World Z (m)')
        top.grid(alpha=.18)
        top.legend(loc='upper right', fontsize=8)
        frames = (folder/'vision').glob('*_annotated.png')
        image = min(frames, key=lambda f: abs(int(f.name.split('_')[0])/1e9 - case['truth_intercept']['time_s']), default=None)
        if image:
            bottom.imshow(plt.imread(image))
            time = int(image.name.split('_')[0])/1e9
            bottom.set_title(f'Gazebo RGB and actual visual detection at {time:.3f} s')
        bottom.axis('off')
    fig.savefig(output/'trajectory_rgb.png', dpi=150)
    plt.close(fig)


def diagnostics(output, cases):
    trials = [r for r in cases if r['case'].startswith('valid_') and any(r['events'])]
    if not trials:
        return
    fig, axes = plt.subplots(2, 2, figsize=(12.8, 7.7), layout='constrained')
    (error, lead), (stability, workspace) = axes
    x = np.arange(len(trials))
    for phase, label in enumerate(('A. Model-based', 'B. Visual correction')):
        events = [r['events'][phase] or {} for r in trials]
        style = dict(width=.34, label=label, color=COLORS[phase])
        offset = -.17 if phase == 0 else .17
        error.bar(x+offset, [r.get('intercept_error_mm', np.nan) for r in events], **style)
        lead.bar(x+offset, [r.get('lead_s', np.nan) for r in events], **style)
    for ax, label, title in ((error, '3D intercept error (mm)', 'Locked interception error'),
                             (lead, 'Actual lead (sim s)', 'Gazebo crossing minus ROS publish time')):
        ax.set(ylabel=label, title=title, xticks=x, xticklabels=[f'{c["case"]}\nX={c["plane_x_m"]:g}' for c in trials])
        ax.legend(fontsize=8)
    example = next((r for r in trials if r['case'] == 'valid_2'), trials[0])
    estimates = rows(output/example.get('data_dir', example['case'])/'predictions.csv')
    for phase in range(2):
        seq = [r for r in estimates if int(r['phase'])==phase+1 and r['valid']=='1']
        pts = np.array([[float(r[k]) for k in 'xyz'] for r in seq])
        if len(pts) > 1:
            stability.plot([int(r['publish_ns'])/1e9 for r in seq[1:]], np.linalg.norm(np.diff(pts, axis=0), axis=1)*1000,
                           'o-', markersize=2.6, color=COLORS[phase], label=f'Phase {"AB"[phase]}')
    stability.axhline(20, color='gray', linestyle=':', label='Stability tolerance')
    stability.set(title=f'{example["case"]} | Consecutive forecast variation', xlabel='ROS publish time (sim s)', ylabel='Change (mm)')
    stability.legend(fontsize=8)
    for case in trials:
        _, y, z = case['truth_intercept']['point_m']
        workspace.scatter(y, z, s=28, color='#28678b')
        workspace.annotate(f'{case["case"]} ({case["plane_x_m"]:g})', (y, z), xytext=(4, 4), textcoords='offset points', fontsize=7)
    workspace.margins(x=.18, y=.12)
    workspace.set(title='Actual receiving-side crossings', xlabel='World Y (m)', ylabel='World Z (m)')
    for ax in (error, lead, stability, workspace):
        ax.grid(alpha=.16)
    fig.savefig(output/'error_lead_stability.png', dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    output = parser.parse_args().output
    results = json.loads((output/'summary.json').read_text())['cases']
    trajectory(output, results)
    diagnostics(output, results)
