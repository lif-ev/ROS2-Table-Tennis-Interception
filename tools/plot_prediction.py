#!/usr/bin/env python3
"""Plot the recorded ROS outputs and independent Gazebo contact measurements."""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def read_csv(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def plot(output):
    data = json.loads((output / 'summary.json').read_text())
    cases = {c['case']: c for c in data['cases']}
    selected = [c for c in ('left_2', 'center_2', 'right_2') if c in cases and cases[c]['decision']]
    selected = selected or [c for c in cases if cases[c].get('decision')][:3]
    if not selected:
        return
    fig, axes = plt.subplots(2, len(selected), figsize=(5.6*len(selected), 7.3), squeeze=False,
                             layout='constrained')
    for top, bottom, name in zip(*axes, selected):
        trial = cases[name]
        folder = output / name
        decision = next(r for r in read_csv(folder / 'decisions.csv') if r['decision'] == '1')
        landed = trial['decision']
        contact = trial['truth_landing_m']
        stamp = decision['stamp_ns']
        markers = [r for r in read_csv(folder / 'markers.csv') if r['stamp_ns'] == stamp and r['action'] == '0']
        obs = [r for r in markers if r['id'] == '0']
        arc = [r for r in markers if r['id'] == '1']
        top.scatter([float(r['x']) for r in obs], [float(r['z']) for r in obs], color='#ed8a23',
                    label='ROS observations at decision', zorder=3)
        top.plot([float(r['x']) for r in arc], [float(r['z']) for r in arc], color='#007ba7',
                 label='Predicted ball-center arc')
        top.axhline(.76, color='#8b99a6', linewidth=1, label='Table Z=0.76 m')
        top.scatter(landed['landing_m'][0], .76, s=45, marker='x', color='#007ba7', label='Predicted landing')
        if contact:
            top.scatter(contact[0], contact[2], s=110, marker='o', facecolors='none', edgecolors='#238446',
                        label='Gazebo first contact')
        top.set(title=f'{name} | lock {landed["publish_s"]:.3f} s | lead {landed["lead_s"]:.3f} s',
                xlabel='World X (m)', ylabel='World Z (m)')
        top.grid(alpha=.22)
        if name == selected[0]:
            top.legend(loc='upper right', fontsize=8)
        evidence = sorted((folder / 'vision').glob('*_annotated.png'))
        early = [p for p in evidence if int(p.name.split('_')[0]) < trial['truth_contact_s'] * 1e9]
        if early:
            png = min(early, key=lambda p: abs(int(p.name.split('_')[0]) - int(stamp)))
            bottom.imshow(plt.imread(png))
            bottom.set_title(f'Gazebo RGB with live vision overlay | t = {int(png.name.split("_")[0])/1e9:.3f} s')
        bottom.axis('off')
    fig.savefig(output / 'trajectory_and_rgb.png', dpi=145)
    plt.close(fig)

    bench = data['by_sample_count']
    if not bench:
        return
    fig, (left, right) = plt.subplots(1, 2, figsize=(11, 4.6), layout='constrained')
    left.plot([r['samples'] for r in bench], [r['mean_mm'] for r in bench], 'o-', label='Mean')
    left.plot([r['samples'] for r in bench], [r['max_mm'] for r in bench], '.--', label='Max')
    left.set(xlabel='Observations in fit window', ylabel='Horizontal error (mm)',
             title='Online predictions published before contact')
    left.legend()
    for name in selected:
        errors = read_csv(output / name / 'prediction_errors.csv')
        landings = [json.loads(row['landing_m'])[:2] for row in errors]
        delta = [math.dist(a, b)*1000 for a, b in zip(landings, landings[1:])]
        right.plot([float(r['image_s']) for r in errors[1:]], delta, '.-', label=name)
    right.axhline(20, color='gray', linestyle=':', label='Stability threshold')
    right.set(xlabel='Image acquisition time (sim s)', ylabel='Change in predicted landing (mm)',
              title='Landing stability across consecutive estimates')
    right.legend()
    for ax in (left, right):
        ax.grid(alpha=.25)
    fig.savefig(output / 'error_and_stability.png', dpi=145)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    plot(parser.parse_args().output)
