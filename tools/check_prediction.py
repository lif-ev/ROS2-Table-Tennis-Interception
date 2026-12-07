#!/usr/bin/env python3
"""Exercise the online predictor and score it independently against Gazebo contact."""

import argparse
from collections import Counter, defaultdict
from contextlib import ExitStack
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np

from check_vision import BUILD, PARAMS, ROOT, SCENE, WORLD, gz_stamp, rows, run_gz, save, service, stop, wait_for

PACKAGE = ROOT / 'src/hw4_ball_prediction'
EXEC = ROOT / 'install/hw4_ball_prediction/lib/hw4_ball_prediction'
REGIONS = {0: 'none', 1: 'left', 2: 'center', 3: 'right'}
ORIGINAL = (-0.85, 0.0, 1.55, 1.2, 0.0, 0.3)
CASES = {'original': ('center', ORIGINAL), 'interruption': ('center', ORIGINAL),
         'rearm': ('center', ORIGINAL),
         'outside': ('none', (-0.81, 0.91, 1.55, 1.2, 0.0, 0.3)),
         'no_ball': ('none', (-10.0, 0.0, 1.13, 0, 0, 0)),
         'stationary': ('none', (-0.6, 0.0, 1.20, 0, 0, 0))}
for expected, start_x in [('left', -1.20), ('center', -0.66), ('right', 0.28)]:
    for index, (dy, vx, vz) in enumerate([(-0.19, 1.15, 0.28), (0.0, 1.20, 0.30),
                                          (0.18, 1.25, 0.34)], 1):
        CASES[f'{expected}_{index}'] = (expected, (start_x, dy, 1.55, vx, 0.0, vz))


def make_scene(case, output):
    if case in ('original', 'interruption', 'rearm'):
        return SCENE
    x, y, z, *_ = CASES[case][1]
    tree = ET.parse(SCENE)
    ball = tree.find("world/model[@name='ping_pong_ball']")
    ball.find('pose').text = f'{x} {y} {z} 0 0 0'
    if case in ('no_ball', 'stationary'):
        ET.SubElement(ball.find('link'), 'gravity').text = 'false'
    scene = output / 'fixture.sdf'
    tree.write(scene, encoding='utf-8', xml_declaration=True)
    return scene


def run_case(case, output):
    output.mkdir()
    os.environ['GZ_PARTITION'] = f'hw4_stage07_{os.getpid()}_{case}'
    expected, setup = CASES[case]
    scene = make_scene(case, output)
    with ExitStack() as stack:
        def launch(filename, args):
            log = stack.enter_context((output / filename).open('w'))
            proc = subprocess.Popen([str(arg) for arg in args], stdout=log, stderr=subprocess.STDOUT,
                                    start_new_session=True)
            stack.callback(stop, proc)
            return proc

        launch('gazebo.log', ['gz', 'sim', '-s', '-v', '3', scene])
        wait_for(lambda: WORLD + '/control' in run_gz('service', '-l'), 'Gazebo world ready')
        launch('bridge.log', ['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge', '--ros-args', '-p',
                             f'config_file:={ROOT / "config/rgbd_bridge.yaml"}'])
        vision = [BUILD / 'ball_vision', '--ros-args', '--params-file', PARAMS]
        if case in ('original', 'left_2', 'center_2', 'right_2'):
            vision.extend(['-p', f'evidence_dir:={output / "vision"}', '-p', 'evidence_stride:=6'])
        launch('vision.log', vision)
        prediction = [EXEC / 'ball_prediction', '--ros-args', '--params-file', PACKAGE / 'config/prediction.yaml']
        if case == 'interruption':
            prediction.extend(['-r', '/hw4/ball/position:=/hw4/test/interrupted_position'])
        launch('prediction.log', prediction)
        launch('monitor.log', [EXEC / 'prediction_monitor', output, case, '--ros-args', '-p', 'use_sim_time:=true'])
        for filename, topic in [('truth_pose.jsonstream', '/model/ping_pong_ball/pose'),
                                ('contact.jsonstream', '/hw4/table_contact')]:
            launch(filename, ['stdbuf', '-oL', 'gz', 'topic', '-e', '--json-output', '-t', topic])
        wait_for(lambda: (output / 'ready.txt').exists(), 'ROS subscriptions and publishers discovered')
        time.sleep(0.7)
        vx, vy, vz = setup[3:]
        if vx or vy or vz:
            # 2.7 g, one 1 ms force impulse. Original case is stage 06's exact wrench.
            wrench = ('entity: {name: "ping_pong_ball::ball_link" type: LINK} '
                      f'wrench: {{force: {{x: {2.7*vx:g} y: {2.7*vy:g} z: {2.7*vz:g}}}}}')
            run_gz('topic', '-t', WORLD + '/wrench', '-m', 'gz.msgs.EntityWrench', '-p', wrench)
        service('/control', 'gz.msgs.WorldControl', 'pause: false')
        def clock_ns():
            clock = output / 'clock.txt'
            return int(clock.read_text()) if clock.exists() else 0

        end_ns = {'original': 1_550_000_000, 'rearm': 3_600_000_000}.get(case, 1_030_000_000)
        wait_for(lambda: clock_ns() >= end_ns, 'complete flight and post-contact observations', seconds=60)
        service('/control', 'gz.msgs.WorldControl', 'pause: true')
        if case == 'rearm':
            save(output / 'second_throw.json', {'start_ns': clock_ns()})
            service('/set_pose', 'gz.msgs.Pose',
                    'name: "ping_pong_ball" position: {x: -0.2 y: 0.0 z: 1.55} orientation: {w: 1}')
            service('/control', 'gz.msgs.WorldControl', 'pause: false')
            wait_for(lambda: clock_ns() >= end_ns + 780_000_000, 'second flight in the same process', seconds=60)
            service('/control', 'gz.msgs.WorldControl', 'pause: true')
        time.sleep(0.4)
    result = score(case, expected, output)
    save(output / 'summary.json', result)
    print(case, result['status_counts'], result.get('decision'), 'PASS' if result['passed'] else 'FAIL', flush=True)
    return result


def xyz(msg):
    return [msg.get(axis, 0.0) for axis in 'xyz']


def score(case, expected, output):
    # Gazebo data is opened only after the online processes have finished.
    from check_physics import read_messages

    contacts = (c for message in read_messages(output / 'contact.jsonstream') for c in message.get('contact', [])
                if {'ball_collision', 'playing_surface'} ==
                {c[key]['name'].split('::')[-1] for key in ('collision1', 'collision2')})
    contact = next(contacts, None)
    truth = list(read_messages(output / 'truth_pose.jsonstream'))
    assert len(truth) > 10, 'No independent Gazebo pose trace'
    truth_time = gz_stamp(contact) if contact else None
    truth_position = xyz(contact['position'][0]) if contact else None
    if contact:
        save(output / 'first_contact.json', contact)

    obs = rows(output / 'points.csv')
    pred = rows(output / 'predictions.csv')
    decisions = rows(output / 'decisions.csv')
    markers = rows(output / 'markers.csv')
    observed = {int(row['stamp_ns']) for row in obs if row['passed'] == '1'}
    valid = [row for row in pred if row['valid'] == '1']
    assert all(int(row['stamp_ns']) in observed for row in valid), 'Prediction missing matching ROS input'
    assert all(row['decision'] == '1' and row['valid'] == '1' for row in decisions)
    assert len([row for row in valid if row['decision'] == '1']) == len(decisions)
    assert all(int(row['publish_ns']) < int(row['contact_ns']) for row in valid)
    assert len({row['throw_id'] for row in decisions}) == len(decisions), 'Repeated lock for a throw'
    marker_ids = sorted({int(row['id']) for row in markers if row['action'] == '0'})

    def region(x):
        return 'left' if x < -1.37/3 else 'right' if x > 1.37/3 else 'center'

    def measure(row):
        p = [float(row[axis]) for axis in 'xyz']
        return {'image_s': int(row['stamp_ns']) / 1e9, 'publish_s': int(row['publish_ns']) / 1e9,
                'receive_s': int(row['receive_ns']) / 1e9, 'predicted_contact_s': int(row['contact_ns']) / 1e9,
                'landing_m': p, 'region': REGIONS[int(row['region'])], 'samples': int(row['samples']),
                'rmse_mm': 1000 * float(row['rmse_m']), 'stable_count': int(row['stable_count']),
                'horizontal_error_mm': math.dist(p[:2], truth_position[:2]) * 1000 if contact else None,
                'contact_time_error_ms': (int(row['contact_ns']) - truth_time) / 1e6 if contact else None,
                'lead_s': (truth_time - int(row['publish_ns'])) / 1e9 if contact else None}

    if case == 'rearm':
        second_start = json.loads((output / 'second_throw.json').read_text())['start_ns']
        launches = [row for row in pred if row['status'] == 'rearmed' and
                    truth_time is not None and truth_time < int(row['publish_ns']) < second_start]
        second = next((c for c in contacts if gz_stamp(c) > second_start), None)
        times = [int(row['publish_ns']) for row in decisions]
        passed = bool(contact and second and launches and len(times) == 2 and
                      times[0] < truth_time < second_start < times[1] < gz_stamp(second) and
                      all(REGIONS[int(row['region'])] == 'center' for row in decisions) and
                      region(xyz(second['position'][0])[0]) == 'center')
        return {'case': case, 'passed': passed, 'truth_contact_s': truth_time / 1e9 if contact else None,
                'status_counts': dict(Counter(row['status'] for row in pred)), 'decision_count': len(decisions),
                'decision_publish_s': [t / 1e9 for t in times],
                'throw_ids': [int(row['throw_id']) for row in decisions],
                'second_truth_contact_s': gz_stamp(second) / 1e9 if second else None,
                'second_truth_landing_m': xyz(second['position'][0]) if second else None,
                'rearmed_publish_s': [int(row['publish_ns']) / 1e9 for row in launches]}

    result = {'case': case, 'fixture_region': expected, 'truth_region': region(truth_position[0]) if contact else 'none',
              'truth_contact_s': truth_time / 1e9 if contact else None, 'truth_landing_m': truth_position,
              'vision_points': len(obs), 'held_back': len(obs) - len(observed),
              'pre_contact_passed_points': sum(s < truth_time for s in observed) if contact else None,
              'decision_count': len(decisions), 'marker_add_ids': marker_ids,
              'status_counts': dict(Counter(row['status'] for row in pred)),
              'first_valid': measure(valid[0]) if valid else None,
              'decision': measure(decisions[0]) if decisions else None}
    if contact:
        comparisons = [measure(row) for row in valid if int(row['publish_ns']) < truth_time]
        with (output / 'prediction_errors.csv').open('w', newline='') as stream:
            fields = ['samples', 'image_s', 'publish_s', 'landing_m', 'region', 'predicted_contact_s',
                      'horizontal_error_mm', 'contact_time_error_ms', 'lead_s', 'rmse_mm', 'stable_count', 'receive_s']
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(comparisons)
        result['passed'] = (result['truth_region'] == expected and len(decisions) == 1 and
                            result['decision']['region'] == expected and result['decision']['lead_s'] > 0 and
                            len(comparisons) == len(valid) and marker_ids == [0, 1, 2])
        if case == 'interruption':
            result['passed'] &= (result['held_back'] > 0 and 'observation_gap' in result['status_counts'] and
                                 result['first_valid']['image_s'] > 0.225 and
                                 result['first_valid']['samples'] >= 5)
    else:
        result['passed'] = not decisions and not valid and expected == 'none'
        if case == 'outside':
            for first, second in zip(truth, truth[1:]):
                a, b = xyz(first['position']), xyz(second['position'])
                if a[2] >= 0.78 > b[2]:
                    alpha = (a[2] - 0.78) / (a[2] - b[2])
                    result['truth_plane_crossing_m'] = [a[i] + alpha * (b[i] - a[i]) for i in range(2)] + [0.78]
                    break
            crossing = result.get('truth_plane_crossing_m')
            result['passed'] &= bool(crossing and (abs(crossing[0]) > 1.37 or abs(crossing[1]) > 0.7625)
                                     and 'outside_table' in result['status_counts'])
        elif case == 'stationary':
            result['passed'] &= 'stationary' in result['status_counts'] and len(obs) > 5
        else:
            result['passed'] &= not obs and 'no_observation' in result['status_counts']
    return result


def aggregate(output, results):
    normal = [r for r in results if CASES[r['case']][0] != 'none' and r['case'] not in ('interruption', 'rearm')]
    locks = [r['decision'] for r in normal if r['decision']]
    stats = {'all_passed': all(r['passed'] for r in results), 'cases': results,
             'on_table_normal_trials': len(normal), 'normal_correct_regions': sum(
                 bool(r['decision'] and r['decision']['region'] == r['truth_region']) for r in normal)}
    if locks:
        stats.update(mean_horizontal_error_mm=float(np.mean([r['horizontal_error_mm'] for r in locks])),
                     max_horizontal_error_mm=max(r['horizontal_error_mm'] for r in locks),
                     mean_abs_contact_error_ms=float(np.mean([abs(r['contact_time_error_ms']) for r in locks])),
                     min_lead_s=min(r['lead_s'] for r in locks), mean_lead_s=float(np.mean([r['lead_s'] for r in locks])))
    by_n = defaultdict(list)
    for trial in normal:
        path = output / trial['case'] / 'prediction_errors.csv'
        for row in rows(path) if path.exists() else ():
            by_n[int(row['samples'])].append(float(row['horizontal_error_mm']))
    stats['by_sample_count'] = [{'samples': n, 'predictions': len(errors), 'mean_mm': float(np.mean(errors)),
                                 'max_mm': max(errors)} for n, errors in sorted(by_n.items())]
    save(output / 'summary.json', stats)
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('cases', nargs='*', choices=None, help='default: all cases')
    args = parser.parse_args()
    cases = args.cases or CASES
    if set(cases) - CASES.keys():
        parser.error('unknown case; choose from ' + ', '.join(CASES))
    output = args.output.resolve()
    output.mkdir(parents=True)
    results = [run_case(case, output / case) for case in cases]
    stats = aggregate(output, results)
    if not stats['all_passed']:
        raise SystemExit('One or more validation cases failed; see summary.json.')


if __name__ == '__main__':
    main()
