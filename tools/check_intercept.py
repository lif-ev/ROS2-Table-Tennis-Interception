#!/usr/bin/env python3
"""Run the original RGB-D/vision pipeline and score interception independently."""

import argparse
from collections import Counter
from contextlib import ExitStack
import csv
from dataclasses import dataclass
import os
from pathlib import Path
import subprocess
import time

import numpy as np

from check_physics import read_messages
from check_vision import BUILD, PARAMS, ROOT, WORLD, gz_stamp, rows, run_gz, save, service, stop, wait_for
from intercept_world import write_world

G = 9.81
TOUCH = .78
EXEC = ROOT / 'install/hw4_ball_intercept/lib/hw4_ball_intercept'
CONFIG = ROOT / 'src/hw4_ball_intercept/config/intercept.yaml'


@dataclass(frozen=True)
class Trial:
    start: tuple
    velocity: tuple
    plane: float = 1.
    expected: str = 'valid'


CALIBRATION = {
    'cal_1': Trial((-1.20, -.22, 1.40), (2.44, .35, .30)),
    'cal_2': Trial((-1.28, .12, 1.34), (2.10, -.28, .28)),
    'cal_3': Trial((-1.29, .31, 1.49), (2.62, -.42, .25)),
}

MEDIUM = ((-1.33, .12, 1.45), (2.58, -.34, .32))
TRIALS = {
    'valid_1': Trial((-1.22, -.18, 1.40), (2.35, .32, .30), .50),
    'valid_2': Trial(*MEDIUM, .80),
    'valid_3': Trial((-1.50, -.42, 1.54), (2.78, .48, .23), 1.00),
    'valid_4': Trial((-1.37, -.17, 1.49), (2.55, .45, .27), 1.00),
    'valid_5': Trial((-1.34, .45, 1.30), (2.35, -.22, .44), .60),
    'valid_6': Trial((-1.25, .18, 1.58), (2.27, .38, .20), .70),
    'plane_near': Trial(*MEDIUM, .45),
    'plane_far': Trial(*MEDIUM, 1.05),
    'no_clear': Trial((-1.16, .03, 1.39), (.65, 0., .24), .60, 'no_clear'),
    'net_hit': Trial((-1.05, 0., 1.40), (2.45, 0., .30), .60, 'net_hit'),
    'unreachable_plane': Trial(*MEDIUM, 1.30, 'unreachable_plane'),
    'early_table': Trial((-1.02, .14, 1.34), (1.85, -.12, .25), .72, 'early_table'),
    'outside': Trial((-1.14, .99, 1.40), (2.3, 0., .30), .60, 'outside'),
    'interruption': Trial(*MEDIUM, .80, 'interruption'),
    'stationary': Trial((-.7, .10, 1.18), (0., 0., 0.), .80, 'stationary'),
    'no_ball': Trial((-10., 0., 1.18), (0., 0., 0.), .80, 'no_ball'),
}


def run_case(name, trial, output, calibration=False, original_friction=False, demo=False):
    output.mkdir()
    os.environ['GZ_PARTITION'] = f'hw4_intercept_{os.getpid()}_{name}'
    scene = output / 'world.sdf'
    write_world(scene, trial.start, stationary=trial.expected in ('stationary', 'no_ball'),
                original_friction=original_friction)
    with ExitStack() as stack:
        def launch(filename, *args):
            log = stack.enter_context((output / filename).open('w'))
            proc = subprocess.Popen([str(x) for x in args], stdout=log, stderr=subprocess.STDOUT,
                                    start_new_session=True)
            stack.callback(stop, proc)
            return proc

        launch('gazebo.log', 'gz', 'sim', '-s', '-v', '3', scene)
        wait_for(lambda: WORLD+'/control' in run_gz('service', '-l'), 'Gazebo world available')
        if demo:
            launch('gazebo_gui.log', 'gz', 'sim', '-g', '--gui-config', ROOT/'worlds/view.config', '-v', '3')
        for filename, topic in (('pose', '/model/ping_pong_ball/pose'), ('table', '/hw4/table_contact'),
                                ('net', '/hw4/net_contact')):
            launch(filename+'.jsonstream', 'stdbuf', '-oL', 'gz', 'topic', '-e', '--json-output', '-t', topic)
        if not calibration:
            launch('bridge.log', '/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge', '--ros-args', '-p',
                   f'config_file:={ROOT / "config/rgbd_bridge.yaml"}')
            vision = [BUILD/'ball_vision', '--ros-args', '--params-file', PARAMS]
            if name.removesuffix('_retry') in ('valid_2', 'valid_4', 'net_hit'):
                vision += ['-p', f'evidence_dir:={output / "vision"}', '-p', 'evidence_stride:=5']
            launch('vision.log', *vision)
            predictor = [EXEC/'ball_intercept', '--ros-args', '--params-file', CONFIG, '-p', f'plane_x_m:={trial.plane}']
            if trial.expected == 'interruption':
                predictor += ['-r', '/hw4/ball/position:=/hw4/test/intercept_interrupted']
            launch('intercept.log', *predictor)
            launch('monitor.log', EXEC/'intercept_monitor', output, trial.expected, '--ros-args', '-p', 'use_sim_time:=true')
            if demo:
                launch('rviz.log', '/opt/ros/jazzy/lib/rviz2/rviz2', '-d', ROOT/'config/intercept.rviz',
                       '--ros-args', '-p', 'use_sim_time:=true')
            wait_for(lambda: (output/'ready.txt').exists(), 'ROS graph discovery')
        time.sleep(2.0 if demo else .7)
        vx, vy, vz = trial.velocity
        if any(trial.velocity):
            run_gz('topic', '-t', WORLD+'/wrench', '-m', 'gz.msgs.EntityWrench', '-p',
                   ('entity: {name: "ping_pong_ball::ball_link" type: LINK} '
                    f'wrench: {{force: {{x: {vx*2.7:g} y: {vy*2.7:g} z: {vz*2.7:g}}}}}'))
            time.sleep(.12)
        if demo:
            checkpoints = (([34]*8, 'Before the first bounce (0.272 s). Inspect model-based prediction.'),
                           ([34]*11, 'After bounce and net exit (0.646 s). Compare visual correction.'),
                           ([34]*5+[10], 'Near the interception plane (0.826 s). Inspect the ball.'),
                           ([34]*8, 'After the second bounce (1.098 s).'))
            for index, (segments, label) in enumerate(checkpoints):
                for steps in segments:
                    service('/control', 'gz.msgs.WorldControl', f'pause: true multi_step: {steps}')
                    time.sleep(.14)
                if index == 0:
                    with (output/'topics.txt').open('w') as graph:
                        subprocess.run(['ros2', 'topic', 'list', '--no-daemon', '--spin-time', '1', '-t'],
                                       stdout=graph, stderr=subprocess.STDOUT, timeout=12, check=True)
                input(label + ' Press Enter to continue. ')
        elif calibration:
            service('/control', 'gz.msgs.WorldControl', 'pause: true multi_step: 1250')
            wait_for(lambda: (output/'pose.jsonstream').read_text().count('\n') >= 240, 'complete calibration pose trace')
        else:
            service('/control', 'gz.msgs.WorldControl', 'pause: false')
            def complete():
                clock = output/'clock.txt'
                return clock.exists() and int(clock.read_text()) >= 1_250_000_000
            wait_for(complete, 'recorded full flight', seconds=60)
            service('/control', 'gz.msgs.WorldControl', 'pause: true')
        time.sleep(.4)


def xyz(p):
    return np.array([p.get(axis, 0.) for axis in 'xyz'])


def events(path, other):
    contacts = [c for msg in read_messages(path) for c in msg.get('contact', [])
                if {c[k]['name'].split('::')[-1] for k in ('collision1', 'collision2')} == {'ball_collision', other}]
    episodes = []
    last = -1.
    for c in contacts:
        t = gz_stamp(c)/1e9
        if t-last > .035:
            episodes.append((t, xyz(c['position'][0])))
        last = t
    return episodes


def truth(output):
    poses = list(read_messages(output/'pose.jsonstream'))
    assert len(poses) >= 50, 'Missing independent Gazebo pose trace'
    return (np.array([gz_stamp(p)/1e9 for p in poses]), np.array([xyz(p['position']) for p in poses]),
            events(output/'table.jsonstream', 'playing_surface'), events(output/'net.jsonstream', 'net_collision'))


def fit_truth(t, p, t0, side):
    # Separate windows avoid the contact impulse and extrapolate to the time of impact.
    dt = t-t0
    keep = (dt*side >= .015) & (dt*side <= .085)
    assert np.count_nonzero(keep) >= 7
    observed = p[keep].copy()
    observed[:, 2] += .5*G*dt[keep]**2
    model = np.linalg.lstsq(np.column_stack([np.ones(keep.sum()), dt[keep]]), observed, rcond=None)[0]
    return model[0], model[1]


def verify_launch(t, p, trial):
    if not any(trial.velocity):
        return True, None
    initial = fit_truth(t, p, 0, 1)[1]
    return bool(np.linalg.norm(initial-np.array(trial.velocity)) < .035), initial.tolist()


def calibrate(output, original_friction=False):
    summary = []
    for name, trial in CALIBRATION.items():
        folder = output/name
        run_case(name, trial, folder, calibration=True, original_friction=original_friction)
        t, p, table, _ = truth(folder)
        arrived, initial = verify_launch(t, p, trial)
        if not arrived:
            raise RuntimeError(f'Calibration wrench was not delivered: {name}, measured {initial}')
        first = table[0][0]
        before = fit_truth(t, p, first, -1)[1]
        after = fit_truth(t, p, first, 1)[1]
        record = {'case': name, 'contact_s': first, 'before_m_s': before.tolist(), 'after_m_s': after.tolist(),
                  'effective_e': -after[2]/before[2],
                  'horizontal_scale': float(np.linalg.norm(after[:2])/np.linalg.norm(before[:2]))}
        save(folder/'summary.json', record)
        summary.append(record)
        print(record, flush=True)
    save(output/'summary.json', {'calibration': summary, 'median_e': float(np.median([r['effective_e'] for r in summary])),
                                'median_horizontal_scale': float(np.median([r['horizontal_scale'] for r in summary]))})


def crossing(t, p, axis, value, since, until, increasing):
    for i, (a, b) in enumerate(zip(p[:-1, axis], p[1:, axis])):
        crossed = a <= value < b if increasing else a >= value > b
        if crossed:
            fraction = (value-a)/(b-a)
            when = t[i] + fraction*(t[i+1]-t[i])
            if since < when < until:
                return when, p[i] + fraction*(p[i+1]-p[i]), (p[i+1]-p[i])/(t[i+1]-t[i])
    return None


def score(name, trial, output):
    t, p, contacts, net_hits = truth(output)
    launched, initial = verify_launch(t, p, trial)
    first = contacts[0] if contacts else None
    second = contacts[1] if len(contacts) > 1 else None
    first_s = first[0] if first else 0
    ground = crossing(t, p, 2, TOUCH, first_s+.04, 2., False) if first else None
    end = min(second[0] if second else 2., ground[0] if ground else 2.)
    hit = next((k for k in net_hits if first_s <= k[0] < end), None)
    if hit:
        end = hit[0]
    edges = [crossing(t, p, 0, x, first_s, end, True) for x in (-.0265, 0., .0265)]
    clear = bool(first and first[1][0] < 0 and not hit and all(k is not None for k in edges) and
                 max(abs(k[1][1]) for k in edges) + .02 <= .915 and
                 min(k[1][2] for k in edges) - .02 > .9125)
    actual = crossing(t, p, 0, trial.plane, first_s, end, True) if clear else None
    if actual and (abs(actual[1][1]) > .7625 or not .78 < actual[1][2] <= 2.3):
        actual = None
    obs, pred, events_csv, markers = [rows(output/f'{key}.csv') for key in ('points', 'predictions', 'events', 'markers')]
    valid = [r for r in pred if r['valid'] == '1']
    phases = [[r for r in valid if int(r['phase']) == phase] for phase in (1, 2)]
    locked = [[r for r in events_csv if int(r['phase']) == phase] for phase in (1, 2)]
    statuses = dict(Counter(r['status'] for r in pred))
    net_estimates = [r['net_clear'] == '1' for r in pred if r['phase'] == '1' and r['has_second'] == '1']
    used = {int(r['stamp_ns']) for r in obs if r['passed'] == '1'}
    marker_ids = sorted({int(r['id']) for r in markers if r['action'] == '0'})

    def sec(row, key):
        return int(row[key+'_ns'])/1e9

    def vec(row, x, y, z):
        return np.array([float(row[k]) for k in (x, y, z)])

    before = fit_truth(t, p, first_s, -1)[1] if first else None
    after_mask = (t-first_s >= .015) & (t-first_s <= .085) & (t < end)
    after = fit_truth(t, p, first_s, 1)[1] if first and not hit and after_mask.sum() >= 7 else None

    def measure(row):
        anchor = sec(row, 'trajectory')
        model_p = vec(row, 'traj_x', 'traj_y', 'traj_z')
        model_v = vec(row, 'traj_vx', 'traj_vy', 'traj_vz')
        when = sec(row, 'intercept')
        published = sec(row, 'publish')
        q = vec(row, 'x', 'y', 'z')
        qv = vec(row, 'vx', 'vy', 'vz')
        mask = (t > max(first_s+.025, published, anchor)) & (t < min(end, when))
        dt = (t[mask]-anchor)[:, None]
        estimate = model_p+dt*model_v
        estimate[:, 2] -= .5*G*dt[:, 0]**2
        diff = np.linalg.norm(estimate-p[mask], axis=1)
        incoming = vec(row, 'vin_x', 'vin_y', 'vin_z')
        at_first = model_v + np.array([0., 0., -G*(first_s-anchor)])
        out = {'image_s': sec(row, 'stamp'), 'pub_s': published, 'time_s': when,
               'point_m': q.tolist(), 'velocity_m_s': qv.tolist(), 'samples': int(row['samples']),
               'fit_rmse_mm': float(row['rmse_m'])*1000, 'phase': int(row['phase']),
               'event': row['event'] == '1', 'net_observed': row['net_observed'] == '1',
               'trajectory_rmse_mm': float(np.sqrt(np.mean(diff**2))*1000) if diff.size else None,
               'first_xy_error_mm': float(np.linalg.norm(vec(row,'first_x','first_y','first_z')[:2]-first[1][:2])*1000) if first else None,
               'first_time_error_ms': (sec(row, 'first')-first_s)*1000 if first else None,
               'incoming_velocity_error_m_s': float(np.linalg.norm(incoming-before)) if before is not None else None,
               'rebound_velocity_error_m_s': float(np.linalg.norm(at_first-after)) if after is not None else None,
               'second_predicted_on_table': row['second_on_table'] == '1',
               'second_xy_error_mm': None, 'second_time_error_ms': None,
               'intercept_error_mm': None, 'intercept_time_error_ms': None, 'lead_s': None}
        if second:
            out.update(second_xy_error_mm=float(np.linalg.norm(vec(row,'second_x','second_y','second_z')[:2]-second[1][:2])*1000),
                       second_time_error_ms=(sec(row, 'second')-second[0])*1000)
        if actual:
            out.update(intercept_error_mm=float(np.linalg.norm(q-actual[1])*1000),
                       intercept_time_error_ms=(when-actual[0])*1000, lead_s=actual[0]-published)
        return out

    metrics = [measure(r) for r in valid]
    if metrics:
        with (output/'metrics.csv').open('w', newline='') as stream:
            csv_writer = csv.DictWriter(stream, fieldnames=list(metrics[0]))
            csv_writer.writeheader()
            csv_writer.writerows(metrics)
    times = np.array(sorted(used))/1e9
    points_pre = int(np.count_nonzero(times < first_s))
    points_post = int(np.count_nonzero((times > first_s+.025) & (times < (actual[0] if actual else end))))
    result = {'case': name, 'plane_x_m': trial.plane, 'expected': trial.expected, 'first_s': first_s,
              'measured_launch_velocity_m_s': initial, 'pre_net_fit_count': len(net_estimates),
              'pre_net_estimates_correct': sum(flag == clear for flag in net_estimates),
              'first_contact_m': first[1].tolist() if first else None, 'second_s': second[0] if second else None,
              'second_contact_m': second[1].tolist() if second else None,
              'net_actually_clear': clear, 'net_hit_s': hit[0] if hit else None,
              'net_center_m': edges[1][1].tolist() if edges[1] else None, 'statuses': statuses,
              'vision_pre_points': points_pre, 'vision_post_points': points_post, 'vision_observed': len(obs),
              'vision_relay_held': sum(r['passed'] == '0' for r in obs),
              'truth_incoming_m_s': before.tolist() if before is not None else None,
              'truth_rebound_m_s': after.tolist() if after is not None else None,
              'truth_intercept': {'time_s': actual[0], 'point_m': actual[1].tolist(), 'velocity_m_s': actual[2].tolist()} if actual else None,
              'marker_add_ids': marker_ids, 'valid_counts': [len(a) for a in phases],
              'valid_first': [measure(a[0]) if a else None for a in phases],
              'events': [measure(a[0]) if a else None for a in locked]}
    checks = {
        'fixture_launch': launched,
        'causal': all(int(r['stamp_ns']) in used and sec(r,'stamp') <= sec(r,'publish') < sec(r,'intercept') for r in valid),
        'before_first': all(sec(r,'publish') < first_s for r in phases[0]),
        'post_confirmed': all(r['net_observed'] == '1' for r in phases[1]),
        'unique_events': all(len(a) <= 1 for a in locked) and len({a['throw_id'] for a in valid}) <= 1,
        'truth_setup': ((bool(actual) if trial.expected in ('valid', 'interruption') else not actual) and
                        (trial.expected != 'net_hit' or bool(hit)) and
                        (trial.expected not in ('early_table','unreachable_plane') or bool(second and clear)) and
                        (trial.expected != 'outside' or not first)),
        'valid_output': (bool(all(phases) and all(locked) and marker_ids == list(range(9))) if actual else not valid and not events_csv),
    }
    if first and launched:
        checks['net_judgment'] = bool(net_estimates and net_estimates[-1] == clear)
    if actual:
        checks['useful_lead'] = all(sec(r,'publish') < actual[0] for r in events_csv)
    if trial.expected == 'interruption':
        checks['gap_detected'] = result['vision_relay_held'] >= 5 and 'observation_gap' in statuses
    if trial.expected == 'no_ball':
        checks['no_observations'] = not obs
    if trial.expected == 'stationary':
        checks['static_observed'] = len(obs) > 5
    result.update(checks=checks, passed=all(checks.values()))
    return result


def validate(output, cases):
    results = []
    for name in cases:
        case = output/name
        run_case(name, TRIALS[name], case)
        outcome = score(name, TRIALS[name], case)
        save(case/'summary.json', outcome)
        if not outcome['checks']['fixture_launch']:
            print(name, 'launch fixture failed; preserved in', case, flush=True)
            retry = output/(name+'_retry')
            run_case(name+'_retry', TRIALS[name], retry)
            repeat = score(name, TRIALS[name], retry)
            repeat.update(data_dir=retry.name, fixture_failure_dir=case.name)
            save(retry/'summary.json', repeat)
            outcome = repeat
        results.append(outcome)
        print(name, outcome['valid_counts'], [event and (round(event['intercept_error_mm'], 2), round(event['lead_s'], 3))
                                              if outcome['truth_intercept'] else None for event in outcome['events']],
              'PASS' if outcome['passed'] else outcome['checks'], flush=True)
    normal = [r for r in results if r['case'].startswith('valid_')]
    metrics = ['intercept_error_mm', 'intercept_time_error_ms', 'lead_s', 'first_xy_error_mm', 'first_time_error_ms',
               'second_xy_error_mm', 'second_time_error_ms', 'trajectory_rmse_mm', 'rebound_velocity_error_m_s']
    def combine(values):
        return {key: {'n': len(a), 'mean_abs': float(np.mean(np.abs(a))), 'min': min(a), 'max': max(a)}
                for key in metrics if (a := [r[key] for r in values if r and r[key] is not None])}
    comparison = {choice: [combine([r[choice][phase] for r in normal]) for phase in (0, 1)]
                  for choice in ('valid_first','events')}
    save(output/'summary.json', {'passed': sum(r['passed'] for r in results), 'total': len(results),
                                'normal_comparison': comparison, 'cases': results})
    if any(not r['passed'] for r in results):
        raise SystemExit('One or more validation cases failed; see summary.json')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('cases', nargs='*', help='optional validation case names')
    parser.add_argument('--validate', action='store_true')
    parser.add_argument('--demo', action='store_true', help='show the valid_2 flight in Gazebo and RViz')
    parser.add_argument('--original-friction', action='store_true')
    args = parser.parse_args()
    args.output = args.output.resolve()
    args.output.mkdir(parents=True)
    if args.demo:
        folder = args.output/'valid_2'
        run_case('valid_2', TRIALS['valid_2'], folder, demo=True)
        outcome = score('valid_2', TRIALS['valid_2'], folder)
        save(folder/'summary.json', outcome)
        print('Demo log:', folder, 'checks:', outcome['checks'])
    elif args.validate:
        validate(args.output, args.cases or TRIALS)
    else:
        calibrate(args.output, args.original_friction)
