#!/usr/bin/env python3
"""Stage 05 only: compare aligned ROS images against known test geometry."""

import argparse
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import tempfile
import time
from types import SimpleNamespace

import cv2
import numpy as np
import yaml

from rgbd_world import ROOT, CAMERA_POSITION, CAMERA_RPY

WORLD = '/world/hw4_table_tennis'
POSITIONS = {
    'near': (-0.95, -0.58, 1.13), 'mid': (-0.53, 0.0, 1.13),
    'far': (0.68, 0.57, 1.13), 'left': (-1.15, 0.44, 1.13),
    'right': (0.48, -0.44, 1.13),
}


def stamp(msg):
    return int(msg.sec) * 1_000_000_000 + int(msg.nanosec)


def world_to_optical(point):
    _, pitch, yaw = CAMERA_RPY
    c, s = np.cos, np.sin
    physical_to_world = np.array([[c(yaw)*c(pitch), -s(yaw), c(yaw)*s(pitch)],
                                  [s(yaw)*c(pitch), c(yaw), s(yaw)*s(pitch)],
                                  [-s(pitch), 0, c(pitch)]])
    x, y, z = physical_to_world.T @ (np.array(point) - CAMERA_POSITION)
    return np.array([-y, -z, x])


def run_gz(*args):
    result = subprocess.run(['gz', *args], text=True, capture_output=True, check=True, timeout=10)
    return result.stdout


def service(name, request_type, request):
    result = run_gz('service', '-s', WORLD + name, '--reqtype', request_type,
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '2500', '--req', request)
    if 'data: true' not in result:
        raise RuntimeError(f'{name}: {result}')


def inspect(rgb, depth, intrinsics, truth=None):
    # Color threshold is a test probe for a controlled orange-on-blue scene.
    mask = cv2.inRange(cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV), (4, 130, 90), (32, 255, 255))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    x, y, w, h = cv2.boundingRect(contour)
    if w < 3 or h < 3:
        return None
    region = np.zeros((h, w), np.uint8)
    cv2.drawContours(region, [contour - (x, y)], -1, 1, cv2.FILLED)
    iy, ix = np.nonzero(region)
    u, v = ix + x, iy + y
    d = depth[v, u]
    finite = np.isfinite(d) & (d > 0.15) & (d < 8.0)
    # Report the usable fraction inside the RGB silhouette, counting background as invalid.
    central = (abs(u - (x+(w-1)/2)) <= max(1, w/5)) & (abs(v - (y+(h-1)/2)) <= max(1, h/5))
    reference = float(np.median(d[central & finite])) if np.any(central & finite) else None
    usable = finite & (np.abs(d - (reference if reference is not None else 0)) <= 0.045)
    result = {'bbox': [x, y, w, h], 'diameter_px': (w+h)/2,
              'finite_depth_ratio': float(finite.mean()), 'foreground_depth_ratio': float(usable.mean()),
              'central_depth_m': reference}
    if truth is not None:
        center = world_to_optical(truth)
        fx, fy, cx, cy = intrinsics
        rays = np.column_stack(((u-cx)/fx, (v-cy)/fy, np.ones(u.shape)))
        a = np.sum(rays*rays, axis=1)
        b = rays @ center
        c = center @ center - 0.02**2
        delta = b*b-a*c
        expected = (b-np.sqrt(np.maximum(delta, 0)))/a
        comparable = finite & (delta >= 0)
        errors = d[comparable]-expected[comparable]
        agree = comparable & (np.abs(d-expected) <= 0.015)
        expected_uv = np.array([fx*center[0]/center[2]+cx, fy*center[1]/center[2]+cy])
        observed_uv = np.array([x+(w-1)/2, y+(h-1)/2])
        result.update({'world_ball_center_m': truth, 'optical_ball_center_m': center.tolist(),
                       'projected_center_error_px': float(np.linalg.norm(observed_uv-expected_uv)),
                       'surface_agreement_ratio': float(agree.mean()),
                       'central_surface_error_mm': float(np.median((d-expected)[agree & central])*1000)
                       if np.any(agree & central) else None,
                       'surface_mae_mm': float(np.mean(np.abs(errors))*1000) if errors.size else None})
    return result


class Capture:
    def __init__(self, folder):
        self.folder = folder
        self.images = {'rgb': {}, 'depth': {}}
        self.pairs = []
        self.info = None
        self.clock = 0
        self.lines = 0

    def refresh(self):
        info_path = self.folder / 'camera_info.yaml'
        if self.info is None and info_path.exists():
            data = yaml.safe_load(info_path.read_text())
            if data and 'p' in data:
                data['header']['stamp'] = SimpleNamespace(**data['header']['stamp'])
                data['header'] = SimpleNamespace(**data['header'])
                self.info = SimpleNamespace(**data)
        clock_path = self.folder / 'clock.txt'
        if clock_path.exists():
            self.clock = int(clock_path.read_text().strip() or self.clock)
        index = self.folder / 'frames.tsv'
        if not index.exists():
            return
        lines = index.read_text().splitlines(keepends=True)
        for line in lines[self.lines:]:
            if not line.endswith('\n'):
                break
            label, raw_ts, wall, w, h, encoding, stride, bigendian, frame = line.rstrip('\n').split('\t')
            t = int(raw_ts)
            header = SimpleNamespace(stamp=SimpleNamespace(sec=t//10**9, nanosec=t%10**9), frame_id=frame)
            image = SimpleNamespace(header=header, width=int(w), height=int(h), encoding=encoding,
                                    stride=int(stride), bigendian=int(bigendian), wall=float(wall),
                                    path=self.folder / f'{label}_{t}.raw')
            self.images[label][t] = image
            if t in self.images['rgb'] and t in self.images['depth']:
                rgb = self.images['rgb'][t]
                depth = self.images['depth'][t]
                self.pairs.append((t, rgb, depth, max(rgb.wall, depth.wall)))
            self.lines += 1

    def discard_frames(self):
        self.pairs.clear()
        for stream in self.images.values():
            for image in stream.values():
                image.path.unlink(missing_ok=True)
            stream.clear()

    def spin(self, until, timeout=22):
        deadline = time.monotonic()+timeout
        while True:
            self.refresh()
            if until():
                return
            if time.monotonic() > deadline:
                raise RuntimeError(f'Capture timeout, clock={self.clock}, pairs={len(self.pairs)}, K={self.info is not None}')
            time.sleep(0.03)

    def intrinsics(self):
        k = self.info.k
        return k[0], k[4], k[2], k[5]

    def decode(self, pair):
        _, color, depth, _ = pair
        if depth.encoding != '32FC1':
            raise RuntimeError(f'Unexpected depth encoding: {depth.encoding}')
        pixels = np.fromfile(color.path, np.uint8).reshape(color.height,color.stride)
        pixels = pixels[:, :color.width*3].reshape(color.height,color.width,3)
        if color.encoding == 'rgb8':
            pixels = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
        elif color.encoding != 'bgr8':
            raise RuntimeError(f'Unexpected RGB encoding: {color.encoding}')
        distance = np.fromfile(depth.path, '>f4' if depth.bigendian else '<f4')
        return pixels, distance.reshape(depth.height,depth.stride//4)[:, :depth.width]


def snapshot(output, label, rgb, depth, probe):
    cv2.imwrite(str(output / f'{label}_rgb.png'), rgb)
    safe = np.where(np.isfinite(depth), depth, 4.5)
    depth_view = cv2.applyColorMap(np.clip((safe-0.8)*255/3.7, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    cv2.imwrite(str(output / f'{label}_depth.png'), depth_view)
    np.save(output / f'{label}_depth_m.npy', depth)
    if probe is not None:
        x, y, w, h = probe['bbox']
        pad = max(24, w*2)
        ys = slice(max(y-pad, 0), y+h+pad)
        xs = slice(max(x-pad, 0), x+w+pad)
        zoom = np.hstack([rgb[ys, xs], depth_view[ys, xs]])
        cv2.imwrite(str(output / f'{label}_detail.png'), cv2.resize(zoom, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST))


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)


def save_json(path, record):
    path.write_text(json.dumps(record, indent=2, allow_nan=False)+'\n')


def collect(mode, world, output, headless, replay):
    output.mkdir(parents=True, exist_ok=True)
    os.environ['GZ_PARTITION'] = f'hw4_rgbd_{os.getpid()}_{mode}'
    processes = []

    def launch(name, args):
        with (output / name).open('w') as log:
            process = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(process)

    scratch = tempfile.TemporaryDirectory(prefix='hw4_rgbd_')
    capture = Capture(Path(scratch.name))
    try:
        launch('gazebo.log', ['gz', 'sim', '-s', '-v', '3', *(['-r'] if mode == 'static' else []),
                              *(['--headless-rendering'] if headless else []), str(world)])
        deadline = time.monotonic()+12
        while WORLD+'/control' not in run_gz('service', '-l'):
            if time.monotonic() > deadline:
                raise RuntimeError('Gazebo world service did not start')
            time.sleep(0.15)
        launch('bridge.log', ['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge', '--ros-args',
                              '-p', f'config_file:={ROOT / "config/rgbd_bridge.yaml"}'])
        launch('receiver.log', [str(ROOT/'build/stage05_receiver/rgbd_receiver'), scratch.name])
        if mode == 'dynamic':
            launch('contact.jsonstream', ['stdbuf', '-oL', 'gz', 'topic', '-e', '--json-output', '-t', '/hw4/table_contact'])
        capture.spin(lambda: (capture.folder/'ready.txt').exists())
        time.sleep(0.8)
        if mode == 'static':
            capture.spin(lambda: capture.info is not None and capture.pairs and capture.clock > 0)
            rows = []
            for name, pos in POSITIONS.items():
                x,y,z = pos
                start = capture.clock
                service('/set_pose', 'gz.msgs.Pose', f'name: "ping_pong_ball" position: {{x: {x} y: {y} z: {z}}} orientation: {{w: 1}}')
                capture.spin(lambda: capture.pairs and capture.pairs[-1][0] >= start+400_000_000)
                selection = [p for p in capture.pairs if p[0] > start+220_000_000]
                measurements = []
                for pair in selection:
                    rgb, depth = capture.decode(pair)
                    probe = inspect(rgb, depth, capture.intrinsics(), pos)
                    if probe is not None:
                        measurements.append(probe)
                        last_sample = (rgb, depth, probe)
                row = {'name':name, 'pairs':len(selection), 'detected_pairs':len(measurements)}
                if measurements:
                    row.update(measurements[-1])
                    snapshot(output, name, *last_sample)
                rows.append(row)
                capture.discard_frames()
                print(name, row, flush=True)
            save_json(output/'static.json', rows)
        else:
            run_gz('topic', '-t', WORLD+'/wrench', '-m', 'gz.msgs.EntityWrench', '-p',
                   'entity: {name: "ping_pong_ball::ball_link" type: LINK} wrench: {force: {x: 3.24 z: 0.81}}')
            service('/control', 'gz.msgs.WorldControl', 'pause: false')
            capture.spin(lambda: capture.clock >= 750_000_000 and len(capture.pairs)>4, timeout=25)
            service('/control', 'gz.msgs.WorldControl', 'pause: true')
            time.sleep(0.35)
            capture.refresh()
            contacts = [json.loads(s) for s in (output/'contact.jsonstream').read_text().splitlines() if s.strip()]
            contact = next(c for m in contacts for c in m['contact'] if
                           'playing_surface' in c['collision1']['name'] and 'ball_collision' in c['collision2']['name'])
            contact_time = (int(contact['header']['stamp'].get('sec',0))*1_000_000_000
                            +int(contact['header']['stamp'].get('nsec',0)))
            flight = [p for p in capture.pairs if 0 < p[0] < contact_time]
            if not flight:
                raise RuntimeError('No synchronized images before first table contact')
            rows = []
            for idx, pair in enumerate(flight):
                rgb, depth = capture.decode(pair)
                probe = inspect(rgb, depth, capture.intrinsics())
                rows.append({'sim_s':pair[0]/1e9, 'received_wall_s': pair[3]-flight[0][3],
                             'valid': probe is not None and probe['foreground_depth_ratio'] >= 0.8,
                             'measurement':probe})
                if idx in {0, len(flight)//2, len(flight)-1}:
                    snapshot(output, f'flight_{idx:02d}', rgb, depth, probe)
            observed = [r['sim_s'] for r in rows if r['valid']]
            if replay:
                # Show the actual ROS image pairs after acquisition, at a readable pace.
                for row, pair in zip(rows, flight):
                    if not row['valid']:
                        continue
                    rgb, depth = capture.decode(pair)
                    safe = np.where(np.isfinite(depth), depth, 4.5)
                    color_depth = cv2.applyColorMap(np.clip((safe-0.8)*255/3.7,0,255).astype(np.uint8), cv2.COLORMAP_TURBO)
                    canvas = cv2.resize(np.hstack((rgb, color_depth)), (1200, 338))
                    cv2.putText(canvas, f'RGB | Depth    sim t={row["sim_s"]:.3f}s', (20,28),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255,255,255), 2)
                    cv2.imshow('HW4 - captured ROS RGB-D throw', canvas)
                    if cv2.waitKey(140) & 0xff in (ord('q'), 27):
                        break
                cv2.waitKey(1000)
                cv2.destroyAllWindows()
            gaps = np.diff(observed)
            stamps_path = capture.folder/'camera_info_stamps.tsv'
            info_stamps = {int(s) for s in stamps_path.read_text().splitlines() if s.strip()}
            summary = {'first_contact_s':contact_time/1e9,
                       'contact_world_m':[contact['position'][0].get(axis,0) for axis in 'xyz'],
                       'paired_before_contact':len(flight),'usable_before_contact':len(observed),
                       'rgb_before_contact':sum(0 < p < contact_time for p in capture.images['rgb']),
                       'depth_before_contact':sum(0 < p < contact_time for p in capture.images['depth']),
                       'pairs_with_matched_camera_info':sum(p[0] in info_stamps for p in flight),
                       'first_valid_s':observed[0] if observed else None, 'last_valid_s':observed[-1] if observed else None,
                       'mean_valid_sim_hz':float(1/gaps.mean()) if gaps.size else None,
                       'max_valid_gap_ms':float(gaps.max()*1000) if gaps.size else None,
                       'paired_wall_hz':(len(flight)-1)/(flight[-1][3]-flight[0][3]) if len(flight)>1 else None,
                       'frames':rows}
            save_json(output/'dynamic.json', summary)
            print({k:v for k,v in summary.items() if k!='frames'}, flush=True)
        pair = pair if mode == 'dynamic' else selection[-1]
        _, rgb_msg, depth_msg, _ = pair
        info = capture.info
        save_json(output/'camera_info.json', {'width':info.width,'height':info.height,'K':list(info.k),
                  'D':list(info.d),'R':list(info.r),'P':list(info.p),'distortion_model':info.distortion_model,
                  'info_frame':info.header.frame_id,'info_stamp_ns':stamp(info.header.stamp),
                  'rgb_frame':rgb_msg.header.frame_id,'depth_frame':depth_msg.header.frame_id,
                  'rgb_encoding':rgb_msg.encoding,'depth_encoding':depth_msg.encoding,
                  'pair_stamp_ns':pair[0],'rgb_depth_stamp_difference_ns':stamp(rgb_msg.header.stamp)-stamp(depth_msg.header.stamp),
                  'last_clock_ns':capture.clock,'camera_world_xyz_m':CAMERA_POSITION,'camera_world_rpy_rad':CAMERA_RPY})
    finally:
        for proc in reversed(processes):
            stop(proc)
        for name in ('frames.tsv', 'camera_info.yaml', 'camera_info_stamps.tsv', 'clock.txt', 'topics.txt'):
            if (capture.folder/name).exists():
                shutil.copyfile(capture.folder/name, output/name)
        scratch.cleanup()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('static','dynamic'))
    parser.add_argument('world', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--headless-rendering', action='store_true')
    parser.add_argument('--replay', action='store_true', help='show captured dynamic frames in slow motion')
    args = parser.parse_args()
    os.environ.setdefault('ROS_DOMAIN_ID','58')
    collect(args.mode, args.world.resolve(), args.output.resolve(), args.headless_rendering, args.replay)
