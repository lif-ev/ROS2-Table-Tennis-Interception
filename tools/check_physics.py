#!/usr/bin/env python3
"""Run a fresh paused Harmonic world for each trial and save Gazebo evidence."""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time


ROOT = Path(__file__).resolve().parents[1]
WORLD = "/world/hw4_table_tennis"
TOPICS = {"pose": "/model/ping_pong_ball/pose", "contact": "/hw4/table_contact"}


def run_gz(arguments, env):
    return subprocess.run(["gz", *arguments], env=env, text=True, capture_output=True,
                          check=True, timeout=8).stdout


def control(request, env):
    reply = run_gz(["service", "-s", WORLD + "/control", "--reqtype", "gz.msgs.WorldControl",
                    "--reptype", "gz.msgs.Boolean", "--timeout", "2000", "--req", request], env)
    if "data: true" not in reply:
        raise RuntimeError(f"Gazebo refused world control: {reply.strip()}")


def wait_until(check, description, timeout=12):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if check():
            return
        time.sleep(0.1)
    raise RuntimeError(f"Timed out waiting for {description}")


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)


def read_messages(path):
    data = path.read_text()
    decoder = json.JSONDecoder()
    while data.strip():
        data = data.lstrip()
        message, length = decoder.raw_decode(data)
        yield message
        data = data[length:]


def trial(case, output):
    output.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, GZ_PARTITION=f"hw4_physics_{os.getpid()}_{case}")
    processes = []
    try:
        with (output / "server.log").open("w") as log:
            server = subprocess.Popen(["gz", "sim", "-s", "-v", "3", str(ROOT / "worlds/table_tennis.sdf")],
                                      env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(server)
        wait_until(lambda: WORLD + "/control" in run_gz(["service", "-l"], env), "world control")
        # Start subscribers before stepping so that the first contact is recorded.
        for name, topic in TOPICS.items():
            with (output / f"{name}.jsonstream").open("w") as stream:
                proc = subprocess.Popen(["stdbuf", "-oL", "gz", "topic", "-e", "--json-output", "-t", topic],
                                        env=env, stdout=stream, start_new_session=True)
            processes.append(proc)
        time.sleep(0.7)
        if case == "lob":
            # F = m * delta_v / dt; a single 1 ms step targets vx=1.2, vz=0.3 m/s.
            wrench = ('entity: {name: "ping_pong_ball::ball_link" type: LINK} '
                      'wrench: {force: {x: 3.24 z: 0.81}}')
            run_gz(["topic", "-t", WORLD + "/wrench", "-m", "gz.msgs.EntityWrench", "-p", wrench], env)
        control("pause: true multi_step: 750", env)
        wait_until(lambda: (output / "contact.jsonstream").stat().st_size > 0, "table contact")
        # Allow the full 750-step pose trace to arrive before stopping listeners.
        def trace_finished():
            try:
                return any(sim_time(pose) >= 0.745 for pose in read_messages(output / "pose.jsonstream"))
            except (json.JSONDecodeError, KeyError):
                return False

        wait_until(trace_finished, "complete pose trace")
    finally:
        for process in reversed(processes):
            stop(process)


def sim_time(msg):
    stamp = msg["header"]["stamp"]
    return int(stamp.get("sec", 0)) + int(stamp.get("nsec", 0)) * 1e-9


def summarize(case, output):
    poses = list(read_messages(output / "pose.jsonstream"))
    first_collision = None
    for message in read_messages(output / "contact.jsonstream"):
        for collision in message.get("contact", []):
            names = {collision[key]["name"] for key in ("collision1", "collision2")}
            if names == {"table_tennis_table::tabletop::playing_surface",
                         "ping_pong_ball::ball_link::ball_collision"}:
                first_collision = collision
                break
        if first_collision is not None:
            break
    if first_collision is None:
        raise RuntimeError(f"{case}: No ball-table contact pair in the recorded trace")

    first_time = sim_time(first_collision)
    point = first_collision["position"][0]
    x, y, z = (point.get(axis, 0.0) for axis in "xyz")
    early, later = poses[0], poses[4]
    vx = (later["position"]["x"] - early["position"]["x"]) / (sim_time(later) - sim_time(early))
    before = [pose["position"]["z"] for pose in poses if sim_time(pose) < first_time]
    after = [pose["position"]["z"] for pose in poses if sim_time(pose) > first_time]
    rebound = max(after) - 0.78
    expected_vx = 0.0 if case == "drop" else 1.2
    passed = (0.30 < first_time < 0.55 and abs(z - 0.76) < 0.005
              and abs(x) < 1.37 and abs(y) < 0.7625 and abs(vx - expected_vx) < 0.05
              and before[0] > 1.54 and before[-1] < 0.82 and 0.76 < min(after) < 0.81
              and rebound > 0.05)
    result = {"case": case, "passed": passed, "pose_samples": len(poses),
              "first_contact_s": first_time, "contact_point_world_m": [x, y, z],
              "initial_horizontal_speed_m_s": vx,
              "first_contact_depth_m": first_collision["depth"][0],
              "max_post_contact_center_height_m": max(after),
              "max_observed_rebound_above_contact_center_m": rebound}
    (output / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    print(f"{case}: {'PASS' if passed else 'FAIL'}, first contact {first_time:.3f} s "
          f"at ({x:.4f}, {y:.4f}, {z:.4f}) m, vx={vx:.3f} m/s", flush=True)
    if not passed:
        raise RuntimeError(f"{case}: Physics checks failed. See {output / 'summary.json'}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=["drop", "lob", "both"], default="both", nargs="?")
    parser.add_argument("--output", type=Path, default=ROOT / "results" / time.strftime("physics_%Y%m%d_%H%M%S"))
    args = parser.parse_args()
    cases = ("drop", "lob") if args.case == "both" else (args.case,)
    for case in cases:
        output = args.output / case
        trial(case, output)
        summarize(case, output)


if __name__ == "__main__":
    main()
