# Reproducing the simulation

Use the [build instructions](../README.md#build-and-run) first. Run the commands below from the repository root in Ubuntu 24.04 with Jazzy installed under `/opt/ros/jazzy`. WSL2 users need working WSLg/OpenGL for Gazebo and RViz. The camera also needs Ogre2 in automated server-only runs. The bundled DDS profile uses loopback discovery and shared memory within the same Linux instance. It does not expose the ROS graph to other machines.

## Integrated system

```bash
bash tools/demo_robot.sh play
# Or advance through the checkpoints when prompted in the terminal
bash tools/demo_robot.sh pause
```

Each demo creates a timestamped directory under `results/stage10/`. Review the summary, `events.csv`, `paddle.jsonstream`, vision frames and control feedback. RViz shows the predicted trajectory and paddle targets.

## Check one trial

This command runs Gazebo server-side and checks whether the paddle actually contacts the ball. It works independently of the GUI demo. The RGB-D sensor still requires working Gazebo rendering.

```bash
export ROS_DOMAIN_ID=84 GZ_PARTITION=table_tennis_reproduction
source tools/rgbd_env.sh
source install/local_setup.bash
run_id=$(date +%Y%m%d_%H%M%S)
python3 tools/check_robot.py "results/smoke_$run_id" --case valid_2
```

A successful run exits with code 0 and prints a line starting with `valid_2 True`. The sample run made contact at simulation time 0.877 s, and logged acceptance of A and B followed by return to home. Read `results/smoke_<run_id>/summary.json` for the result and `results/smoke_<run_id>/valid_2/paddle.jsonstream` for the contact log. If Gazebo or a ROS node does not start, check `gazebo.log`, `bridge.log`, and `control.log` in the same case directory.

## Full integrated evaluation

Run in the same sourced shell:

```bash
python3 tools/check_robot.py "results/full_$run_id" --suite stage10
```

The integrated evaluator independently scores actual ball/paddle contact in the allowed flight window. Archived test results and the `valid_2` contact record are indexed in [experiments](../experiments/README.md).

## Independent experiments

In the same sourced shell, use fresh results directories for each run:

```bash
python3 tools/check_vision.py dynamic "results/localization_$run_id" --check-visual
python3 tools/check_prediction.py "results/first_bounce_$run_id"
python3 tools/check_intercept.py "results/interception_$run_id" --validate
python3 tools/check_robot.py "results/gantry_$run_id" --suite stage08
```

Install `python3-matplotlib` to render the archived-style plots with `tools/plot_prediction.py`, `tools/plot_intercept.py`, and `tools/plot_robot.py`. Use the respective run directory as their input. The optional low-level RGB-D receiver can be built with:

```bash
cmake -S tools/rgbd_receiver -B build/stage05_receiver -DCMAKE_BUILD_TYPE=Release
cmake --build build/stage05_receiver -j2
```

The optional Burger comparison reuses the ground-truth flight logs of the full interception benchmark. To prepare those inputs for the comparison script, use its expected evaluation directory in a clean clone:

```bash
python3 tools/check_intercept.py results/stage07_extension/validation_final --validate
python3 tools/check_burger.py "results/burger_$run_id"
```

Keep automated and GUI runs separate, or assign distinct ROS domain IDs and Gazebo partitions when running concurrently.
