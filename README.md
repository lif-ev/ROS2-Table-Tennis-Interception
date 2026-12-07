# ROS 2 Table Tennis Interception

[简体中文](README.zh-CN.md) · [Reproduce the experiments](docs/reproduce.md)

A fixed RGB-D camera tracks a 40 mm table tennis ball. A ROS 2 pipeline estimates its first bounce, predicts where it will cross a receiving-side plane, and moves a Y/Z paddle to make physical contact after the ball clears the net. The task ends at contact. Developed and evaluated in Gazebo Harmonic as a robotics systems project.

![Gazebo simulation: vision-tracked ball crosses the net, the gantry paddle contacts it, and the gantry returns home](docs/media/interception-demo.gif)

*Slow playback of archived frames from the Gazebo RGB-D camera. Its original overlay shows the visual ball center. The independent contact log records the collision at 0.877 s; the nearest displayed frames are at 0.833 s and 0.897 s.*

## Build and run

Use Ubuntu 24.04 with [ROS 2 Jazzy installed](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). The commands run in Bash. On Windows, open Ubuntu in WSL2 with WSLg and clone under your Linux home directory. The Gazebo integration package below installs the Jazzy-compatible Gazebo Harmonic dependencies.

**First setup**

```bash
cd ~
git clone https://github.com/lif-ev/ROS2-Table-Tennis-Interception.git
cd ROS2-Table-Tennis-Interception
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-rviz2 ros-jazzy-rmw-fastrtps-cpp \
  python3-colcon-common-extensions python3-rosdep python3-numpy python3-yaml python3-opencv
# Run once per machine if rosdep has not been initialized:
# sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -y --rosdistro jazzy
colcon build --base-paths src --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
```

**Run the demo** from the repository root after building:

```bash
bash tools/demo_robot.sh play
```

Gazebo and RViz open for one throw. Look for the ball clearing the net, paddle contact, and the gantry returning home. When the terminal says `Flight complete`, press Enter to close the windows and print the contact summary. The run is saved under `results/stage10/demo_*`. To advance through checkpoints with Enter, use `bash tools/demo_robot.sh pause`. To verify contact from the terminal without opening the GUI, use the [single-trial check](docs/reproduce.md#check-one-trial).

## Scene and coordinates

![Top and side views of the fixed interception plane, table axes and gantry](docs/media/coordinates.svg)

The origin of `hw4_table_tennis` is on the floor below the table center. **X** runs along the table toward the gantry, **Y** across the table, and **Z** up. The tabletop is at **Z = 0.760 m**. In the integrated system, the controller targets a ball-center crossing at **X = 0.900 m**. The paddle face sits at **X = 0.920 m**, one ball radius farther along X. The isolated prediction benchmark varies its virtual plane by trial.

## ROS 2 data flow

```mermaid
flowchart LR
  RGB["Gazebo RGB-D"] -->|"ros_gz_bridge: RGB, depth, intrinsics"| V["Ball vision"]
  V -->|"PointStamped"| L["First-bounce prediction"]
  V -->|"PointStamped"| I["A/B interception prediction"]
  I -->|"InterceptPrediction events"| C["Paddle controller"]
  C -->|"Y/Z velocity commands via bridge"| G["Gazebo slide joints"]
  G -->|"JointState via bridge"| C
  I -->|"Trajectory and target markers"| R["RViz"]
  V -->|"Ball marker"| R
```

The vision node synchronizes RGB, depth, and camera calibration. It isolates the orange ball with HSV thresholding and contour filtering, takes a robust axial-depth sample, then back-projects the surface point. It adds one ball radius along the sight ray and applies the fixed camera-to-world transform.

The prediction nodes fit X/Y linearly and fit Z after gravity compensation. **A** projects the first bounce and extrapolates the rebound using a calibrated restitution coefficient. **B** refits the rebound using post-bounce visual observations after net clearance. Both phases use the same throw ID, so B updates the target that A started. In the final system a controller maps the target to `qY = Y` and `qZ = Z − 1.02 m`, closes the loop on joint feedback, limits speed and acceleration, and returns home after the event.

| Signal | ROS 2 topic |
| --- | --- |
| RGB, depth, camera calibration, simulation time | `/hw4/rgbd/image`, `/hw4/rgbd/depth_image`, `/hw4/rgbd/camera_info`, `/clock` |
| World-frame ball position | `/hw4/ball/position` |
| First-bounce estimate and lock | `/hw4/ball/prediction`, `/hw4/ball/decision` |
| Two-stage estimate, A/B events and markers | `/hw4/ball/intercept_prediction`, `/hw4/ball/intercept_event`, `/hw4/ball/intercept_markers` |
| Actuator commands and feedback | `/hw4/paddle/slide_y/cmd_vel`, `/hw4/paddle/slide_z/cmd_vel`, `/hw4/paddle/joint_feedback` |

[Gazebo scene](docs/media/gazebo-scene.png) · [RGB-D detection](docs/media/vision-detection.png) · [HSV mask](docs/media/vision-mask.png)

## Actuator choice

| Candidate | Measured motion and task fit |
| --- | --- |
| TurtleBot3 Burger with a fixed paddle | Measured **0.143 m** of straight travel in **0.77 s**. The most offset evaluated trajectory needed approximately **0.45 m** of lateral travel. The tested mount has fixed height, and the differential drive has to turn for lateral repositioning. |
| Two-axis Cartesian gantry | Two independent targets settled within tolerance in **0.395 s** and **0.539 s**. Its Y and Z joints directly position the paddle across the fixed X plane, with independent height control. |

## Results

| Experiment | Outcome |
| --- | --- |
| Dynamic ball-center localization | **1.085 mm** mean 3D error with center correction (25/26 frames valid) |
| First-bounce prediction | **1.161 mm** mean horizontal error over 10 throws |
| Isolated A forecast | **7.70 mm** mean error, **0.684 s** mean lead |
| Isolated B correction | **0.99 mm** mean error, **0.236 s** mean lead |
| Integrated contact, fixed X = 0.900 m | **12/12** nominal throws made contact within the evaluation window |
| Integrated motion response | **28.083 ms** mean from A publication to measured joint movement |

Prediction lead is measured from ROS event publication to the Gazebo ground-truth crossing. The A/B averages are from the six-trial virtual-plane benchmark. The example below shows one of those trials at X = 0.800 m. Ground-truth pose and collision logs are used for evaluation. All results are simulation measurements under a simplified contact model.

![Chinese plot labels: full X–Z trajectory and a Y–Z zoom of the A/B point errors for valid_2 at X = 0.800 m](docs/media/ab-interception.png)

## Repository map

| Path | Contents |
| --- | --- |
| [src/](src/) | Four C++ packages for RGB-D vision, first bounce, A/B interception, and paddle control, including the custom message definitions |
| [worlds/](worlds/), [models/](models/), [config/](config/) | SDF scenes, optional Burger comparison model, bridge, Fast DDS, and RViz settings |
| [tools/](tools/) | GUI demo, case runners, plot scripts, and model generators |
| [experiments/](experiments/) | Checked-in measurements and representative ROS and Gazebo records |
| [docs/](docs/) | Reproduction steps, scene diagrams, and simulation media |

[Apache-2.0](LICENSE) · [Third-party sources and licenses](THIRD_PARTY.md). ChatGPT assisted design discussions and conceptual review. Codex assisted implementation, debugging, tests and project packaging. Experiment results come from the project’s recorded runs.
