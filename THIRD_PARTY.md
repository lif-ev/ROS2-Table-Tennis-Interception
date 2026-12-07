# License and third-party material

Original source, SDF models, figures, and experiment records in this repository are available under [Apache-2.0](LICENSE).

| Material | Origin and terms |
| --- | --- |
| `models/hw4_actuators/burger_upstream.sdf` | [ROBOTIS TurtleBot3 Simulations, Jazzy Burger model](https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/jazzy/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf) · [Apache-2.0 license copy](models/hw4_actuators/LICENSE_ROBOTIS). Used by the comparison test only. The test generates a derivative at runtime, retaining wheel geometry, mass and friction while using primitive visuals and adding an original paddle mount. The upstream STL meshes are not distributed here. |
| Gazebo physics, joint and sensor systems; `ros_gz_bridge`; RViz | Installed dependencies. [Gazebo Harmonic ROS integration](https://gazebosim.org/docs/harmonic/ros2_integration/) and the [Jazzy RGB-D bridge demo](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_sim_demos/launch/rgbd_camera_bridge.launch.py) inform the original world and bridge configuration. |
| OpenCV and Fast DDS | Installed dependencies used for visual processing and loopback/shared-memory DDS communication. [OpenCV](https://github.com/opencv/opencv), [Fast DDS](https://github.com/eProsima/Fast-DDS). |
| Dimensions, depth conventions and actuator reference | [ITTF rules](https://www.ittf.com/handbook/), [ROS REP 118](https://www.ros.org/reps/rep-0118.html), and the [Jazzy linear-cart example](https://github.com/ros-controls/gz_ros2_control/blob/jazzy/gz_ros2_control_demos/urdf/test_cart_position.xacro.urdf). The final table, ball, net, camera housing and dual-axis carriage use original primitive SDF geometry and numeric materials. |

The demo, camera images, and trajectory plots come from this project's archived simulation runs. No Fuel models, external textures, CAD meshes, course handouts, or course reports are included.
