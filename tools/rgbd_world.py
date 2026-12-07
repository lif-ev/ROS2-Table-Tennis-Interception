#!/usr/bin/env python3
"""Generate a stage 05 derivative of the stage 04 SDF."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
CAMERA_POSITION = (-1.55, -2.05, 2.20)
CAMERA_RPY = (0.0, 0.39, 1.04)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=int, default=60)
    parser.add_argument("--static-test", action="store_true")
    args = parser.parse_args()
    tree = ET.parse(ROOT / "worlds/table_tennis.sdf")
    world = tree.find("world")
    ET.SubElement(world, "plugin", {
        "filename": "gz-sim-sensors-system", "name": "gz::sim::systems::Sensors"
    }).append(ET.fromstring("<render_engine>ogre2</render_engine>"))
    pose = " ".join(map(str, CAMERA_POSITION + CAMERA_RPY))
    world.append(ET.fromstring(f"""
    <model name="hw4_rgbd_mount">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="camera_link">
        <visual name="housing">
          <pose>-0.07 0 0 0 0 0</pose>
          <geometry><box><size>0.12 0.21 0.085</size></box></geometry>
          <material><ambient>0.10 0.14 0.17 1</ambient><diffuse>0.22 0.30 0.34 1</diffuse></material>
        </visual>
        <sensor name="rgbd" type="rgbd_camera">
          <always_on>true</always_on>
          <update_rate>{args.fps}</update_rate>
          <topic>/hw4/rgbd</topic>
          <camera>
            <optical_frame_id>hw4_rgbd_optical</optical_frame_id>
            <horizontal_fov>1.30</horizontal_fov>
            <image><width>{args.width}</width><height>{args.height}</height><format>R8G8B8</format></image>
            <clip><near>0.15</near><far>8.0</far></clip>
          </camera>
        </sensor>
      </link>
    </model>
    """))
    if args.static_test:
        link = world.find("model[@name='ping_pong_ball']/link")
        ET.SubElement(link, "gravity").text = "false"
    ET.indent(tree)
    tree.write(args.output, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()
