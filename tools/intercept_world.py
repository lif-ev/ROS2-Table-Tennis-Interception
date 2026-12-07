#!/usr/bin/env python3
"""Derive a separate physical-net world without editing the approved RGB-D scene."""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

from rgbd_world import ROOT


def write_world(destination, start=(-1.22, -0.18, 1.40), stationary=False, original_friction=False):
    tree = ET.parse(ROOT / 'worlds/table_tennis_rgbd.sdf')
    world = tree.find('world')
    net = world.find("model[@name='table_tennis_table']/link[@name='net']")
    net.append(ET.fromstring('''
        <collision name="net_collision">
          <pose>0 0 0.83625 0 0 0</pose>
          <geometry><box><size>0.013 1.83 0.1525</size></box></geometry>
        </collision>'''))
    net.append(ET.fromstring('''
        <sensor name="net_contact" type="contact">
          <always_on>true</always_on>
          <contact><collision>net_collision</collision><topic>/hw4/net_contact</topic></contact>
        </sensor>'''))
    ball = world.find("model[@name='ping_pong_ball']")
    ball.find('pose').text = ' '.join(map(str, (*start, 0, 0, 0)))
    if not original_friction:
        # The course model treats this impact as a normal impulse. Leave the net
        # and floor unchanged, and set only the two table-contact surfaces to slip.
        table_surface = world.find("model[@name='table_tennis_table']/link[@name='tabletop']/collision/surface")
        ball_surface = ball.find('link/collision/surface')
        for surface in (table_surface, ball_surface):
            surface.append(ET.fromstring('<friction><ode><mu>0</mu><mu2>0</mu2></ode></friction>'))
    if stationary:
        ET.SubElement(ball.find('link'), 'gravity').text = 'false'
    ET.indent(tree)
    tree.write(destination, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    write_world(args.output)
