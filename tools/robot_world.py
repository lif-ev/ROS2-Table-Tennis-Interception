#!/usr/bin/env python3
"""Build isolated HW4 robot worlds from the approved collision-net scene."""

import argparse
import copy
from pathlib import Path
import xml.etree.ElementTree as ET

from intercept_world import write_world
from rgbd_world import ROOT

PLANE = .90
HOME_Z = 1.02
THICKNESS = .016
FACE_CENTER_X = PLANE + .02 + THICKNESS/2


def box(link, name, pose, size, color, collision=False):
    for kind in ('visual', 'collision') if collision else ('visual',):
        element = ET.SubElement(link, kind, name=name if kind == 'collision' else name+'_visual')
        ET.SubElement(element, 'pose').text = pose + ' 0 0 0'
        ET.SubElement(ET.SubElement(ET.SubElement(element, 'geometry'), 'box'), 'size').text = size
        if kind == 'visual':
            material = ET.SubElement(element, 'material')
            ET.SubElement(material, 'ambient').text = color
            ET.SubElement(material, 'diffuse').text = color


def contact(link):
    link.append(ET.fromstring('''<sensor name="paddle_contact" type="contact"><always_on>true</always_on>
      <contact><collision>paddle_face</collision><topic>/hw4/paddle_contact</topic></contact></sensor>'''))


def add_burger(world):
    upstream = ROOT/'models/hw4_actuators/burger_upstream.sdf'
    model = ET.parse(upstream).find('model')
    model.find('pose').text = '1.59 0 0.012 0 0 1.570796326795'
    for link in model.findall('link'):
        for sensor in link.findall('sensor'):
            link.remove(sensor)
        for visual in link.findall('visual'):
            link.remove(visual)
        for collision in link.findall('collision'):
            visual = ET.SubElement(link, 'visual', name=collision.get('name')+'_preview')
            if collision.find('pose') is not None:
                visual.append(copy.deepcopy(collision.find('pose')))
            visual.append(copy.deepcopy(collision.find('geometry')))
    drive = model.find("plugin[@filename='gz-sim-diff-drive-system']")
    for tag,value in (('topic','/hw4/burger_cmd'), ('odom_topic','/hw4/burger_odom'),
                      ('odom_publish_frequency','100'), ('max_linear_velocity','0.22'),
                      ('min_linear_velocity','-0.22'), ('max_angular_velocity','2.84'),
                      ('min_angular_velocity','-2.84'), ('max_linear_acceleration','1.0'),
                      ('min_linear_acceleration','-1.0')):
        element = drive.find(tag)
        if element is None:
            element = ET.SubElement(drive,tag)
        element.text = value
    # Separate lightweight rigid payload, with the base outside the table end.
    bracket = ET.SubElement(model,'link',name='paddle_mount')
    ET.SubElement(bracket,'inertial').append(ET.fromstring('''<mass>0.13</mass>'''))
    bracket.find('inertial').append(ET.fromstring('<pose>0 .15 .58 0 0 0</pose>'))
    bracket.find('inertial').append(ET.fromstring('<inertia><ixx>.018</ixx><iyy>.016</iyy><izz>.006</izz></inertia>'))
    mount_y = 1.59-FACE_CENTER_X
    box(bracket,'mast','0 0 .565','.026 .026 .93','.22 .25 .28 1',True)
    box(bracket,'arm',f'0 {mount_y/2} {HOME_Z-.012}',f'.023 {mount_y} .023','.22 .25 .28 1',True)
    box(bracket,'paddle_face',f'0 {mount_y} {HOME_Z-.012}',f'.14 {THICKNESS} .14','.12 .68 .36 1',True)
    contact(bracket)
    model.append(ET.fromstring('<joint name="mount_fixed" type="fixed"><parent>base_link</parent><child>paddle_mount</child></joint>'))
    model.append(ET.fromstring('''<plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_model_pose>true</publish_model_pose><publish_link_pose>false</publish_link_pose><update_frequency>200</update_frequency>
      </plugin>'''))
    world.append(model)


def add_rail(world):
    model = ET.SubElement(world,'model',name='hw4_paddle')
    ET.SubElement(model,'pose').text = f'1.53 0 {HOME_Z} 0 0 0'
    for name, mass in (('rail_base', 9), ('cross_slide', .55), ('paddle_slide', .35)):
        link = ET.SubElement(model,'link',name=name)
        link.append(ET.fromstring(f'''<gravity>false</gravity>'''))
        link.append(ET.fromstring(f'''<inertial><mass>{mass}</mass><inertia><ixx>.035</ixx><iyy>.035</iyy><izz>.035</izz></inertia></inertial>'''))
    base, cross, paddle = model.findall('link')
    box(base,'beam','0 0 0','.065 1.55 .065','.20 .27 .36 1')
    for y in (-.68,.68):
        box(base,'stand_'+str(y),f'0 {y} -.50','.08 .08 1.02','.22 .30 .40 1')
    box(cross,'vertical_guide','0 0 .07','.075 .095 .63','.39 .49 .62 1')
    box(paddle,'carriage','0 0 0','.105 .12 .105','.21 .29 .36 1')
    offset = FACE_CENTER_X-1.53
    box(paddle,'arm',f'{offset/2} 0 0',f'{abs(offset)} .024 .024','.27 .34 .43 1',True)
    box(paddle,'paddle_face',f'{offset} 0 0',f'{THICKNESS} .14 .14','.12 .68 .36 1',True)
    contact(paddle)
    model.append(ET.fromstring('<joint name="anchor" type="fixed"><parent>world</parent><child>rail_base</child></joint>'))
    for name,parent,child,axis,lower,upper,vmax in (
            ('slide_y','rail_base','cross_slide','0 1 0',-.58,.58,1.8),
            ('slide_z','cross_slide','paddle_slide','0 0 1',-.18,.30,1.3)):
        model.append(ET.fromstring(f'''<joint name="{name}" type="prismatic"><parent>{parent}</parent><child>{child}</child>
          <axis><xyz>{axis}</xyz><limit><lower>{lower}</lower><upper>{upper}</upper>
          <effort>30</effort><velocity>{vmax}</velocity></limit></axis></joint>'''))
        model.append(ET.fromstring(f'''<plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
          <joint_name>{name}</joint_name><topic>/hw4/paddle/{name}/cmd_vel</topic></plugin>'''))
    model.append(ET.fromstring('''<plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>/hw4/paddle/joint_feedback</topic><update_rate>125</update_rate>
      <joint_name>slide_y</joint_name><joint_name>slide_z</joint_name></plugin>'''))


def robot_world(path, mode, start=(-1.33,.12,1.45), stationary=False):
    write_world(path,start,stationary=stationary)
    tree = ET.parse(path)
    world = tree.find('world')
    (add_burger if mode=='burger' else add_rail)(world)
    ET.indent(tree)
    tree.write(path,encoding='utf-8',xml_declaration=True)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--mode',choices=['burger','rail'],default='rail')
    args=parser.parse_args()
    robot_world(args.output,args.mode)
