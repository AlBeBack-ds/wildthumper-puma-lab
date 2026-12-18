#!/usr/bin/env python3
"""Check model composition, inertia and sampled clearance before bringing up Gazebo."""
from itertools import product
from math import cos, radians, sin
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from basic_robot.mobile_manipulator import DRIVES, build_model, description_for_rviz


def transform(element):
    matrix = np.eye(4)
    if element is None:
        return matrix
    x, y, z, roll, pitch, yaw = map(float, element.text.split())
    if element.get('degrees') == 'true':
        roll, pitch, yaw = map(radians, (roll, pitch, yaw))
    cr, sr, cp, sp, cy, sy = cos(roll), sin(roll), cos(pitch), sin(pitch), cos(yaw), sin(yaw)
    matrix[:3, :3] = (
        (cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
        (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
        (-sp, cp*sr, cp*cr),
    )
    matrix[:3, 3] = (x, y, z)
    return matrix


def rotation(axis, angle):
    x, y, z = axis
    skew = np.array(((0, -z, y), (z, 0, -x), (-y, x, 0)))
    result = np.eye(4)
    result[:3, :3] += sin(angle) * skew + (1 - cos(angle)) * (skew @ skew)
    return result


def collision_extent(geometry, direction):
    if (box := geometry.find('box')) is not None:
        dimensions = np.array(tuple(map(float, box.findtext('size').split())))
        extent = abs(direction) @ dimensions / 2
    elif (sphere := geometry.find('sphere')) is not None:
        extent = float(sphere.findtext('radius'))
    else:
        cylinder = geometry.find('cylinder')
        extent = (np.linalg.norm(direction[:2]) * float(cylinder.findtext('radius')) +
                  abs(direction[2]) * float(cylinder.findtext('length')) / 2)
    return extent


def main():
    share = Path(__file__).resolve().parents[1] / 'src/basic_robot'
    model = build_model(share)
    links = {link.attrib['name']: link for link in model.findall('link')}
    joints = {joint.attrib['name']: joint for joint in model.findall('joint')}
    assert len(links) == len(model.findall('link')) == len(joints) + 1
    assert {joint.findtext('child') for joint in joints.values()} == links.keys() - {'base_link'}
    assert joints['puma_mount_joint'].get('type') == 'fixed'
    assert joints['puma_mount_joint'].findtext('parent') == 'puma_adapter'
    assert joints['adapter_joint'].get('type') == 'fixed'
    assert joints['adapter_joint'].findtext('parent') == 'top_chassis_link'

    claims = model.find("plugin[@name='ArduPilotPlugin']").findall('control')
    assert len(claims) == 6 and {c.get('channel') for c in claims} == {'0', '2'}
    assert all(c.findtext('jointName').endswith('_wheel_joint') for c in claims)
    drive_joints = [p.findtext('joint_name') for p in model.findall(
        "plugin[@name='gz::sim::systems::JointPositionController']")]
    assert drive_joints == list(DRIVES)

    masses = {}
    local_centers = {}
    for name, link in links.items():
        inertial = link.find('inertial')
        mass = float(inertial.findtext('mass'))
        def getter(component):
            return float(inertial.findtext('inertia/i' + component, '0'))

        inertia = [[getter(component) for component in row]
                   for row in (('xx', 'xy', 'xz'), ('xy', 'yy', 'yz'), ('xz', 'yz', 'zz'))]
        principal = np.linalg.eigvalsh(inertia)
        assert mass > 0 and min(principal) > 0, name
        assert principal[0] + principal[1] >= principal[2] - 1e-10, name
        masses[name] = mass
        local_centers[name] = transform(inertial.find('pose'))[:, 3]
    total_mass = sum(masses.values())
    arm_mass = sum(mass for name, mass in masses.items() if name.startswith('link'))

    uris = ET.fromstring(description_for_rviz(model)).findall('.//mesh/uri')
    assert all((share / uri.text.split('package://basic_robot/', 1)[1]).is_file() for uri in uris)

    def nominal_transform(name, angles):
        if name == 'base_link':
            return np.eye(4)
        element = links.get(name)
        if element is None:
            element = joints[name]
        pose = element.find('pose')
        if pose is None:  # Links default to the model frame; joints to their child.
            relative = element.findtext('child', 'base_link')
        else:
            relative = pose.attrib.get('relative_to', 'base_link')
        if element.tag == 'joint' and name in DRIVES:
            axis = tuple(map(float, element.findtext('axis/xyz').split()))
            return nominal_transform(relative, angles) @ transform(pose) @ rotation(axis, angles[name])
        return nominal_transform(relative, angles) @ transform(pose)

    # Joint rotations that shift the center of mass are sampled at the ends
    # and midpoint of each interval. The test models a level, static platform.
    deck = links['top_chassis_link'].find('collision')
    thickness = float(deck.findtext('geometry/box/size').split()[2])
    deck_top_offset = transform(deck.find('pose'))[2, 3] + thickness / 2
    minimum_clearance = float('inf')
    maximum_xy = np.zeros(2)
    minimum_support = float('inf')
    arm_moving = [f'link{index}' for index in range(2, 8)]
    wheel_centers = [nominal_transform(name, {})[:2, 3]
                     for name in links if name.endswith('_wheel_link')]
    support = np.max(np.abs(wheel_centers), axis=0)
    for position in product(*[(-spec[0], 0, spec[0]) for spec in DRIVES.values()]):
        angles = dict(zip(DRIVES, position))
        frames = {name: nominal_transform(name, angles) for name in links}
        center = sum(mass * (frames[name] @ local_centers[name])
                     for name, mass in masses.items()) / total_mass
        maximum_xy = np.maximum(maximum_xy, np.abs(center[:2]))
        minimum_support = min(minimum_support, min(support - np.abs(center[:2])))
        deck_top = frames['top_chassis_link'][2, 3] + deck_top_offset
        for name in arm_moving:
            for collision in links[name].findall('collision'):
                pose = frames[name] @ transform(collision.find('pose'))
                geometry = collision.find('geometry')
                limits = np.array([collision_extent(geometry, row) for row in pose[:3, :3]])
                lowest = pose[2, 3] - limits[2]
                minimum_clearance = min(minimum_clearance, lowest - deck_top)
                overlaps_adapter = np.all(np.abs(pose[:2, 3]) - limits[:2] < (0.058, 0.057))
                if overlaps_adapter:
                    assert lowest > frames['link1'][2, 3], (name, angles)

    assert minimum_clearance > 0, f'arm-to-deck clearance {minimum_clearance:.4f} m'
    assert minimum_support > 0, f'center of mass outside support: {minimum_support:.4f} m'
    print(f'{len(links)} links, {len(joints)} joints, {len(uris)} mesh references')
    print(f'Total mass {total_mass:.3f} kg; Puma {arm_mass:.3f} kg')
    print(f'729 sampled poses: min arm/deck clearance {minimum_clearance*1000:.1f} mm, '
          f'min center-of-mass margin {minimum_support*1000:.1f} mm')
    print(f'Maximum center-of-mass offsets: x={maximum_xy[0]*1000:.1f} mm, '
          f'y={maximum_xy[1]*1000:.1f} mm')


if __name__ == '__main__':
    main()
