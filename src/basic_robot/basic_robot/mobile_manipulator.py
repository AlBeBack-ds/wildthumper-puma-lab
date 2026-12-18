"""Compose the Wild Thumper SDF with the Puma560 Xacro supplied by the course."""
from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET

import xacro


MODEL = 'wildthumper_puma'
WORLD = 'mobile_manipulator'
ARM_SCALE = 0.26
# (angle limit in rad, torque limit in Nm, PID p/i/d, integral limit, damping)
DRIVES = {
    'j1': (1.2, 0.45, 0.90, 0.08, 0.055, 0.08, 0.025),
    'j2': (0.50, 0.55, 1.80, 1.20, 0.085, 0.15, 0.035),
    'j3': (0.55, 0.32, 1.15, 1.00, 0.045, 0.09, 0.020),
    'j4': (1.2, 0.016, 0.010, 0.008, 0.00020, 0.0040, 0.00025),
    'j5': (0.90, 0.010, 0.0025, 0.0020, 0.000045, 0.0010, 0.00009),
    'j6': (1.2, 0.003, 0.00010, 0.00003, 0.000002, 0.0001, 0.000015),
}
JOINT_STATES = f'/model/{MODEL}/joint_states'
ODOM = f'/model/{MODEL}/odometry'
ODOM_TF = f'/model/{MODEL}/odometry_tf'


def command_topic(name):
    return f'/arm/{name}/cmd_pos'


def put(parent, tag, value, **attributes):
    element = ET.SubElement(parent, tag, attributes)
    element.text = str(value)
    return element


def scaled(vector, scale=ARM_SCALE):
    return ' '.join(f'{float(value) * scale:.12g}' for value in vector.split())


def pose_from_origin(element):
    origin = element.find('origin')
    xyz = origin.get('xyz', '0 0 0') if origin is not None else '0 0 0'
    rpy = origin.get('rpy', '0 0 0') if origin is not None else '0 0 0'
    return f'{scaled(xyz)} {rpy}'


def arm_link(model, source, parent_joint, colors):
    link = ET.SubElement(model, 'link', name=source.attrib['name'])
    put(link, 'pose', '0 0 0 0 0 0', relative_to=parent_joint)
    inertial = source.find('inertial')
    target = ET.SubElement(link, 'inertial')
    put(target, 'pose', pose_from_origin(inertial))
    put(target, 'mass', scaled(inertial.find('mass').attrib['value'], ARM_SCALE**3))
    tensor = ET.SubElement(target, 'inertia')
    for key, value in inertial.find('inertia').attrib.items():
        put(tensor, key, scaled(value, ARM_SCALE**5))

    for tag in ('visual', 'collision'):
        for index, shape in enumerate(source.findall(tag)):
            part = ET.SubElement(link, tag, name=f'{link.attrib["name"]}_{tag}_{index}')
            put(part, 'pose', pose_from_origin(shape))
            geometry = ET.SubElement(part, 'geometry')
            primitive = shape.find('geometry')[0]
            target = ET.SubElement(geometry, primitive.tag)
            for key, value in primitive.attrib.items():
                if key == 'filename':
                    put(target, 'uri', value.replace('package://', 'model://', 1))
                else:
                    put(target, key, scaled(value))
            if tag == 'visual':
                color = colors[shape.find('material').attrib['name']]
                material = ET.SubElement(part, 'material')
                put(material, 'ambient', color)
                put(material, 'diffuse', color)
    return link


def attach_arm(model, share):
    puma = xacro.process_file(
        str(share / 'models/puma_560.urdf.xacro'), mappings={'standalone': 'false'}
    )
    robot = ET.fromstring(puma.toxml())
    colors = {m.attrib['name']: m.find('color').attrib['rgba']
              for m in robot.findall('material')}
    joints = {joint.find('child').attrib['link']: joint for joint in robot.findall('joint')}

    deck = model.find("link[@name='top_chassis_link']/collision")
    thickness = float(deck.findtext('geometry/box/size').split()[2])
    deck_top = float(deck.findtext('pose').split()[2]) + thickness / 2
    # The adapter's bottom coincides with the top of the deck. Its height
    # leaves clearance for the arm throughout the configured angular ranges.
    adapter_height = 0.028
    adapter_size = f'0.116 0.114 {adapter_height}'
    adapter_joint = ET.SubElement(model, 'joint', name='adapter_joint', type='fixed')
    put(adapter_joint, 'pose', f'0 0 {deck_top:g} 0 0 0', relative_to='top_chassis_link')
    put(adapter_joint, 'parent', 'top_chassis_link')
    put(adapter_joint, 'child', 'puma_adapter')
    adapter = ET.SubElement(model, 'link', name='puma_adapter')
    put(adapter, 'pose', '0 0 0 0 0 0', relative_to='adapter_joint')
    center = f'0 0 {adapter_height / 2:g} 0 0 0'
    width, length = 0.114, 0.116
    mass = 0.16
    inertial = ET.SubElement(adapter, 'inertial')
    put(inertial, 'pose', center)
    put(inertial, 'mass', mass)
    tensor = ET.SubElement(inertial, 'inertia')
    for axis, dimensions in {'ixx': (width, adapter_height), 'iyy': (length, adapter_height),
                             'izz': (length, width)}.items():
        put(tensor, axis, mass * sum(d*d for d in dimensions) / 12)
    for tag in ('visual', 'collision'):
        shape = ET.SubElement(adapter, tag, name=f'adapter_{tag}')
        put(shape, 'pose', center)
        put(ET.SubElement(ET.SubElement(shape, 'geometry'), 'box'), 'size', adapter_size)
        if tag == 'visual':
            material = ET.SubElement(shape, 'material')
            put(material, 'ambient', '0.22 0.28 0.34 1')
            put(material, 'diffuse', '0.32 0.40 0.45 1')

    mount = ET.SubElement(model, 'joint', name='puma_mount_joint', type='fixed')
    put(mount, 'pose', f'0 0 {adapter_height} 0 0 0', relative_to='puma_adapter')
    put(mount, 'parent', 'puma_adapter')
    put(mount, 'child', 'link1')

    for source in robot.findall('link'):
        joint = joints.get(source.attrib['name'])
        arm_link(model, source, joint.attrib['name'] if joint is not None
                 else 'puma_mount_joint', colors)

    for name, source in ((joint.attrib['name'], joint) for joint in joints.values()):
        angle, effort, kp, ki, kd, integral, damping = DRIVES[name]
        parent = source.find('parent').attrib['link']
        joint = ET.SubElement(model, 'joint', name=name, type='revolute')
        put(joint, 'pose', pose_from_origin(source), relative_to=parent)
        put(joint, 'parent', parent)
        put(joint, 'child', source.find('child').attrib['link'])
        axis = ET.SubElement(joint, 'axis')
        put(axis, 'xyz', source.find('axis').attrib['xyz'])
        limit = ET.SubElement(axis, 'limit')
        for key, value in {'lower': -angle, 'upper': angle, 'effort': effort,
                           'velocity': 1.0}.items():
            put(limit, key, value)
        put(ET.SubElement(axis, 'dynamics'), 'damping', damping)

        controller = ET.SubElement(model, 'plugin', {
            'filename': 'gz-sim-joint-position-controller-system',
            'name': 'gz::sim::systems::JointPositionController',
        })
        for key, value in {'joint_name': name, 'topic': command_topic(name),
                           'p_gain': kp, 'i_gain': ki, 'd_gain': kd,
                           'i_min': -integral, 'i_max': integral,
                           'cmd_min': -effort, 'cmd_max': effort}.items():
            put(controller, key, value)


def build_model(share):
    share = Path(share)
    model = ET.parse(share / 'models/wildthumper/model.sdf').getroot().find('model')
    model.set('name', MODEL)
    model.set('canonical_link', 'base_link')

    for ode in model.findall('joint/physics/ode'):
        feedback = ode.find('provide_feedback')
        if feedback is not None:
            ode.remove(feedback)

    # Match the upper envelope of the deck mesh, including its mounting
    # hardware (z = 0.01964 m). Keep the original bottom at -0.0125 m.
    deck = model.find("link[@name='top_chassis_link']/collision")
    deck.find('geometry/box/size').text = '0.38 0.12 0.0322'
    deck.find('pose').text = '0 0 0.0036 0 0 0'

    # The base link represents the battery pack under the upper deck.
    battery = model.find("link[@name='base_link']/inertial")
    mass = 0.55
    length, width, height = 0.26, 0.10, 0.025
    battery.find('pose').text = '0 0 -0.02 0 0 0'
    battery.find('mass').text = str(mass)
    for axis, dimensions in {'ixx': (width, height), 'iyy': (length, height),
                             'izz': (length, width)}.items():
        battery.find(f'inertia/{axis}').text = str(mass * sum(d*d for d in dimensions) / 12)

    imu_joint = model.find("joint[@name='wildthumper/imu_joint']")
    imu_joint.attrib.update(name='imu_joint', type='fixed')
    imu_joint.remove(imu_joint.find('axis'))
    # Wheel torques are applied directly by ArduPilotPlugin in the source SDF.
    for plugin in model.findall("plugin[@filename='gz-sim-apply-joint-force-system']"):
        model.remove(plugin)

    state = model.find("plugin[@name='gz::sim::systems::JointStatePublisher']")
    state.find('topic').text = JOINT_STATES
    odometry = model.find("plugin[@name='gz::sim::systems::OdometryPublisher']")
    put(odometry, 'odom_topic', ODOM)
    put(odometry, 'tf_topic', ODOM_TF)

    attach_arm(model, share)
    return model


def description_for_rviz(model):
    display_model = deepcopy(model)
    for plugin in display_model.findall('plugin'):
        display_model.remove(plugin)
    for dynamics in display_model.findall('joint/axis/dynamics'):
        for field in ('spring_reference', 'spring_stiffness'):
            child = dynamics.find(field)
            if child is not None:
                dynamics.remove(child)
    for imu in display_model.findall('link'):
        for sensor in imu.findall('sensor'):
            imu.remove(sensor)
    for material in display_model.findall('.//material'):
        pbr = material.find('pbr')
        if pbr is not None:
            material.remove(pbr)
    for tag in display_model.findall('.//mesh/uri'):
        tag.text = (tag.text.replace('model://wildthumper/', 'package://basic_robot/models/wildthumper/')
                    .replace('model://basic_robot/', 'package://basic_robot/'))

    sdf = ET.Element('sdf', version='1.9')
    sdf.append(display_model)
    return ET.tostring(sdf, encoding='unicode')


def write_world(share, model, destination):
    tree = ET.parse(Path(share) / 'worlds/mobile_manipulator.sdf')
    # Wheel radius 62 mm and wheel centers 30–35 mm below base_link.
    put(model, 'pose', '0 0 0.105 0 0 0')
    tree.getroot().find('world').append(model)
    tree.write(destination, encoding='utf-8', xml_declaration=True)
