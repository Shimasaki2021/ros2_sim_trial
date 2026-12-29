#!/usr/bin/env python3
"""Generate Gazebo Harmonic SDF and matching RViz URDF from config/vehicle.yaml."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml


def sub(parent, tag, text=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if text is not None:
        node.text = str(text)
    return node


def nums(values):
    return ' '.join(str(v) for v in values)


def inertia(parent, mass, diag):
    node = sub(parent, 'inertial')
    sub(node, 'mass', mass)
    i = sub(node, 'inertia')

    for tag, value in zip(('ixx', 'iyy', 'izz'), diag):
        sub(i, tag, value)

    for tag in ('ixy', 'ixz', 'iyz'):
        sub(i, tag, 0)


def sdf_geometry(parent, shape, dimensions, color=None, collision=False):
    geom = sub(parent, 'geometry')
    if shape == 'box':
        sub(sub(geom, 'box'), 'size', nums(dimensions))
    else:
        cylinder = sub(geom, 'cylinder')
        sub(cylinder, 'radius', dimensions[0])
        sub(cylinder, 'length', dimensions[1])

    if color is not None:
        material = sub(parent, 'material')
        sub(material, 'ambient', nums(color))
        sub(material, 'diffuse', nums(color))

    if collision:
        ode = sub(sub(sub(parent, 'surface'), 'friction'), 'ode')
        sub(ode, 'mu', 1.2)
        sub(ode, 'mu2', 1.2)


def sdf_joint(model, name, parent, child, axis, limits=None):
    j = sub(model, 'joint', name=name, type='revolute')
    sub(j, 'parent', parent)
    sub(j, 'child', child)
    ax = sub(j, 'axis')
    sub(ax, 'xyz', nums(axis))
    lim = sub(ax, 'limit')

    if limits:
        sub(lim, 'lower', -limits)
        sub(lim, 'upper', limits)

    sub(lim, 'effort', 3000)
    sub(lim, 'velocity', 100 if limits is None else 2)


def urdf_link(robot, name, shape, dims, color):
    link = sub(robot, 'link', name=name)
    visual = sub(link, 'visual')
    if shape == 'cylinder':
        sub(visual, 'origin', xyz='0 0 0', rpy='1.5707963267948966 0 0')

    geom = sub(visual, 'geometry')
    if shape == 'box':
        sub(geom, 'box', size=nums(dims))
    else:
        sub(geom, 'cylinder', radius=str(dims[0]), length=str(dims[1]))

    sub(sub(visual, 'material', name=name+'_material'), 'color', rgba=nums(color))


def urdf_joint(robot, name, parent, child, xyz, axis, fixed=False, limit=None):
    j = sub(robot, 'joint', name=name, type='fixed' if fixed else 'continuous' if limit is None else 'revolute')
    sub(j, 'parent', link=parent)
    sub(j, 'child', link=child)
    sub(j, 'origin', xyz=nums(xyz), rpy='0 0 0')

    if not fixed:
        sub(j, 'axis', xyz=nums(axis))
        l = sub(j, 'limit', effort='3000', velocity='100' if limit is None else '2')

        if limit is not None:
            l.set('lower', str(-limit))
            l.set('upper', str(limit))


def generate(cfg):
    body, wheels, steering, control = (cfg[k] for k in ('body', 'wheels', 'steering', 'control'))
    
    sdf = ET.Element('sdf', version='1.10')
    model = sub(sdf, 'model', name=cfg['name'])
    sub(model, 'pose', nums(cfg['model_pose']))
    sub(model, 'canonical_link', 'base_link')
    
    base = sub(model, 'link', name='base_link')
    inertia(base, body['mass'], body['inertia'])
    sdf_geometry(sub(base, 'visual', name='body_visual'), 'box', body['size'], body['color'])
    sdf_geometry(sub(base, 'collision', name='body_collision'), 'box', body['size'])

    robot = ET.Element('robot', name=cfg['name'])
    urdf_link(robot, 'base_link', 'box', body['size'], body['color'])

    for axle, x in [('front', wheels['wheelbase']/2), ('rear', -wheels['wheelbase']/2)]:
        for side, y in [('left', wheels['track_width']/2), ('right', -wheels['track_width']/2)]:
            name = axle+'_'+side
            xyz = [x, y, wheels['center_z']]

            if axle == 'front':
                knuckle = sub(model, 'link', name=name+'_knuckle')
                sub(knuckle, 'pose', nums(xyz)+' 0 0 0', relative_to='base_link')
                inertia(knuckle, steering['knuckle_mass'], steering['knuckle_inertia'])
                sdf_joint(model, name+'_steering_joint', 'base_link', name+'_knuckle', [0,0,1], steering['joint_limit'])
                urdf_link(robot, name+'_knuckle', 'box', [0.05,0.05,0.05], [0.1,0.1,0.1,0.0])
                urdf_joint(robot, name+'_steering_joint', 'base_link', name+'_knuckle', xyz, [0,0,1], limit=steering['joint_limit'])
    
            wheel = sub(model, 'link', name=name+'_wheel')
            sub(wheel, 'pose', nums(xyz)+' 0 0 0', relative_to='base_link')
            inertia(wheel, wheels['mass'], wheels['inertia'])

            for kind in ('visual', 'collision'):
                shape = sub(wheel, kind, name='wheel_'+kind)
                sub(shape, 'pose', '0 0 0 1.5707963267948966 0 0')
                sdf_geometry(shape, 'cylinder', [wheels['radius'], wheels['width']], wheels['color'] if kind=='visual' else None, collision=kind=='collision')

            parent = name+'_knuckle' if axle=='front' else 'base_link'
            sdf_joint(model, name+'_wheel_joint', parent, name+'_wheel', [0,1,0])
            urdf_link(robot, name+'_wheel', 'cylinder', [wheels['radius'], wheels['width']], wheels['color'])
            urdf_joint(robot, name+'_wheel_joint', parent, name+'_wheel', [0,0,0] if axle=='front' else xyz, [0,1,0])

    plugin = sub(model, 'plugin', filename='gz-sim-ackermann-steering-system', name='gz::sim::systems::AckermannSteering')

    values = {
        'left_joint':'rear_left_wheel_joint', 'right_joint':'rear_right_wheel_joint',
        'left_steering_joint':'front_left_steering_joint', 'right_steering_joint':'front_right_steering_joint',
        'wheel_separation':wheels['track_width'], 'kingpin_width':wheels['track_width'],
        'wheel_base':wheels['wheelbase'], 'wheel_radius':wheels['radius'],
        'steering_limit':steering['command_limit'], 'topic':control['cmd_topic'],
        'odom_topic':control['odom_topic'], 'frame_id':control['odom_frame'],
        'child_frame_id':control['base_frame']}

    for k,v in values.items():
        sub(plugin,k,v)

    pose = sub(model, 'plugin', filename='gz-sim-pose-publisher-system', name='gz::sim::systems::PosePublisher')
    for k,v in [('publish_link_pose','false'),('publish_model_pose','true'),('publish_visual_pose','false'),('publish_collision_pose','false'),('publish_sensor_pose','false'),('publish_nested_model_pose','false'),('use_pose_vector_msg','false'),('update_frequency',control['pose_rate'])]:
        sub(pose,k,v)

    # Gazebo JointStatePublisher
    joint_state_plugin = sub(
        model,
        'plugin',
        filename='gz-sim-joint-state-publisher-system',
        name='gz::sim::systems::JointStatePublisher'
    )

    sub(
        joint_state_plugin,
        'topic',
        '/joint_states'
    )

    joint_names = [
        'front_left_steering_joint',
        'front_right_steering_joint',
        'front_left_wheel_joint',
        'front_right_wheel_joint',
        'rear_left_wheel_joint',
        'rear_right_wheel_joint'
    ]

    for joint_name in joint_names:
        sub(
            joint_state_plugin,
            'joint_name',
            joint_name
        )

    return sdf, robot


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1])
    args = parser.parse_args()
    root = args.root.resolve()

    cfg = yaml.safe_load((root/'config/vehicle.yaml').read_text(encoding='utf-8'))['vehicle']
    assert len(cfg['body']['size']) == 3 and cfg['wheels']['radius'] > 0

    sdf, urdf = generate(cfg)

    for node, rel in [(sdf,'models/vehicle/model.sdf'),(urdf,'urdf/vehicle.urdf')]:
        dest = root/rel
        dest.parent.mkdir(parents=True,exist_ok=True)
        ET.indent(node, space='  ')
        dest.write_bytes(ET.tostring(node, encoding='utf-8', xml_declaration=True))
        print('Generated',dest)

    return

if __name__ == '__main__': 
    main()
