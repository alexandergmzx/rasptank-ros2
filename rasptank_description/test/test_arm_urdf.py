"""URDF structural tests for the rebuilt description (2026-08-16).

Checks the claims the rest of the stack builds on: the vendor-derived arm
joint table, the mimic gripper, the OI-01 imu gating, the laser frame's
ground-height fix, the measured-envelope collision box, and that the stow
configuration is reachable. Rendering uses the INSTALLED share (xacro
$(find ...)), so run under the sourced workspace, as colcon test does.
"""
import math
import os
import xml.etree.ElementTree as ET

import pytest
import yaml

try:
    import xacro
    from ament_index_python.packages import get_package_share_directory
except ImportError:  # pragma: no cover - outside a ROS env
    xacro = None

pytestmark = pytest.mark.skipif(xacro is None, reason='needs a sourced ROS env')

RIDE_HEIGHT = 0.05


def render(**mappings):
    share = get_package_share_directory('rasptank_description')
    path = os.path.join(share, 'urdf', 'rasptank.urdf.xacro')
    doc = xacro.process_file(path, mappings={k: str(v) for k, v in mappings.items()})
    return ET.fromstring(doc.toxml())


def joints(root):
    return {j.get('name'): j for j in root.findall('joint')}


def test_all_arg_combos_render():
    for cv in ('mesh', 'primitive'):
        for imu in ('true', 'false'):
            root = render(chassis_visual=cv, with_imu_tf=imu)
            assert root.get('name') == 'rasptank'


def test_arm_joint_table_matches_vendor_derivation():
    """Limits = vendor per-channel count travel x 2.556 counts/deg
    [vendor source, Adeept_RaspTankPro servo.py:25-47] -> radians."""
    j = joints(render())
    expect = {
        'arm_base_joint': ('revolute', '0 0 1', -1.024, 1.024),
        'shoulder_joint': ('revolute', '0 -1 0', -0.956, 1.229),
        'elbow_joint': ('revolute', '0 -1 0', -1.366, 1.366),
        'wrist_joint': ('fixed', None, None, None),
        'gripper_joint': ('revolute', '0 0 1', 0.0, 0.70),
        'gripper_mimic_joint': ('revolute', '0 0 1', -0.70, 0.0),
        'camera_tilt_joint': ('revolute', '0 -1 0', -1.366, 1.366),
    }
    for name, (jtype, axis, lo, hi) in expect.items():
        assert name in j, name
        assert j[name].get('type') == jtype, name
        if axis is not None:
            assert j[name].find('axis').get('xyz') == axis, name
            lim = j[name].find('limit')
            assert math.isclose(float(lim.get('lower')), lo, abs_tol=1e-9), name
            assert math.isclose(float(lim.get('upper')), hi, abs_tol=1e-9), name


def test_gripper_mimic_is_mirrored():
    j = joints(render())
    m = j['gripper_mimic_joint'].find('mimic')
    assert m is not None
    assert m.get('joint') == 'gripper_joint'
    assert math.isclose(float(m.get('multiplier')), -1.0)


def test_chain_parentage_matches_fleet_reservation():
    j = joints(render())
    chain = {
        'arm_base_joint': ('base_link', 'arm_base_link'),
        'shoulder_joint': ('arm_base_link', 'shoulder'),
        'elbow_joint': ('shoulder', 'elbow'),
        'wrist_joint': ('elbow', 'wrist'),
        'gripper_joint': ('wrist', 'gripper_jaw_left'),
        'gripper_mimic_joint': ('wrist', 'gripper_jaw_right'),
        'camera_tilt_joint': ('base_link', 'camera_tilt_link'),
    }
    for name, (parent, child) in chain.items():
        assert j[name].find('parent').get('link') == parent, name
        assert j[name].find('child').get('link') == child, name


def test_imu_frame_gated_by_arg():
    links_off = {l.get('name') for l in render(with_imu_tf='false').findall('link')}
    links_on = {l.get('name') for l in render(with_imu_tf='true').findall('link')}
    assert 'imu_frame' not in links_off  # OI-01 withhold, structural
    assert 'imu_frame' in links_on


def test_laser_plane_height_is_ground_frame_honest():
    """0.10 m above GROUND [measured 2026-08-11] = 0.05 rel base_link.
    The pre-rebuild file carried 0.10 rel base_link (0.15 above ground) —
    the frame conflation this rebuild fixed."""
    j = joints(render())
    xyz = [float(v) for v in j['laser_joint'].find('origin').get('xyz').split()]
    assert math.isclose(xyz[0], 0.08, abs_tol=1e-9)      # [estimate], P1 measures
    assert math.isclose(xyz[2] + RIDE_HEIGHT, 0.10, abs_tol=1e-9)


def test_chassis_collision_is_measured_envelope_and_clears_ground():
    root = render()
    base = next(l for l in root.findall('link') if l.get('name') == 'base_link')
    box = base.find('collision/geometry/box')
    size = [float(v) for v in box.get('size').split()]
    assert size[0] == 0.20 and size[1] == 0.16          # [measured, hand tape]
    cz = float(base.find('collision/origin').get('xyz').split()[2])
    top = cz + size[2] / 2 + RIDE_HEIGHT
    bottom = cz - size[2] / 2 + RIDE_HEIGHT
    assert math.isclose(top, 0.070, abs_tol=1e-9)        # [measured] envelope top
    assert bottom > 0.005                                 # rides on wheels, not the box


def test_mesh_visuals_switch_with_arg():
    def mesh_count(cv):
        root = render(chassis_visual=cv)
        return len(root.findall('.//mesh'))
    assert mesh_count('mesh') == 5
    assert mesh_count('primitive') == 0


def test_stow_pose_is_reachable():
    share = get_package_share_directory('rasptank_description')
    with open(os.path.join(share, 'config', 'arm_poses.yaml')) as f:
        stow = yaml.safe_load(f)['stow']
    j = joints(render())
    for name, value in stow.items():
        lim = j[name].find('limit')
        assert float(lim.get('lower')) - 1e-9 <= value <= float(lim.get('upper')) + 1e-9, name
    # mimic joint is NOT commanded directly
    assert 'gripper_mimic_joint' not in stow


def test_posts_cross_the_scan_plane():
    root = render()
    j = joints(root)
    post = next(l for l in root.findall('link') if l.get('name') == 'post_aft_left')
    length = float(post.find('collision/geometry/cylinder').get('length'))
    cz = float(j['post_aft_left_joint'].find('origin').get('xyz').split()[2])
    plane_rel = 0.10 - RIDE_HEIGHT
    assert cz - length / 2 < plane_rel < cz + length / 2


def test_stowed_upper_arm_crosses_the_scan_plane():
    """At stow (shoulder 0), the upper-arm slab spans the retired
    arm_stowed box's z band and crosses the scan plane."""
    root = render()
    j = joints(root)
    base_z = float(j['arm_base_joint'].find('origin').get('xyz').split()[2])
    shoulder_z = float(j['shoulder_joint'].find('origin').get('xyz').split()[2])
    slab = next(l for l in root.findall('link') if l.get('name') == 'shoulder')
    t = float(slab.find('collision/geometry/box').get('size').split()[2])
    pivot = base_z + shoulder_z
    plane_rel = 0.10 - RIDE_HEIGHT
    assert pivot - t / 2 < plane_rel < pivot + t / 2
