"""Unit tests for map/mission helpers (no ROS needed)."""
import json
import math
import os

import pytest

from bringup import fleet_ops


def make_map(d, name, w=4, h=3):
    with open(os.path.join(d, name + '.pgm'), 'wb') as f:
        f.write(b'P5\n# comment\n%d %d\n255\n' % (w, h) + bytes(w * h))
    with open(os.path.join(d, name + '.yaml'), 'w') as f:
        f.write(f'image: {name}.pgm\nmode: trinary\nresolution: 0.050\n'
                'origin: [-0.750, -9.411, 0]\nnegate: 0\n')


def test_list_maps_reads_size_origin_and_extendable(tmp_path):
    make_map(tmp_path, 'office', 231, 251)
    (tmp_path / 'office.posegraph').write_bytes(b'x')
    (tmp_path / 'office.data').write_bytes(b'x')
    make_map(tmp_path, 'lab')
    maps = {m['name']: m for m in fleet_ops.list_maps(str(tmp_path))}
    assert maps['office']['width'] == 231 and maps['office']['height'] == 251
    assert maps['office']['origin'] == [-0.75, -9.411, 0.0]
    assert maps['office']['extendable'] is True
    assert maps['lab']['extendable'] is False


def mission(**over):
    m = {'id': 'patrol', 'name': 'Patrol', 'waypoints': [
        {'name': 'Door', 'x': 1, 'y': 2, 'theta': 7.0, 'op': {'type': 'photo'}},
        {'x': 0, 'y': 0, 'op': {'type': 'wait', 'seconds': 0}},
        {'x': 3, 'y': 1, 'op': {'type': 'command', 'name': 'beep'}},
    ]}
    m.update(over)
    return m


def test_validate_mission_cleans_and_normalises():
    m = fleet_ops.validate_mission(mission(), commands=['beep'])
    assert m['waypoints'][0]['theta'] == pytest.approx(7.0 - 2 * math.pi)
    assert m['waypoints'][1]['name'] == 'Waypoint 2'
    assert m['waypoints'][2]['op'] == {'type': 'command', 'name': 'beep'}


@pytest.mark.parametrize('bad', [
    {'id': 'bad id!'},
    {'waypoints': []},
    {'waypoints': [{'x': 'a', 'y': 0}]},
    {'waypoints': [{'x': float('nan'), 'y': 0}]},
    {'waypoints': [{'x': 0, 'y': 0, 'op': {'type': 'dance'}}]},
    {'waypoints': [{'x': 0, 'y': 0, 'op': {'type': 'command', 'name': 'rm -rf'}}]},
    {'waypoints': [{'x': 0, 'y': 0, 'op': {'type': 'wait', 'seconds': -1}}]},
])
def test_validate_mission_rejects(bad):
    with pytest.raises(ValueError):
        fleet_ops.validate_mission(mission(**bad), commands=['beep'])


def test_save_and_delete_mission(tmp_path):
    m = fleet_ops.validate_mission(mission(), commands=['beep'])
    fleet_ops.save_mission(str(tmp_path), 'office', m)
    fleet_ops.save_mission(str(tmp_path), 'office', dict(m, name='Patrol 2'))
    saved = fleet_ops.load_missions(str(tmp_path), 'office')
    assert [x['name'] for x in saved] == ['Patrol 2']
    assert json.loads((tmp_path / 'office.missions.json').read_text())['missions']
    assert fleet_ops.delete_mission(str(tmp_path), 'office', 'patrol') == []


@pytest.mark.parametrize('cmd,expect', [
    ('/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch bringup navigation.launch.py', ('navigate', 'office')),
    ('ros2 launch bringup navigation.launch.py map:=/home/u/anzym_robot_ws/maps/lab.yaml', ('navigate', 'lab')),
    ('ros2 launch bringup navigation.launch.py slam:=true', ('new_map', None)),
    ('ros2 launch bringup navigation.launch.py slam:=true posegraph:=/h/maps/office start_pose:=1,2,3',
     ('extend', 'office')),
    ('ros2 launch bringup slam_mapping.launch.py', ('idle', None)),
])
def test_nav_mode_from_cmdline(cmd, expect):
    assert fleet_ops.nav_mode_from_cmdline(cmd) == expect


def test_valid_name():
    assert fleet_ops.valid_name('office_2')
    assert not fleet_ops.valid_name('../etc')
    assert not fleet_ops.valid_name('')


def test_pose_confident():
    cov = [0.0] * 36
    cov[0], cov[7], cov[35] = 0.04, 0.03, 0.05        # 0.2 m, 0.22 rad
    assert fleet_ops.pose_confident(cov)
    cov[7] = 0.25                                     # 0.5 m sideways: not sure
    assert not fleet_ops.pose_confident(cov)
    cov[7], cov[35] = 0.03, 0.5                       # 0.7 rad: not sure
    assert not fleet_ops.pose_confident(cov)
    assert not fleet_ops.pose_confident([])
    assert not fleet_ops.pose_confident([float('nan')] * 36)


def test_save_load_pose_roundtrip(tmp_path):
    d = str(tmp_path)
    assert fleet_ops.load_pose(d, 'office') is None
    fleet_ops.save_pose(d, 'office', 1.23456, -2.5, 3.5, ts=0)
    p = fleet_ops.load_pose(d, 'office')
    assert (p['x'], p['y']) == (1.235, -2.5)
    assert abs(p['yaw'] - (3.5 - 2 * math.pi)) < 1e-3   # wrapped to (-pi, pi]
    make_map(d, 'office')
    assert fleet_ops.list_maps(d)[0]['saved_pose']['x'] == 1.235
    with open(fleet_ops.pose_path(d, 'office'), 'w') as f:
        f.write('{not json')
    assert fleet_ops.load_pose(d, 'office') is None
    with pytest.raises(ValueError):
        fleet_ops.save_pose(d, 'office', float('nan'), 0, 0)


def test_parse_and_format_pose():
    assert fleet_ops.parse_pose('1,2.5,-0.3') == (1.0, 2.5, -0.3)
    assert fleet_ops.format_pose(1, 2, 0) == '1.000,2.000,0.000'
    for bad in ('1,2', 'a,b,c', '1,2,nan'):
        with pytest.raises(ValueError):
            fleet_ops.parse_pose(bad)
