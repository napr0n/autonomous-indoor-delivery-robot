"""Synthetic tests of the hardware package (no ROS graph, no robot, no motion)."""
import hashlib
import importlib.util
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parents[2]
spec = importlib.util.spec_from_file_location('motion_gate', PKG / 'scripts/motion_gate.py')
gate_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gate_module)
GateLogic = gate_module.GateLogic

VALIDATED_PGM_SHA256 = 'fc47beba99fae01930d82056ce78991b33370893db24dcd4433ec2dd0cf799bf'


def fresh(logic, now):
    for source in ('scan', 'odom', 'heartbeat', 'localization'):
        logic.stamp(source, now)


def test_gate_defaults_to_blocking_and_refuses_authorization():
    g = GateLogic()
    fresh(g, 0.0)
    g.stamp('cmd', 0.0, (0.05, 0.1))
    assert g.step(0.0) == (0.0, 0.0)  # Nav2 commanding while not permitted -> zero
    ok, message = g.request(True, 0.0)
    assert not ok and 'allow_motion is false' in message
    assert not g.status(0.0)['motion_permitted']


def test_gate_requires_fresh_inputs_to_authorize():
    g = GateLogic(allow_motion=True)
    g.stamp('scan', 0.0)
    ok, message = g.request(True, 0.1)
    assert not ok and 'odom' in message and 'heartbeat' in message and 'localization' in message


def test_gate_forwards_clamped_commands_when_authorized():
    g = GateLogic(allow_motion=True, max_linear=0.1, max_angular=0.4)
    fresh(g, 0.0)
    assert g.request(True, 0.0)[0]
    g.stamp('cmd', 0.0, (0.5, -2.0))
    assert g.step(0.05) == (0.1, -0.4)
    g.stamp('cmd', 0.1, (-0.05, 0.0))
    assert g.step(0.1) == (0.0, 0.0)  # reverse blocked by default
    assert g.status(0.1)['motion_permitted']


def test_gate_latches_fault_and_stops_on_stale_sensor():
    g = GateLogic(allow_motion=True)
    fresh(g, 0.0)
    g.request(True, 0.0)
    g.stamp('cmd', 0.0, (0.05, 0.0))
    for source in ('odom', 'heartbeat', 'localization', 'cmd'):
        g.stamp(source, 0.9, (0.05, 0.0) if source == 'cmd' else None)
    assert g.step(0.9) == (0.0, 0.0)  # scan is 0.9 s old -> fault
    assert not g.authorized and 'scan' in g.fault
    fresh(g, 1.0)
    g.stamp('cmd', 1.0, (0.05, 0.0))
    assert g.step(1.0) == (0.0, 0.0)  # sensors back, but re-authorization is required
    assert 'latched fault' in g.reason(1.0)


def test_gate_stops_when_operator_heartbeat_lost():
    g = GateLogic(allow_motion=True, heartbeat_timeout=1.0)
    fresh(g, 0.0)
    g.request(True, 0.0)
    for t in (0.5, 1.0, 1.5):
        for source in ('scan', 'odom', 'localization'):
            g.stamp(source, t)
        g.stamp('cmd', t, (0.05, 0.0))
    assert g.step(1.5) == (0.0, 0.0) and 'heartbeat' in g.fault


def test_gate_stops_once_when_nav2_command_stream_ends():
    g = GateLogic(allow_motion=True, cmd_timeout=0.5, stop_burst_s=1.0)
    fresh(g, 0.0)
    g.request(True, 0.0)
    g.stamp('cmd', 0.0, (0.05, 0.0))
    assert g.step(0.0) == (0.05, 0.0)
    fresh(g, 0.6)
    assert g.step(0.6) == (0.0, 0.0)
    fresh(g, 1.8)
    assert g.step(1.8) is None  # idle: publishes nothing, so other tools are not overridden


def test_gate_deauthorize_publishes_zero_burst():
    g = GateLogic(allow_motion=True)
    fresh(g, 0.0)
    g.request(True, 0.0)
    assert g.request(False, 0.1)[0]
    assert g.step(0.2) == (0.0, 0.0)
    assert g.step(1.2) is None


def test_hardware_params_are_up_to_date_and_differ_only_as_documented():
    if not (REPO / 'config/nav2_office.yaml').is_file():
        pytest.skip('simulation configuration not present (deployment archive); checked in the repository')
    sys.path.insert(0, str(REPO / 'deployment/scripts'))
    import derive_hardware_params as d
    committed = (PKG / 'config/nav2_hardware.yaml').read_text()
    hw = yaml.safe_load(committed)
    assert hw == d.derive(), 'nav2_hardware.yaml is out of date; run derive_hardware_params.py'
    sim = d.simulation_reference()
    sim['controller_server']['ros__parameters']['FollowPath']['forward_prune_distance'] = 2.0
    documented = {path for path, _v, _r in d.HARDWARE_CHANGES}

    def walk(a, b, prefix=''):
        for key in set(a) | set(b):
            path = f'{prefix}.{key}' if prefix else key
            if isinstance(a.get(key), dict) and isinstance(b.get(key), dict):
                yield from walk(a[key], b[key], path)
            elif a.get(key) != b.get(key) and key != 'use_sim_time':
                yield path
    undocumented = set(walk(sim, hw)) - documented
    assert not undocumented, f'undocumented hardware changes: {undocumented}'
    assert 'use_sim_time: true' not in committed


def test_validated_controller_settings_preserved():
    hw = yaml.safe_load((PKG / 'config/nav2_hardware.yaml').read_text())
    follow = hw['controller_server']['ros__parameters']['FollowPath']
    assert follow['plugin'] == 'nav2_rotation_shim_controller::RotationShimController'
    assert follow['primary_controller'] == 'dwb_core::DWBLocalPlanner'
    assert follow['forward_prune_distance'] == 0.5
    assert hw['bt_navigator']['ros__parameters']['default_server_timeout'] == 100
    assert follow['max_vel_x'] == 0.06 and follow['max_vel_theta'] == 0.35
    for costmap in ('local_costmap', 'global_costmap'):
        params = hw[costmap][costmap]['ros__parameters']
        assert 'obstacle_layer' in params['plugins'] and 'inflation_layer' in params['plugins']
        assert params['obstacle_layer']['scan']['marking'] and params['obstacle_layer']['scan']['clearing']
    assert hw['global_costmap']['global_costmap']['ros__parameters']['plugins'][0] == 'static_layer'


def test_hardware_tree_has_no_motion_recoveries_but_keeps_replanning():
    tree = ET.parse(PKG / 'behavior_trees/navigate_to_pose_hw_no_motion_recovery.xml')
    tags = {e.tag for e in tree.iter()}
    assert 'Spin' not in tags and 'BackUp' not in tags and 'DriveOnHeading' not in tags
    assert {'ComputePathToPose', 'FollowPath', 'RateController', 'ClearEntireCostmap', 'Wait'} <= tags


def test_map_is_the_validated_map():
    assert hashlib.sha256((PKG / 'maps/office_explored_20261123.pgm').read_bytes()).hexdigest() == VALIDATED_PGM_SHA256
    meta = yaml.safe_load((PKG / 'maps/office_explored_20261123.yaml').read_text())
    assert meta['image'] == 'office_explored_20261123.pgm'
    assert meta['resolution'] == 0.05 and meta['origin'] == [-3.02, -2.5, 0]


def test_launch_file_has_no_simulation_dependencies():
    text = (PKG / 'launch/robot_navigation.launch.py').read_text()
    for forbidden in ('gazebo', 'use_sim_time\': True', 'spawn_entity', 'team13_simulation'):
        assert forbidden not in text
    assert "DeclareLaunchArgument('allow_motion', default_value='false'" in text
