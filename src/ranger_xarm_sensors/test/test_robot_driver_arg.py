"""robot.launch.py: the base driver's parameters, arc_steering_inner_angle among them.

No process is started (checked by a fixture) and no hardware is touched. robot.launch.py is
walked with the launch API as in test_camera_launch.py; only the include of the bringup
package's ranger_driver.launch.py is expanded, with the launch arguments robot.launch.py
gives it, and the driver Node's parameters are evaluated where it stands.

With arc_steering_inner_angle false the driver gets exactly the parameters it got before
the argument existed, plus arc_steering_inner_angle false.
"""
import asyncio
import importlib.util
import os
import subprocess
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import (DeclareLaunchArgument, ExecuteLocal, IncludeLaunchDescription,
                            TimerAction)
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

LAUNCH = Path(__file__).resolve().parents[1] / 'launch'
DRIVER_FILE = 'ranger_driver.launch.py'

# The driver's parameters before the argument existed (main 6e81431, robot.launch.py's values).
BEFORE = {
    'use_sim_time': False,
    'port_name': 'can0',
    'robot_model': 'ranger_mini_v3',
    'simulated_robot': False,
    'update_rate': 50,
    'odom_frame': 'odom',
    'base_frame': 'base_footprint',
    'odom_topic_name': 'odom',
    'publish_odom_tf': True,
}
# The arguments robot.launch.py requires, as in test_camera_launch.py (placeholders; the
# camera, MoveIt and lidar includes are skipped, never expanded).
REQUIRED = {'robot_ip': '192.0.2.1', 'ouster_sensor_hostname': 'os-test.invalid',
            'gantry_d455_serial_no': '012345678901', 'wrist_d435_serial_no': '987654321098'}


@pytest.fixture(autouse=True)
def no_process_may_start(monkeypatch):
    def refuse(*args, **kwargs):
        raise AssertionError(f'a process was started: {args[:1]}')

    monkeypatch.setattr(subprocess, 'Popen', refuse)
    monkeypatch.setattr(asyncio, 'create_subprocess_exec', refuse)
    monkeypatch.setattr(asyncio, 'create_subprocess_shell', refuse)
    monkeypatch.setattr(os, 'system', refuse)


def load():
    spec = importlib.util.spec_from_file_location('robot_launch_py', LAUNCH / 'robot.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def include_location(include, context):
    return perform_substitutions(
        context, include.launch_description_source._LaunchDescriptionSource__location)


def walk(entities, context, found, forwarded=None):
    for entity in entities:
        condition = getattr(entity, 'condition', None)
        if condition is not None and not condition.evaluate(context):
            continue
        if isinstance(entity, Node):
            if entity.node_executable == 'ranger_base_node':
                params = {}
                for p in evaluate_parameters(context, entity._Node__parameters):
                    params.update(p if isinstance(p, dict) else {})
                found.append(params)
        elif isinstance(entity, TimerAction):
            walk(entity.actions, context, found, forwarded)
        elif isinstance(entity, IncludeLaunchDescription):
            if include_location(entity, context).endswith('/' + DRIVER_FILE):
                if forwarded is not None:    # the launch arguments the include names
                    forwarded.append({perform_substitutions(
                        context, normalize_to_list_of_substitutions(name))
                        for name, _ in entity.launch_arguments})
                walk(entity.visit(context) or [], context, found, forwarded)
        elif not isinstance(entity, ExecuteLocal):    # never visit a process action
            walk(entity.visit(context) or [], context, found, forwarded)
    return found


def driver_params(args, forwarded=None):
    context = LaunchContext()
    context.launch_configurations.update({**REQUIRED, **args})
    return walk(load().generate_launch_description().entities, context, [], forwarded)


def test_include_names_the_argument():
    # Includes are not scoped, so robot.launch.py's value would reach the driver even
    # without this; the include passes it by name all the same, as it passes the others.
    forwarded = []
    driver_params({}, forwarded)
    assert len(forwarded) == 1 and 'arc_steering_inner_angle' in forwarded[0], forwarded


@pytest.mark.parametrize('args,expected', [
    ({}, True),
    ({'arc_steering_inner_angle': 'true'}, True),
    ({'arc_steering_inner_angle': 'false'}, False),
])
def test_driver_gets_the_setting_and_nothing_else_changes(args, expected):
    found = driver_params(args)
    assert len(found) == 1, found
    assert found[0]['arc_steering_inner_angle'] is expected
    assert found[0] == {**BEFORE, 'arc_steering_inner_angle': expected}


def test_no_driver_without_the_base():
    assert driver_params({'enable_base': 'false'}) == []


def test_argument_declared_true_by_default():
    declared = {e.name: e for e in load().generate_launch_description().entities
                if isinstance(e, DeclareLaunchArgument)}
    default = declared['arc_steering_inner_angle'].default_value
    assert perform_substitutions(LaunchContext(), default) == 'true'
