"""The base driver's parameters, as ranger_driver.launch.py and base_bringup.launch.py give them.

No process is started (checked by a fixture) and no hardware is touched. The launch
descriptions are walked with the launch API: conditions are evaluated, includes of
ranger_driver.launch.py are expanded with their launch arguments, and the driver Node is only
recorded, its parameters evaluated where it stands. Every other include is skipped.

arc_steering_inner_angle is always passed, because the driver's own default changed (false up
to 479a18c, true after it). With false, the driver gets exactly the parameters it got before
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
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

LAUNCH = Path(__file__).resolve().parents[1] / 'launch'
DRIVER_FILE = 'ranger_driver.launch.py'

# The parameters the driver got before arc_steering_inner_angle was passed
# (ranger_driver.launch.py at main 6e81431, its defaults and base_bringup's values).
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


@pytest.fixture(autouse=True)
def no_process_may_start(monkeypatch):
    def refuse(*args, **kwargs):
        raise AssertionError(f'a process was started: {args[:1]}')

    monkeypatch.setattr(subprocess, 'Popen', refuse)
    monkeypatch.setattr(asyncio, 'create_subprocess_exec', refuse)
    monkeypatch.setattr(asyncio, 'create_subprocess_shell', refuse)
    monkeypatch.setattr(os, 'system', refuse)


def load(path):
    spec = importlib.util.spec_from_file_location(path.name.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def include_location(include, context):
    return perform_substitutions(
        context, include.launch_description_source._LaunchDescriptionSource__location)


def walk(entities, context, found):
    """Visit as a launch would; record each ranger_base_node with its evaluated parameters."""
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
            walk(entity.actions, context, found)
        elif isinstance(entity, IncludeLaunchDescription):
            if include_location(entity, context).endswith('/' + DRIVER_FILE):
                walk(entity.visit(context) or [], context, found)
        elif not isinstance(entity, ExecuteLocal):    # never visit a process action
            walk(entity.visit(context) or [], context, found)
    return found


def driver_params(launch_file, args):
    context = LaunchContext()
    context.launch_configurations.update(args)
    description = load(LAUNCH / launch_file).generate_launch_description()
    return walk(description.entities, context, [])


ENTRIES = ['ranger_driver.launch.py', 'base_bringup.launch.py']
VALUES = [({}, True), ({'arc_steering_inner_angle': 'true'}, True),
          ({'arc_steering_inner_angle': 'false'}, False)]


@pytest.mark.parametrize('launch_file', ENTRIES)
@pytest.mark.parametrize('args,expected', VALUES)
def test_driver_gets_the_setting_and_nothing_else_changes(launch_file, args, expected):
    found = driver_params(launch_file, args)
    assert len(found) == 1, found
    params = found[0]
    assert params['arc_steering_inner_angle'] is expected
    assert params == {**BEFORE, 'arc_steering_inner_angle': expected}


@pytest.mark.parametrize('launch_file', ENTRIES)
def test_argument_declared_true_by_default(launch_file):
    description = load(LAUNCH / launch_file).generate_launch_description()
    declared = {e.name: e for e in description.entities if isinstance(e, DeclareLaunchArgument)}
    default = declared['arc_steering_inner_angle'].default_value
    assert perform_substitutions(LaunchContext(), default) == 'true'


def test_base_bringup_forwards_other_values_unchanged():
    # can_device and publish_odom_tf travel through the same include as before.
    params = driver_params('base_bringup.launch.py',
                           {'can_device': 'can1', 'publish_odom_tf': 'false',
                            'arc_steering_inner_angle': 'false'})[0]
    assert params == {**BEFORE, 'port_name': 'can1', 'publish_odom_tf': False,
                      'arc_steering_inner_angle': False}
