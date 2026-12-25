# Copyright 2026 Thornbots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software distributed under the License
# is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND,
# either express or implied. See the License for the specific language governing
# permissions and limitations under the License.
"""Both A2M8 launchers hand scan_mode to the driver."""

from pathlib import Path

from launch import LaunchContext
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
import pytest

LAUNCH = Path(__file__).parents[1] / 'launch'


def driver_parameters(name, monkeypatch, **arguments):
    # The viewer only needs a path to its rviz config here, not an installed package.
    monkeypatch.setattr(
        'ament_index_python.packages.get_package_share_directory', lambda _: str(LAUNCH.parent))
    context = LaunchContext()
    context.launch_configurations.update(arguments)
    description = PythonLaunchDescriptionSource(str(LAUNCH / name)).get_launch_description(context)
    driver, = (e for e in description.entities
               if isinstance(e, Node) and e.node_executable == 'sllidar_node')
    parameters, = evaluate_parameters(context, driver._Node__parameters)
    return parameters


@pytest.mark.parametrize('name', ['sllidar_a2m8_launch.py', 'view_sllidar_a2m8_launch.py'])
def test_scan_mode_reaches_the_driver(name, monkeypatch):
    assert driver_parameters(name, monkeypatch)['scan_mode'] == 'Boost'
    assert driver_parameters(name, monkeypatch, scan_mode='Standard')['scan_mode'] == 'Standard'
