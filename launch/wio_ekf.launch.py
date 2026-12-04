# Copyright 2018 Open Source Robotics Foundation, Inc.
# Copyright 2019 Samsung Research America
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions
import os
import yaml
from launch.substitutions import EnvironmentVariable
import pathlib
import launch.actions
from launch.actions import DeclareLaunchArgument

def generate_launch_description():
    # 세대 폴더 — ALICE_GENERATION=alice_m2 면 params/alice_m2/, 그 외(빈 값 포함) params/alice_m1/ (파일 이름은 같다)
    gen = 'alice_m2' if os.environ.get('ALICE_GENERATION', '').strip() == 'alice_m2' else 'alice_m1'
    params = os.path.join(get_package_share_directory("robot_localization"), 'params', gen, 'wio_ekf.yaml')
    with open(params) as f:
        cfg = yaml.safe_load(f)
    ekf = cfg['ekf_filter_node']['ros__parameters']
    nodes, override = [], {}
    # 선택: 자이로 z 바이어스 추적기 (yaml 의 imu_bias_tracker.enabled, 없으면 꺼짐) — EKF 가 고친 IMU 를 읽는다
    if (cfg.get('imu_bias_tracker') or {}).get('ros__parameters', {}).get('enabled', False):
        override = {'imu0': ekf['imu0'] + '_bias_corrected'}
        nodes.append(launch_ros.actions.Node(
            package='robot_localization',
            executable='imu_bias_tracker.py',
            name='imu_bias_tracker',
            output='screen',
            parameters=[params, {'in_imu': ekf['imu0'], 'wheel_odom': ekf['odom0'], 'out_imu': override['imu0']}],
        ))
    return LaunchDescription(nodes + [
        launch_ros.actions.Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[params, override],
           ),
])