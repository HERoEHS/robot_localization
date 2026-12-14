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
from aeirobot_toolbox.generation import lookup_generation


# ── 세대 판정 (세대 표 alice_parameters generations.yaml) ──
# 허리와 무관한 M2 판정은 family(alice_m2·alice_m2.1 같다). 설정 폴더는 세대 → family 덮어쓰기:
# <config>/<세대> 가 있으면 세대 폴더, 없으면 M2 계열은 alice_m2, 그 밖(빈 세대 포함)은 alice_m1(종전 규칙).
# 예전 `== 'alice_m2'` 비교는 alice_m2.1 을 M1 설정으로 조용히 돌렸다. 표에 없는 세대는 GenerationError 로 멈춘다.
def _family():
    gen = os.environ.get('ALICE_GENERATION', '').strip()
    return lookup_generation(gen)['family'] if gen else ''


def _config_generation(config_dir):
    gen = os.environ.get('ALICE_GENERATION', '').strip()
    m2 = _family() == 'alice_m2'   # 표에 없는 이름은 여기서 GenerationError — 폴더를 보기 전에 이름부터 확인한다
    if gen and os.path.isdir(os.path.join(config_dir, gen)):
        return gen
    return 'alice_m2' if m2 else 'alice_m1'


def generate_launch_description():
    # 세대 폴더 — params/<세대> 가 있으면 그것, 없으면 M2 계열 alice_m2 · 그 외(빈 값 포함) alice_m1 (파일 이름은 같다)
    params_dir = os.path.join(get_package_share_directory("robot_localization"), 'params')
    params = os.path.join(params_dir, _config_generation(params_dir), 'wio_ekf.yaml')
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