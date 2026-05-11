"""bag 데이터로 매핑 시험 — RealSense 없이.

bag을 따로 재생하고 이 launch가 madgwick + RTAB-Map만 띄움.
모든 노드는 use_sim_time=true 로 동작 → bag 의 /clock 사용.

Usage (터미널 1 — bag 재생, --clock 필수, --loop 금지):
    ros2 bag play ~/ros2_ws/src/bags/scenario4_walking_201224 --clock

⚠ --loop 사용하지 말 것:
    bag 이 한 바퀴 돌면 타임스탬프가 과거로 점프 → RTAB-Map odometry 가
    "Detected not valid consecutive stamps" 로 모든 후속 메시지를 reject →
    첫 사이클 후 /odom, /map, /rtabmap/cloud_map 영원히 멈춤.
    반복 테스트 필요하면 bag 끝날 때마다 이 launch 도 재시작.

Usage (터미널 2 — 매핑):
    ros2 launch slam_mapping mapping_from_bag.launch.py \\
        database_path:=/tmp/test_floor.db
"""

import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

from launch import LaunchDescription

# mapping.launch.py 에서 RTABMAP_PARAMS 강제 로드.
# `from mapping import ...` 는 파일명이 mapping.launch.py 라 ImportError 나서 실패함
# (이전에 try/except 로 조용히 빈 문자열로 fallback → 모든 튜닝 무시되는 버그).
_mapping_path = os.path.join(os.path.dirname(__file__), 'mapping.launch.py')
_spec = importlib.util.spec_from_file_location('_mapping_launch', _mapping_path)
_mapping_launch = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_mapping_launch)
RTABMAP_PARAMS = _mapping_launch.RTABMAP_PARAMS
RTABMAP_ODOM_PARAMS = _mapping_launch.RTABMAP_ODOM_PARAMS


def generate_launch_description():
    database_path = LaunchConfiguration('database_path')
    delete_db = LaunchConfiguration('delete_db')

    # bag 재생 시 모든 노드가 sim time 사용 — TF 보간을 bag 시간 기준으로
    sim_time = {'use_sim_time': True}

    rtabmap_launch = os.path.join(
        get_package_share_directory('rtabmap_launch'), 'launch', 'rtabmap.launch.py'
    )

    rtabmap_args = PythonExpression(
        [
            "('--delete_db_on_start ' if '",
            delete_db,
            "' == 'true' else '')",
            " + '",
            RTABMAP_PARAMS,
            "'",
        ]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument('database_path', default_value='/tmp/test_floor.db'),
            DeclareLaunchArgument('delete_db', default_value='true'),
            # bag에 TF 없으니 D435i frame chain static publish
            # (라이브 RealSense는 자체 발행. bag 시험에만 필요)
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='cam_color_optical_tf',
                # ROS REP 103: optical frame은 standard 대비 quat (-0.5, 0.5, -0.5, 0.5)
                arguments=[
                    '0',
                    '0',
                    '0',
                    '-0.5',
                    '0.5',
                    '-0.5',
                    '0.5',
                    'camera_link',
                    'camera_color_optical_frame',
                ],
                parameters=[sim_time],
            ),
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='cam_depth_optical_tf',
                arguments=[
                    '0',
                    '0',
                    '0',
                    '-0.5',
                    '0.5',
                    '-0.5',
                    '0.5',
                    'camera_link',
                    'camera_depth_optical_frame',
                ],
                parameters=[sim_time],
            ),
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='cam_imu_optical_tf',
                arguments=[
                    '0',
                    '0',
                    '0',
                    '-0.5',
                    '0.5',
                    '-0.5',
                    '0.5',
                    'camera_link',
                    'camera_imu_optical_frame',
                ],
                parameters=[sim_time],
            ),
            # madgwick (bag의 IMU도 raw — orientation 없음)
            Node(
                package='imu_filter_madgwick',
                executable='imu_filter_madgwick_node',
                name='imu_filter_madgwick',
                remappings=[
                    ('imu/data_raw', '/camera/camera/imu'),
                    ('imu/data', '/imu/data'),
                ],
                parameters=[
                    {
                        'use_mag': False,
                        'world_frame': 'enu',
                        'publish_tf': False,
                        'gain': 0.1,
                        'zeta': 0.0,
                        'use_sim_time': True,
                    }
                ],
            ),
            # RTAB-Map (mapping.launch.py와 동일 설정)
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(rtabmap_launch),
                launch_arguments={
                    'rgb_topic': '/camera/camera/color/image_raw',
                    'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
                    'camera_info_topic': '/camera/camera/color/camera_info',
                    'imu_topic': '/imu/data',
                    'frame_id': 'camera_link',
                    'odom_frame_id': 'odom',
                    'map_frame_id': 'map',
                    'publish_tf_map': 'true',
                    'approx_sync': 'true',
                    'approx_sync_max_interval': '0.05',
                    'queue_size': '30',
                    'qos': '2',  # bag도 Best Effort
                    'log_level': 'info',
                    'subscribe_rgbd': 'false',
                    'wait_imu_to_init': 'true',  # mapping.launch.py 와 parity (회귀 테스트)
                    'localization': 'false',
                    'database_path': database_path,
                    'rtabmap_args': rtabmap_args,
                    'odom_args': RTABMAP_ODOM_PARAMS,  # Odom/* 는 odom 노드 전용
                    'rviz': 'false',
                    'rtabmap_viz': 'false',  # GUI 없이 (시험용)
                    'use_sim_time': 'true',  # bag /clock 사용
                }.items(),
            ),
        ]
    )
