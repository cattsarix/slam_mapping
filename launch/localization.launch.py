"""Phase 2 — Localization-only 모드.

매핑 끝난 .db 위에서 실시간 위치 추정만 수행. 새 keyframe 추가 안 함.

Usage:
    ros2 launch slam_mapping localization.launch.py \\
        database_path:=/home/a/maps/floor1.db

산출물:
    /odom              nav_msgs/Odometry      현재 위치 (사전 맵 기준)
    /map               OccupancyGrid          .db에서 로드한 사전 맵
    /rtabmap/cloud_map PointCloud2 (RGB)      3D 점군
    TF: map → odom → camera_link

설계 원칙:
    mapping.launch.py의 RealSense / madgwick / RTABMAP_PARAMS와 거의 동일.
    차이는 Mem/IncrementalMemory false (.db 변경 안 함) + localization=true 4개.
    이렇게 해야 매핑 때 검증한 odometry / loop closure 동작 그대로 재사용.
"""

import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch import LaunchDescription

# mapping.launch.py 에서 모든 튜닝을 단일 source of truth 로 임포트.
# 이전엔 손으로 복사해서 두 파일이 drift 됨 (LocalImmunizationRatio, Grid/*,
# GridGlobal/*, RawDescriptorsKept 등 20개 이상이 누락된 상태). importlib 로
# 파일명이 .launch.py 라 일반 import 가 안 되는 문제 우회.
_mapping_path = os.path.join(os.path.dirname(__file__), 'mapping.launch.py')
_spec = importlib.util.spec_from_file_location('_mapping_launch', _mapping_path)
_mapping_launch = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_mapping_launch)
RTABMAP_PARAMS_BASE = _mapping_launch.RTABMAP_PARAMS
RTABMAP_ODOM_PARAMS = _mapping_launch.RTABMAP_ODOM_PARAMS

# ───────────────────────────────────────────────────────────────────────────
# Localization 전용 오버라이드. mapping 의 RTABMAP_PARAMS 앞에 prepend 되어
# 같은 키를 덮어씀.
#   Mem/IncrementalMemory  true → false  (새 keyframe 추가 안 함)
#   Mem/InitWMWithAllNodes false → true  (시작 시 전체 .db 로드)
#   RGBD/StartAtOrigin     true → false  (.db 좌표계 그대로 시작)
# (localization=true 인자는 launch level 에서 별도 전달)
# ───────────────────────────────────────────────────────────────────────────
RTABMAP_LOCALIZATION_OVERRIDE = (
    '--Mem/IncrementalMemory false --Mem/InitWMWithAllNodes true --RGBD/StartAtOrigin false '
)

# 최종 인자 = override + base
RTABMAP_LOCALIZATION_ARGS = RTABMAP_LOCALIZATION_OVERRIDE + RTABMAP_PARAMS_BASE


# RealSense 인자 — mapping과 완전 동일 (일관성)
REALSENSE_ARGS = {
    'align_depth.enable': 'true',
    'rgb_camera.color_profile': '640x480x30',
    'rgb_camera.color_format': 'BGR8',
    'rgb_camera.enable_auto_exposure': 'true',
    'depth_module.depth_profile': '640x480x30',
    'depth_module.enable_auto_exposure': 'true',
    'enable_sync': 'true',
    'enable_gyro': 'true',
    'enable_accel': 'true',
    'unite_imu_method': '2',
    'gyro_fps': '200',
    'accel_fps': '100',
    'depth_module.emitter_enabled': '1',
    'temporal_filter.enable': 'true',
    'spatial_filter.enable': 'false',
    'hole_filling_filter.enable': 'false',
    'decimation_filter.enable': 'false',
    'pointcloud.enable': 'false',
    'initial_reset': 'false',
}


def generate_launch_description():
    database_path = LaunchConfiguration('database_path')

    rs_launch = os.path.join(
        get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py'
    )

    rtabmap_launch = os.path.join(
        get_package_share_directory('rtabmap_launch'), 'launch', 'rtabmap.launch.py'
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'database_path',
                default_value='/home/a/maps/floor1.db',
                description='기존 매핑 .db 절대경로',
            ),
            # 1) RealSense (mapping과 완전 동일)
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(rs_launch),
                launch_arguments=REALSENSE_ARGS.items(),
            ),
            # 2) madgwick (mapping과 동일)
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
                    }
                ],
            ),
            # 3) RTAB-Map — Localization-only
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
                    'qos': '2',  # Best Effort — RealSense 발행 QoS와 일치
                    'log_level': 'info',
                    'subscribe_rgbd': 'false',
                    # Localization은 IMU init 대기 (.db 좌표계 정확 정렬)
                    'wait_imu_to_init': 'true',
                    # ★ Localization 모드 ★
                    'localization': 'true',
                    'database_path': database_path,
                    'rtabmap_args': RTABMAP_LOCALIZATION_ARGS,
                    'odom_args': RTABMAP_ODOM_PARAMS,
                    'rviz': 'false',
                    'rtabmap_viz': 'true',
                }.items(),
            ),
        ]
    )
