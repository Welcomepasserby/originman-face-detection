#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera_type = LaunchConfiguration('camera_type')
    workspace_root = LaunchConfiguration('workspace_root')
    enable_face = LaunchConfiguration('enable_face')
    enable_imitation = LaunchConfiguration('enable_imitation')
    mimic_debug = LaunchConfiguration('mimic_debug')
    official_log_level = LaunchConfiguration('official_log_level')
    robot_log_level = LaunchConfiguration('robot_log_level')

    face_landmarks_share = get_package_share_directory('face_landmarks_detection')
    official_launch = os.path.join(
        face_landmarks_share,
        'launch',
        'body_det_face_landmarks_det.launch.py',
    )

    prepare_config = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            (
                'set -e; '
                'if command -v systemctl >/dev/null 2>&1; then '
                'if [ "$(id -u)" -eq 0 ]; then '
                'systemctl stop originman.service || true; '
                'else '
                'sudo -n systemctl stop originman.service || true; '
                'fi; '
                'fi; '
                'source /opt/tros/humble/setup.bash; '
                'if [ ! -d ./config ]; then '
                'cp -r /opt/tros/${TROS_DISTRO}/lib/mono2d_body_detection/config .; '
                'fi; '
                'if [ -d /opt/tros/${TROS_DISTRO}/lib/hand_lmk_detection/config ]; then '
                'cp -rn /opt/tros/${TROS_DISTRO}/lib/hand_lmk_detection/config/* ./config/; '
                'fi; '
                'if [ -d /opt/tros/${TROS_DISTRO}/lib/hand_gesture_detection/config ]; then '
                'cp -rn /opt/tros/${TROS_DISTRO}/lib/hand_gesture_detection/config/* ./config/; '
                'fi'
            ),
        ],
        cwd=workspace_root,
        output='screen',
    )

    horizon_pipeline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(official_launch),
        launch_arguments={
            'log_level': official_log_level,
        }.items(),
        condition=IfCondition(enable_face),
    )

    hand_gesture_fusion = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare('hand_gesture_detection'),
                    'launch',
                    'hand_gesture_fusion.launch.py',
                ]
            )
        ),
        launch_arguments={
            'log_level': official_log_level,
        }.items(),
        condition=IfCondition(enable_imitation),
    )

    face_perception = Node(
        package='face_detection',
        executable='face_perception_node',
        name='face_perception_node',
        output='screen',
        condition=IfCondition(enable_face),
        arguments=['--ros-args', '--log-level', robot_log_level],
    )

    robot_control = Node(
        package='face_detection',
        executable='robot_control_node',
        name='robot_control_node',
        output='screen',
        arguments=['--ros-args', '--log-level', robot_log_level],
        parameters=[
            {'mimic_debug': mimic_debug},
        ],
    )

    start_after_config = RegisterEventHandler(
        OnProcessExit(
            target_action=prepare_config,
            on_exit=[
                horizon_pipeline,
                hand_gesture_fusion,
                face_perception,
                robot_control,
            ],
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'camera_type',
                default_value='usb',
                description='Camera type passed to the Horizon pipeline: usb or mipi.',
            ),
            DeclareLaunchArgument(
                'workspace_root',
                default_value='/userdata/dev_ws',
                description='Workspace root used for the Horizon config directory.',
            ),
            DeclareLaunchArgument(
                'enable_face',
                default_value='true',
                description='Start the face landmarks tracking pipeline.',
            ),
            DeclareLaunchArgument(
                'enable_imitation',
                default_value='false',
                description='Start hand gesture fusion for action imitation.',
            ),
            DeclareLaunchArgument(
                'mimic_debug',
                default_value='false',
                description='Print action imitation perception/debug status.',
            ),
            DeclareLaunchArgument(
                'official_log_level',
                default_value='error',
                description='Log level passed to official included pipelines when supported.',
            ),
            DeclareLaunchArgument(
                'robot_log_level',
                default_value='info',
                description='Log level for custom face_detection nodes.',
            ),
            SetEnvironmentVariable('CAM_TYPE', camera_type),
            prepare_config,
            start_after_config,
        ]
    )
