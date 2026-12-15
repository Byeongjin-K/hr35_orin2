from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from zed_legacy_topics import legacy_image_topic_remaps  # noqa: E402


def generate_launch_description():
    zed_launch_dir = os.path.join(get_package_share_directory('zed_wrapper'), 'launch')
    bringup_config = get_package_share_directory('hr35_bringup')
    boom_yaml = os.path.join(bringup_config, 'config', 'zedx_boom_params.yaml')
    cabin_yaml = os.path.join(bringup_config, 'config', 'zedx_cabin_params.yaml')

    return LaunchDescription([
        # sl::Camera::close() needs more than launch's 5 s default. A SIGTERM/SIGKILL
        # mid-stream leaves the ZED SDK capture session behind, the ZED-X daemon then
        # restarts nvargus on a still-streaming sensor, and tegracam's failing stop path
        # leaks a module_put() that drives /sys/module/sl_zedx/refcnt negative -- which
        # locks out every recovery short of a reboot. See docs/zedx_camera_recovery.md.
        SetLaunchConfiguration('sigterm_timeout', '30'),
        SetLaunchConfiguration('sigkill_timeout', '10'),
        GroupAction([
            *legacy_image_topic_remaps('zedx_boom'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(zed_launch_dir, 'zed_camera.launch.py')),
                launch_arguments={
                    'camera_model': 'zedx',
                    'camera_name': 'zedx_boom',
                    'serial_number': '45233238',
                    'base_frame': 'zedx_boom_base_link',
                    'node_name': 'zedx_boom_node',
                    'ros_params_override_path': boom_yaml,
                }.items(),
            ),
        ]),
        GroupAction([
            *legacy_image_topic_remaps('zedx_cabin'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(zed_launch_dir, 'zed_camera.launch.py')),
                launch_arguments={
                    'camera_model': 'zedx',
                    'camera_name': 'zedx_cabin',
                    'serial_number': '49749405',
                    'base_frame': 'zedx_cabin_base_link',
                    'node_name': 'zedx_cabin_node',
                    'ros_params_override_path': cabin_yaml,
                }.items(),
            ),
        ]),
    ])
