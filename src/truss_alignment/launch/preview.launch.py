"""Launch the independent preview, with either UVC or external ROS camera input."""
import json
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from truss_alignment.config import load_config


def launch_nodes(context):
    path = str(Path(LaunchConfiguration('config').perform(context)).expanduser().resolve())
    c = load_config(path)
    common = {'use_sim_time': c['use_sim_time']}
    topics = c['topics']
    nodes = []
    if c['camera']['enabled']:
        nodes.append(Node(package='truss_alignment', executable='camera', output='screen',
                          parameters=[dict(common, config_path=path)]))
    detector = dict(c['detector'], dictionary=c['dictionary'], marker_size=float(c['marker_size']),
        marker_sizes_by_id_json=json.dumps({i: c['marker_sizes'].get(i, c['marker_size'])
                                           for i in c['marker_xyzrpy']}),
        require_known_marker_size=True, image_topic=topics['image'],
        camera_info_topic=topics['camera_info'], detections_topic=topics['detections'],
        poses_topic=topics['marker_poses'], debug_image_topic=topics['debug_image'])
    detector['axis_length'] = float(detector['axis_length'])
    nodes.extend([
        Node(package='truss_alignment', executable='detector', output='screen', parameters=[common, detector]),
        Node(package='truss_alignment', executable='alignment_preview', output='screen',
             parameters=[dict(common, config_path=path)]),
    ])
    actions = [SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', c['dds_profile'])] if c['dds_profile'] else []
    actions += [RegisterEventHandler(OnProcessExit(target_action=n,
        on_exit=[EmitEvent(event=Shutdown(reason='Truss preview component exited'))])) for n in nodes]
    return actions+nodes


def generate_launch_description():
    default = str(Path(get_package_share_directory('truss_alignment'))/'config/truss_alignment.yaml')
    return LaunchDescription([DeclareLaunchArgument('config', default_value=default),
                              OpaqueFunction(function=launch_nodes)])
