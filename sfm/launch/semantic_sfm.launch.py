from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
import os


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('sfm'), 'config', 'default.yaml')
    args = [
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('container_name', default_value='sfm_container'),
    ]
    parameters = [LaunchConfiguration('params_file'), {
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
    }]
    overrides = {}
    for name in ('rgb_topic', 'depth_topic', 'camera_topic', 'odom_topic', 'model_path',
                 'device', 'output_dir'):
        # Optional CLI overrides are added only when supplied, preserving YAML values.
        args.append(DeclareLaunchArgument(name, default_value=''))
    from launch.actions import OpaqueFunction

    def mapper(context):
        for name in ('rgb_topic', 'depth_topic', 'camera_topic', 'odom_topic', 'model_path',
                     'device', 'output_dir'):
            value = LaunchConfiguration(name).perform(context)
            if value:
                overrides[name] = value
        return [ComposableNodeContainer(name=LaunchConfiguration('container_name'), namespace='',
                    package='rclcpp_components', executable='component_container_mt', output='screen',
                    composable_node_descriptions=[ComposableNode(package='sfm',
                        plugin='sfm::SemanticSfm', name='structure_from_motion',
                        parameters=parameters + [overrides],
                        extra_arguments=[{'use_intra_process_comms': True}])])]

    return LaunchDescription(args + [OpaqueFunction(function=mapper)])
