from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from sfm_bringup.profile import component_plan, load_profile


def generate_launch_description():
    default_profile = str(Path(get_package_share_directory('sfm_bringup'), 'profiles', 'generic_rgbd.yaml'))

    def start(context):
        value = lambda name: LaunchConfiguration(name).perform(context)
        profile = load_profile(value('profile'))
        overrides = {name: value(name) for name in ('device', 'model_path', 'output_dir') if value(name)}
        if value('semantic_bundle'):
            overrides.update(use_gpu_semantics=True, semantic_bundle=value('semantic_bundle'), device='cuda')
        if value('depth_bundle'):
            overrides.update(use_gpu_depth=True,depth_bundle=value('depth_bundle'),device='cuda')
        components = [ComposableNode(package=c['package'], plugin=c['plugin'], name=c['name'],
                                     namespace=c['namespace'], parameters=[c['parameters']],
                                     remappings=[tuple(pair) for pair in c['remappings']],
                                     extra_arguments=[{'use_intra_process_comms': True}])
                      for c in component_plan(profile, value('params_file') or None, overrides,
                                              value('use_sim_time').lower() == 'true')]
        return [ComposableNodeContainer(name=value('container_name'), namespace='',
                    package='rclcpp_components', executable='component_container_mt',
                    output='screen', composable_node_descriptions=components)]

    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value=default_profile),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('device', default_value=''),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('semantic_bundle', default_value=''),
        DeclareLaunchArgument('depth_bundle',default_value=''),
        DeclareLaunchArgument('output_dir', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('container_name', default_value='sfm_container'),
        OpaqueFunction(function=start),
    ])
