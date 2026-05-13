import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Due to WSL, we force software rendering.
    os.environ['LIBGL_ALWAYS_SOFTWARE'] = '1'
    os.environ['GALLIUM_DRIVER'] = 'llvmpipe'

    # 1. We locate the map description (YAML) file.
    pkg_dir = get_package_share_directory('omron_integration')
    map_yaml_file = os.path.join(pkg_dir, 'maps', 'terkep.yaml')
    rviz_config = os.path.join(pkg_dir, 'config', 'config.rviz')

    # 2. Map Server node (this loads the map image)
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': map_yaml_file}]
    )

    # 3. Lifecycle Manager (This activates the map)
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{'autostart': True},
                    {'node_names': ['map_server']}]
    )

    # 4. Omron Bridge code
    bridge_node = Node(
        package='omron_integration',
        executable='bridge_node',
        name='omron_full_bridge',
        namespace='ld_90x',
        output='screen'
    )

    # 5. RViz display
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_display',
        output='log',
        arguments=['-d', rviz_config]

    )


    return LaunchDescription([
        map_server,
        lifecycle_manager,
        bridge_node,
        rviz_node
    ])