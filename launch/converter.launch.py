import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # 获取包的共享目录路径
    pkg_share = get_package_share_directory('data_processing_tool')

    # 声明launch参数
    bag_path_arg = DeclareLaunchArgument(
        'bag_path', 
        default_value='',
        description='Path to the ros2 bag file to process.'
    )
    
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=os.path.join(pkg_share, 'config', 'turtlebot3_params.yaml'),
        description='Path to the parameter YAML file.'
    )

    # 定义要启动的节点
    kitti_converter_node = Node(
        package='data_processing_tool',
        executable='kitti_converter',
        name='kitti_converter_node',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {'bag_path': LaunchConfiguration('bag_path')}
        ]
    )

    return LaunchDescription([
        bag_path_arg,
        config_file_arg,
        kitti_converter_node
    ])