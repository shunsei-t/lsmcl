from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    pkg_share = get_package_share_directory('lsmcl')
    map_file = os.path.join(pkg_share, 'map', 'map.csv')  # 例：mapフォルダ内にCSVを置く

    lsmcl = Node(
        package='lsmcl',
        executable='lsmcl_node',
        name='lsmcl',
        output='screen',
        parameters=[
            {'map_file': map_file},
            {'num_particles': 1000},
            {'init_x': 0.0},
            {'init_y': 0.0},
            {'init_yaw': 0.0},
            {'sigma_pos': 0.2},
            {'sigma_yaw': 0.1},
            {'step': 10},
            {'base_tf_frame': 'odom'},

            {"use_sim_time": True}   # gazeboでシミュレーションをする場合必要
        ],
        # remappings=[
        #     ('/scan', '/scan'),
        #     ('/initialpose', '/initialpose')
        # ]
    )

    rviz_config = os.path.join(pkg_share, 'rviz', 'rviz.rviz')
    rviz = Node(
        namespace='rviz2',
        package='rviz2',
        executable='rviz2',
        arguments=['-d',rviz_config]
    )

    return LaunchDescription([
        lsmcl,
        rviz
    ])
