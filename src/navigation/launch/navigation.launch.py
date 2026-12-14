"""Localizzazione e navigazione della base (da fra2mo_navigation.launch.py e fra2mo_explore.launch.py del pacchetto
del corso ros2_fra2mo).

use_slam false: navigazione sulla mappa salvata. bringup_launch.py di nav2_bringup avvia map_server e AMCL
(map -> odom) e i server di Nav2.
use_slam true (default): navigazione senza mappa a priori. slam.launch.py costruisce la mappa mentre la base si muove
e pubblica map -> odom al posto di map_server e AMCL, e navigation_launch.py di nav2_bringup avvia solo i server di
Nav2. Come in Basiri et al. (sez. 3.3) le costmap contengono solo quello che vede il lidar, senza la mappa come strato
statico, e il planner può attraversare lo spazio sconosciuto (allow_unknown). La mappa di slam_toolbox cresce solo
mentre la base si muove: come strato statico terrebbe il muro nel passaggio anche dopo la rimozione, fatta a base ferma.
In tutti e due i casi: inoltro dei comandi di Nav2 al controller della base e RViz.
Si avvia con la simulazione in corso (simulation.launch.py), poi si mandano i goal con "Nav2 Goal" in RViz.
L'argomento si chiama use_slam e non slam: bringup_launch.py dichiara un argomento slam, valutato come booleano Python,
e le configurazioni di launch arrivano ai launch file inclusi.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    nav_dir = FindPackageShare('husky_ur_navigation')
    nav2_launch_dir = PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch'])

    use_slam = LaunchConfiguration('use_slam')
    map_yaml_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')
    remove_walls = LaunchConfiguration('remove_walls')
    rviz = LaunchConfiguration('rviz')

    declared_arguments = [
        DeclareLaunchArgument('use_slam', default_value='true',
                              description='true (default): map built while navigating (SLAM); false: saved map and AMCL'),
        DeclareLaunchArgument('map', default_value=PathJoinSubstitution([nav_dir, 'maps', 'arena.yaml']),
                              description='Saved map (only with use_slam false)'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([nav_dir, 'config', 'navigation.yaml']),
                              description='Parameters of AMCL and Nav2'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation (Gazebo) clock'),
        DeclareLaunchArgument('world', default_value='arena',
                              description='Gazebo world, for the removal of the wall (only with use_slam true)'),
        DeclareLaunchArgument('remove_walls', default_value='false',
                              description='Remove the movable wall (only with use_slam true: test of the navigation alone)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz with the navigation view'),
    ]

    # mappa salvata: map_server, AMCL e i server di Nav2
    saved_map_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([nav2_launch_dir, 'bringup_launch.py'])),
        launch_arguments={'map': map_yaml_file, 'params_file': params_file, 'use_sim_time': use_sim_time}.items(),
        condition=UnlessCondition(use_slam),
    )

    # senza mappa a priori: il nostro SLAM (slam.launch.py, slam.yaml della fase 4) e i server di Nav2 senza map_server
    # e AMCL. Lo SLAM sta in un gruppo scoped: anche slam.launch.py dichiara un argomento rviz, e il valore dato qui non
    # deve arrivare al suo RViz
    slam = GroupAction(
        scoped=True,
        condition=IfCondition(use_slam),
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([nav_dir, 'launch', 'slam.launch.py'])),
            launch_arguments={'use_sim_time': use_sim_time, 'world': world, 'remove_walls': remove_walls,
                              'rviz': 'false'}.items(),
        )],
    )
    # costmap solo dal lidar: strati statici spenti; la costmap globale marca e libera fino alla portata del lidar
    # (10 m), quanto la mappa di slam_toolbox
    slam_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'local_costmap.local_costmap.ros__parameters.static_layer.enabled': 'False',
            'global_costmap.global_costmap.ros__parameters.static_layer.enabled': 'False',
            'global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.obstacle_max_range': '9.5',
            'global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.raytrace_max_range': '10.0',
        },
        convert_types=True)
    slam_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([nav2_launch_dir, 'navigation_launch.py'])),
        launch_arguments={'params_file': slam_params, 'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(use_slam),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', PathJoinSubstitution([nav_dir, 'rviz', 'navigation.rviz'])],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
        output='screen',
    )

    return LaunchDescription(declared_arguments + [
        saved_map_navigation,
        slam,
        slam_navigation,
        rviz_node,
    ])