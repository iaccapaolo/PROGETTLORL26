"""Mappa salvata dell'arena con un solo launch: simulazione, SLAM, giro di mappatura su un percorso fisso,
salvataggio della mappa, chiusura.

1. simulazione dell'arena (simulation.launch.py: il braccio tiene la posa iniziale, la base è ferma nel punto di
   spawn);
2. dopo slam_delay secondi, quando il robot è nella simulazione in corso: slam.launch.py, che toglie i muri mobili
   (non devono finire nella mappa statica) e avvia slam_toolbox, e map_arena.py, che porta la base in giro per
   l'arena;
3. se il giro di mappatura riesce, map_saver_cli salva la mappa e il launch si chiude. Se fallisce, non si salva
   niente.
Di default la mappa sovrascrive maps/arena.pgm e arena.yaml nella cartella dei sorgenti del pacchetto (non in quella
di install, dove andrebbe persa alla build successiva): per installarla si ricompila husky_ur_navigation.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def source_map_path():
    """<workspace>/src/navigation/maps/arena, a partire dalla cartella di install <workspace>/install/<pkg>/share/<pkg>."""
    share = get_package_share_directory('husky_ur_navigation')
    workspace = os.path.abspath(os.path.join(share, '..', '..', '..', '..'))
    maps = os.path.join(workspace, 'src', 'navigation', 'maps')
    return os.path.join(maps if os.path.isdir(maps) else os.getcwd(), 'arena')


def generate_launch_description():
    nav_dir = FindPackageShare('husky_ur_navigation')

    declared_arguments = [
        DeclareLaunchArgument('map', default_value=source_map_path(),
                              description='Saved map, path without extension (.pgm and .yaml are added)'),
        DeclareLaunchArgument('slam_delay', default_value='15.0',
                              description='Seconds between the simulation and SLAM with the mapping drive'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz with the SLAM view'),
    ]

    # simulazione dell'arena con il controllo del braccio. In un gruppo scoped: i suoi argomenti non arrivano al launch dello SLAM
    simulation = GroupAction(
        scoped=True,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('husky_ur_control'), 'launch', 'simulation.launch.py'])),
            launch_arguments={'world': 'arena'}.items(),
        )],
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([nav_dir, 'launch', 'slam.launch.py'])),
        launch_arguments={'world': 'arena', 'remove_walls': 'true', 'rviz': LaunchConfiguration('rviz')}.items(),
    )

    mapper = Node(
        package='husky_ur_navigation',
        executable='map_arena.py',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    save_map = ExecuteProcess(
        cmd=['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', LaunchConfiguration('map'),
             '--ros-args', '-p', 'save_map_timeout:=10.0', '-p', 'use_sim_time:=true'],
        output='screen',
    )

    def after_mapping(event, context):
        if event.returncode == 0:
            return [LogInfo(msg='Mapping drive completed: saving the map'), save_map]
        return [LogInfo(msg='Mapping drive failed: map not saved'), EmitEvent(event=Shutdown(reason='mapping drive failed'))]

    return LaunchDescription(declared_arguments + [
        simulation,
        TimerAction(period=LaunchConfiguration('slam_delay'), actions=[slam, mapper]),
        RegisterEventHandler(OnProcessExit(target_action=mapper, on_exit=after_mapping)),
        RegisterEventHandler(OnProcessExit(
            target_action=save_map,
            on_exit=[LogInfo(msg=['Map saved in ', LaunchConfiguration('map'), '.pgm/.yaml']),
                     EmitEvent(event=Shutdown(reason='map saved'))])),
    ])
