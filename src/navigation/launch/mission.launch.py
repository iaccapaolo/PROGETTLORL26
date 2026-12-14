"""Tutta la missione con un solo launch (fase 5): simulazione, controllo del braccio, visione, navigazione,
allineamento, coordinatore.

Struttura di navigation.launch.py (da fra2mo_navigation.launch.py del pacchetto del corso ros2_fra2mo): si includono i
launch file esistenti, il nodo di allineamento e il coordinatore partono come nodi.
La navigazione parte nav_delay secondi dopo la simulazione, quando il robot è in Gazebo e la simulazione è in corso.
Default: SLAM e posa del muro dall'immagine di profondità (use_slam true, wall_detection depth).
Con use_slam true la navigazione costruisce la mappa mentre si muove (fase 6); senza mappa salvata il coordinatore
riconosce il passaggio bloccato dalla scansione e dalla telecamera (obstacle_check sensors).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_dir = FindPackageShare('husky_ur_navigation')

    world = LaunchConfiguration('world')
    rviz = LaunchConfiguration('rviz')
    mission = LaunchConfiguration('mission')
    nav_delay = LaunchConfiguration('nav_delay')
    use_slam = LaunchConfiguration('use_slam')
    remove_walls = LaunchConfiguration('remove_walls')

    declared_arguments = [
        DeclareLaunchArgument('world', default_value='arena', description='World: arena, office, office_test, warehouse or wall'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('mission', default_value='true',
                              description='Start the mission coordinator; false: all the nodes, steps by hand'),
        DeclareLaunchArgument('nav_delay', default_value='15.0',
                              description='Seconds between the simulation and the navigation'),
        DeclareLaunchArgument('use_slam', default_value='true',
                              description='Navigation without a prior map (SLAM and Nav2, default); false: saved map and AMCL. '
                                          'Not named slam: nav2_bringup declares an argument slam'),
        DeclareLaunchArgument('remove_walls', default_value='false',
                              description='With use_slam: remove the movable wall (test of the navigation alone)'),
        DeclareLaunchArgument('goal_x', default_value='6.0', description='Final goal x in the map frame (m)'),
        DeclareLaunchArgument('goal_y', default_value='0.0', description='Final goal y in the map frame (m)'),
        DeclareLaunchArgument('wall_detection', default_value='depth',
                              description='Source of the wall pose for the grasp: depth (markerless, default) or aruco'),
    ]

    # simulazione, controllo del braccio, rilevamento del muro (profondità, o ArUco con wall_detection aruco), nodo di
    # presa. In un gruppo scoped: gli argomenti dichiarati da simulation.launch.py (params_file = arm_params.yaml, ...)
    # restano lì e non arrivano al launch della navigazione, che dichiara un argomento con lo stesso nome
    simulation = GroupAction(
        scoped=True,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('husky_ur_control'), 'launch', 'simulation.launch.py'])),
            launch_arguments={'world': world, 'wall_detection': LaunchConfiguration('wall_detection')}.items(),
        )],
    )

    # navigazione: mappa salvata e AMCL, oppure SLAM (use_slam); inoltro dei comandi, RViz
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([nav_dir, 'launch', 'navigation.launch.py'])),
        launch_arguments={
            'use_slam': use_slam,
            'world': world,
            'remove_walls': remove_walls,
            'rviz': rviz,
            'params_file': PathJoinSubstitution([nav_dir, 'config', 'navigation.yaml']),
        }.items(),
    )

    laser_align = Node(
        package='husky_ur_navigation',
        executable='laser_align_node',
        parameters=[{'use_sim_time': True}],
        # topic relativi del nodo: comandi all'ingresso di allineamento di twist_mux, lidar anteriore
        remappings=[('cmd_vel', '/platform/cmd_vel_align'),
                    ('scan', '/platform/scan')],
        output='screen',
    )

    coordinator = Node(
        package='husky_ur_navigation',
        executable='mission_coordinator.py',
        parameters=[PathJoinSubstitution([nav_dir, 'config', 'mission.yaml']),
                    {'use_sim_time': True,
                     'goal_x': LaunchConfiguration('goal_x'),
                     'goal_y': LaunchConfiguration('goal_y'),
                     # mappa salvata: ostacolo fuori dalla mappa; SLAM (niente mappa statica): muro visto dalla telecamera
                     'obstacle_check': PythonExpression(["'sensors' if '", use_slam, "' == 'true' else 'map'"])}],
        condition=IfCondition(mission),
        output='screen',
    )

    # navigazione e nodi della missione, quando il robot è nella simulazione in corso
    delayed = TimerAction(period=nav_delay, actions=[navigation, laser_align, coordinator])

    return LaunchDescription(declared_arguments + [simulation, delayed])