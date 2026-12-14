"""Avvia la simulazione di Husky + UR5e con il controllo del braccio, il rilevamento del muro e il nodo di presa.
wall_detection depth (default): posa del muro dall'immagine di profondità (wall_detector_node); aruco: dal marker
ArUco (aruco_single, avviato solo in questa modalità)."""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression


def payload_from_sdf(world_file, model_name):
    """Massa, baricentro e inerzia di un modello del mondo, come carico della pinza.

    Il baricentro è espresso nel frame del grasp point: il grasp point tocca la sommità della
    piastra di presa e il suo asse z punta in basso, dentro l'oggetto. Si assume la piastra
    centrata sopra il baricentro e la pinza allineata agli assi dell'oggetto (inerzia diagonale).
    """
    model = ET.parse(world_file).getroot().find(f".//model[@name='{model_name}']")
    link = model.find('link')
    inertial = link.find('inertial')
    mass = float(inertial.find('mass').text)
    inertia = [float(inertial.find('inertia/' + k).text) for k in ('ixx', 'iyy', 'izz')]
    com_pose = inertial.find('pose')
    com_z = float(com_pose.text.split()[2]) if com_pose is not None else 0.0
    plate = link.find("visual[@name='grasp_plate']")
    plate_z = float(plate.find('pose').text.split()[2])
    plate_thickness = float(plate.find('geometry/box/size').text.split()[2])
    plate_top = plate_z + plate_thickness / 2
    return {'payload_mass': mass,
            'payload_com': [0.0, 0.0, plate_top - com_z],
            'payload_inertia': inertia}



def generate_launch_description():
    # il muro tenuto dalla pinza: i suoi dati dinamici si leggono dal file del modello
    wall_model = os.path.join(get_package_share_directory('husky_ur_description'), 'models', 'wall', 'model.sdf')
    payload = payload_from_sdf(wall_model, 'wall')


    # robot in Gazebo, con i suoi controller (al posto di iiwa.launch.py)
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('husky_ur_description'),
                'launch',
                'gazebo.launch.py',
            )
        ),
    )

    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=PathJoinSubstitution([
            FindPackageShare("husky_ur_control"),
            "config",
            "arm_params.yaml",
        ]),
        description="YAML with node parameters"
    )

    kdl_node = Node(
        package='husky_ur_control',
        executable='arm_control_node',
        output='screen',
        parameters=[
            LaunchConfiguration("params_file"),
            {'s_type': LaunchConfiguration('s_type'),
             'use_sim_time': True,
        },
        payload,
        ],
    )

    # rilevatore ArUco sulla telecamera del polso (parametri di single.launch.py di aruco_ros, con il nostro frame
    # e i nostri topic della telecamera): posa del marker 201 in arm_base_link. Solo con wall_detection aruco
    aruco_single_params = {
        'image_is_rectified': True,      # telecamera simulata, senza distorsione
        'marker_size': 0.08,             # lato del quadrato nero (m)
        'marker_id': 201,
        'reference_frame': 'arm_base_link',
        'camera_frame': 'arm_camera_optical_frame',
        'marker_frame': 'aruco_marker_frame',
        'corner_refinement': 'LINES',
        'use_sim_time': True,
    }

    aruco_single = Node(
        package='aruco_ros',
        executable='single',
        name='aruco_single',
        parameters=[aruco_single_params],
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('wall_detection'), "' == 'aruco'"])),
        remappings=[('/camera_info', '/arm/camera/camera_info'),
                    ('/image', '/arm/camera/image')],
        output='screen',
    )

    # rilevamento del muro senza marker dall'immagine di profondità della telecamera del polso (PCL)
    wall_detector = Node(
        package='husky_ur_control',
        executable='wall_detector_node',
        parameters=[{'use_sim_time': True}],
        remappings=[('depth_image', '/arm/camera/depth_image'),
                    ('color_image', '/arm/camera/image'),
                    ('camera_info', '/arm/camera/camera_info')],
        output='screen',
    )
    
    # passi di presa dalla posa del muro: dal marker ArUco (wall_detection aruco) o dall'immagine di profondità (depth)
    wall_grasp = Node(
        package='husky_ur_control',
        executable='wall_grasp_node',
        output='screen',
        parameters=[LaunchConfiguration("params_file"), {'use_sim_time': True}],
        remappings=[('wall_pose', PythonExpression([
            "'/aruco_single/pose' if '", LaunchConfiguration('wall_detection'),
            "' == 'aruco' else '/wall_detector/pose'"]))],
    )


    return LaunchDescription([
        DeclareLaunchArgument(
            's_type',
            default_value='trapezoidal',
            choices=['trapezoidal', 'cubic'],
            description='Trajectory time-scaling profile.',
        ),
        DeclareLaunchArgument(
            'wall_detection',
            default_value='depth',
            choices=['aruco', 'depth'],
            description='Source of the wall pose for the grasp: ArUco marker or depth image (markerless).',
        ),
        bringup,
        params_file_arg,
        kdl_node,
        aruco_single,
        wall_detector,
        wall_grasp,
    ])