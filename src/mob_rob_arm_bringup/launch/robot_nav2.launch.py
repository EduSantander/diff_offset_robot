import os
import re
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, OpaqueFunction
from launch_ros.actions import Node
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PythonExpression, PathJoinSubstitution
from launch.conditions import IfCondition
import xacro
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetParameter


def generate_launch_description():
    desc_share = get_package_share_directory('mob_rob_arm_description')
    pkg_share = get_package_share_directory('mob_rob_arm_bringup')
    # Gazebo Classic resuelve model://mob_rob_arm_description/... usando GAZEBO_MODEL_PATH
    ur_share = get_package_share_directory('ur_description')
    os.environ['GAZEBO_MODEL_PATH'] = os.pathsep.join(p for p in [os.path.dirname(desc_share), os.path.dirname(ur_share), os.environ.get('GAZEBO_MODEL_PATH', '')] if p)
    # Evita esperar la base de modelos en línea
    os.environ['GAZEBO_MODEL_DATABASE_URI'] = ''
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_mode = LaunchConfiguration('slam_mode')
    map_file = LaunchConfiguration('map_file')
    world = LaunchConfiguration('world')

    # Carpeta de mapas: src/mob_rob_arm_bringup/maps/<mundo>/<mundo>.{posegraph,data,pgm,yaml}.
    # Se resuelve al codigo fuente (via el symlink de --symlink-install) para que un mapa recien
    # guardado con scripts/save_map.sh se use sin recompilar.
    maps_dir = os.path.join(os.path.dirname(os.path.dirname(
        os.path.realpath(os.path.join(pkg_share, 'config', 'nav2_params.yaml')))), 'maps')

    # Rutas
    xacro_file = os.path.join(desc_share, 'urdf', 'mob_rob_arm.urdf.xacro')
    rviz_config_file = os.path.join(pkg_share, 'config', 'robot_config.rviz')
    slam_params_file = os.path.join(pkg_share, 'config', 'mapper_params_online_sync.yaml')
    world_file = PathJoinSubstitution([pkg_share, 'worlds', [world, '.world']])
    nav2_params_file = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    geometry_file = os.path.join(pkg_share, 'config', 'geometry.yaml')
    whole_body_file = os.path.join(pkg_share, 'config', 'whole_body.yaml')
    filter_file = os.path.join(pkg_share, 'config', 'scan_self_filter.yaml')

    # Procesar XACRO (use_arm:=false lanza el robot sin brazo ni columna)
    controllers_file = os.path.join(pkg_share, 'config', 'controllers.yaml')
    use_arm = LaunchConfiguration('use_arm')

    def urdf(**mappings):
        doc = xacro.process_file(xacro_file, mappings=mappings)
        # Fix conocido de gazebo_ros2_control: quitar comentarios XML
        return re.sub(r'<!--.*?-->', '', doc.toxml(), flags=re.DOTALL)

    def make_robot_nodes(context):
        arm = use_arm.perform(context)
        nodes = [
            # Modelo completo (con brazo si use_arm): TF y RViz
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'use_sim_time': use_sim_time,
                              'robot_description': urdf(use_arm=arm)}],
                 output='screen'),
            # Modelo que va a Gazebo: solo la base (sin brazo). Gazebo y gazebo_ros2_control lo
            # leen de aqui; sus TF/joint_states se desvian para no duplicar los del de arriba.
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 name='gazebo_description_publisher',
                 parameters=[{'use_sim_time': use_sim_time,
                              'robot_description': urdf(use_arm='false', use_gazebo='true',
                                                        controllers_file=controllers_file,
                                                        gazebo_description_node='gazebo_description_publisher')}],
                 remappings=[('robot_description', 'gazebo_robot_description'),
                             ('joint_states', 'gazebo_unused/joint_states'),
                             ('/tf', 'gazebo_unused/tf'), ('/tf_static', 'gazebo_unused/tf_static')],
                 output='log'),
        ]
        if arm == 'true':
            # Brazo UR10 y columna simulados sin fisica (mock_components)
            # Se renombra SOLO el nodo controller_manager (name= renombraria tambien a los
            # controladores que viven en el mismo proceso y no recibirian sus parametros).
            nodes.append(Node(package='controller_manager', executable='ros2_control_node',
                              parameters=[{'use_sim_time': use_sim_time,
                                           'robot_description': urdf(use_arm='true', mock_arm='true')},
                                          controllers_file],
                              arguments=['--ros-args', '-r', 'controller_manager:__node:=arm_controller_manager'],
                              output='screen'))
        return nodes

    # Gazebo, cargando el mundo elegido (worlds/<world>.world)
    gazebo = ExecuteProcess(
        cmd=['gazebo', '--verbose', world_file,
             '-s', 'libgazebo_ros_init.so',
             '-s', 'libgazebo_ros_factory.so',
             # /clock a 100 Hz (ver config/gazebo_params.yaml). Con '-p' Gazebo lo confunde con
             # su opcion de reproducir logs, por eso va en un archivo de parametros.
             '--ros-args', '--params-file', os.path.join(pkg_share, 'config', 'gazebo_params.yaml')],
        output='screen'
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation time'
    )

    declare_slam_mode_cmd = DeclareLaunchArgument(
        'slam_mode', default_value='localization',
        description='localization (usar tu mapa ya guardado, default) o mapping (mapear desde cero)'
    )

    declare_world_cmd = DeclareLaunchArgument(
        'world', default_value='almacen',
        description='Mundo de Gazebo en worlds/ (sin .world): almacen (16x12 m) o room_with_pillars (8x8 m)'
    )

    declare_map_file_cmd = DeclareLaunchArgument(
        'map_file', default_value=PathJoinSubstitution([maps_dir, world, world]),
        description='Ruta SIN extension al pose-graph (.posegraph + .data). Por defecto '
                    'maps/<world>/<world>. Solo se usa si slam_mode=localization'
    )

    declare_use_orient_cmd = DeclareLaunchArgument(
        'use_platform_orientation', default_value='true',
        description='false para teleoperar con /cmd_vel sin el controlador de orientacion'
    )

    declare_use_arm_cmd = DeclareLaunchArgument(
        'use_arm', default_value='true',
        description='false para lanzar sin brazo UR10 ni columna (no carga sus controladores)'
    )

    robot_nodes = OpaqueFunction(function=make_robot_nodes)

    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'gazebo_robot_description',
            '-entity', 'mob_rob_arm',
            # z de reposo de base_link: 0.067945 (eje de rueda) + 0.15875 (radio) = 0.2267,
            # menos ~1 mm de hundimiento del contacto. Se aparece ~4 mm por encima.
            '-x', '0.0', '-y', '0.0', '-z', '0.23'
        ],
        output='screen'
    )

    load_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen'
    )

    load_wheels = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['wheel_controller'],
        output='screen'
    )

    load_platform = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['platform_controller'],
        output='screen'
    )

    # Controladores del brazo y la columna en arm_controller_manager (sin fisica)
    load_arm = Node(package='controller_manager', executable='spawner',
                    arguments=['arm_joint_state_broadcaster', 'arm_controller', 'column_controller',
                               '-c', '/arm_controller_manager'],
                    output='screen', condition=IfCondition(use_arm))
    # Mando de velocidad de columna + brazo para el control con J_ext: se carga INACTIVO
    load_arm_velocity = Node(package='controller_manager', executable='spawner',
                             arguments=['arm_velocity_controller', '--inactive',
                                        '-c', '/arm_controller_manager'],
                             output='screen', condition=IfCondition(use_arm))

    controllers_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn,
            on_exit=[load_jsb, load_wheels, load_platform, load_arm, load_arm_velocity]
        )
    )

    kinematics_node = Node(
        package='kinematics_controller',
        executable='kinematics_node',
        parameters=[geometry_file,
                    {'use_sim_time': use_sim_time,
                    'publish_model_joint_states': False}],
        output='screen'
    )

    # NUEVO: control de orientacion de la plataforma, independiente
    # del chasis. Ver platform_orientation_controller.py
    platform_orientation_node = Node(
        package='kinematics_controller',
        executable='platform_orientation_controller',
        parameters=[geometry_file,
            {'use_sim_time': use_sim_time},
            {'Kp_theta_p': 1.5},
            {'max_phi_dot': 3.0},
        ],
        condition=IfCondition(LaunchConfiguration('use_platform_orientation')),
        output='screen'
    )

    # Control del efector en 6D con el jacobiano extendido (base + columna + brazo).
    # Objetivos en /ee_goal (ros2 run kinematics_controller ee_goal X Y Z R P Y).
    whole_body_node = Node(
        package='kinematics_controller',
        executable='whole_body_controller',
        parameters=[whole_body_file, {'use_sim_time': use_sim_time}],
        condition=IfCondition(use_arm),
        output='screen'
    )

    is_localization = PythonExpression(["'", slam_mode, "' == 'localization'"])
    is_mapping = PythonExpression(["'", slam_mode, "' == 'mapping'"])

    slam_toolbox_mapping_node = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_params_file,
            {'use_sim_time': use_sim_time, 'mode': 'mapping'}
        ],
        condition=IfCondition(is_mapping)
    )

    slam_toolbox_localization_node = Node(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_params_file,
            {
                'use_sim_time': use_sim_time,
                'mode': 'localization',
                'map_file_name': map_file,
                'map_start_pose': [0.0, 0.0, 0.0],
            }
        ],
        condition=IfCondition(is_localization)
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[nav2_params_file, {'use_sim_time': use_sim_time}]
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params_file, {'use_sim_time': use_sim_time}]
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[nav2_params_file, {'use_sim_time': use_sim_time}]
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[nav2_params_file, {'use_sim_time': use_sim_time}]
    )

    lifecycle_manager_navigation = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': [
                'controller_server',
                'planner_server',
                'behavior_server',
                'bt_navigator',
            ]
        }]
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}],
        output='log'
    )

    filter_a = Node(package='laser_filters', executable='scan_to_scan_filter_chain',
                    name='scan_filter_a', parameters=[filter_file],
                    remappings=[('scan', 'scan_a_raw'), ('scan_filtered', 'scan_a')],
                    output='screen')
    filter_b = Node(package='laser_filters', executable='scan_to_scan_filter_chain',
                    name='scan_filter_b', parameters=[filter_file],
                    remappings=[('scan', 'scan_b_raw'), ('scan_filtered', 'scan_b')],
                    output='screen')

    merger = Node(
        package='dual_laser_merger',
        executable='dual_laser_merger_node',
        name='dual_laser_merger',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'laser_1_topic': 'scan_a',
            'laser_2_topic': 'scan_b',
            'merged_scan_topic': 'scan',
            'target_frame': 'top_base_link',
            'tolerance': 0.20,
            'queue_size': 5,
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'angle_increment': 0.01745,
            'scan_time': 0.067,
            'range_min': 0.12,
            'range_max': 12.0,
            'min_height': 0.4,
            'max_height': 1.1,
            'use_inf': True,
        }],
    )

    return LaunchDescription([
        # 1. Parámetros globales
        SetParameter(name='use_sim_time', value=True),
        
        # 2. Declaración de argumentos (¡Siempre al principio!)
        declare_use_sim_time_cmd,
        declare_slam_mode_cmd,
        declare_world_cmd,
        declare_map_file_cmd,
        declare_use_orient_cmd,
        declare_use_arm_cmd,

        # 3. Nodos y procesos (ahora sí pueden leer los argumentos)
        filter_a,
        filter_b,
        merger,
        gazebo,
        robot_nodes,
        spawn,
        controllers_after_spawn,
        kinematics_node,
        platform_orientation_node,
        whole_body_node,
        slam_toolbox_mapping_node,
        slam_toolbox_localization_node,
        controller_server,
        planner_server,
        behavior_server,
        bt_navigator,
        lifecycle_manager_navigation,
        rviz2
    ])