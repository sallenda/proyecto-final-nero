"""
nero_ctrl — parte_t2_2.launch.py   (Tarea 2.2: recorrer la cinta contra el cubo y esquivarlo)
===========================================================================================
Igual que parte_t2.launch.py (Tarea 2.1), pero el controlador nominal ya no es un punto
fijo: pinch_site recorre la cinta a z constante en sentido CONTRARIO al cubo, y el filtro
CBF lo desvia cuando se cruzan.

  1. Simulador MuJoCo con la cinta y el cubo (mujoco_cinta_bridge.py), + RViz.
  2. main_node + can_module          (nero_can_ctrl.launch.py mode:=sim)
  3. cbf_control_node sweep:=true    (TrackingIK sobre una trayectoria + filtro CBF)

Ciclo del brazo (se ve en el log como "Barrido: ..."):
  inicio  : va al extremo de partida (hover - half_travel en el sentido del brazo) y,
            con sync_cube:=true, espera a que el cubo venga avanzando hacia el.
  barrido : avanza a arm_speed contra el cubo; la CBF lo hace esquivar al cruzarse.
  final   : se queda en el otro extremo hasta que el cubo reinicia la cinta.
  vuelta  : regresa al inicio a return_speed.

Ejemplos:
  ros2 launch nero_ctrl parte_t2_2.launch.py
  ros2 launch nero_ctrl parte_t2_2.launch.py use_cbf:=false        # comparar sin filtro
  ros2 launch nero_ctrl parte_t2_2.launch.py arm_speed:=0.06 cube_speed:=0.05
  ros2 launch nero_ctrl parte_t2_2.launch.py half_travel:=0.15 sync_cube:=false

En otra terminal:
  ros2 topic echo /cbf/min_distance_measured
  ros2 topic echo /cbf/active
  ros2 topic pub --once /conveyor/speed std_msgs/msg/Float64 "{data: 0.05}"
  ros2 topic pub --once /cube/reset std_msgs/msg/Empty "{}"
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Altura de espera de pinch_site: 26 mm sobre la cara superior de un cubo de 5 cm
# (centro en z=0.089). La CBF exige ~0.192 con el cubo debajo -> el brazo sube ~5 cm.
HOVER_Z = 0.1


def launch_setup(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    script = os.path.join(get_package_share_directory('agx_arm_description'),
                          'scripts', 'mujoco_cinta_bridge.py')
    viewer_args = ' '.join([
        '--cinta-pos', arg('cinta_x'), arg('cinta_y'), '0.0',
        '--cinta-yaw', arg('cinta_yaw'),
        '--cube-size', arg('cube_size'),
        '--cube-speed', arg('cube_speed'),
        '--cube-dir', arg('cube_dir'),
        '--cube-start-delay', arg('cube_start_delay'),
    ])
    start_delay = float(arg('start_delay'))

    sim_and_core = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nero_ctrl'), 'launch', 'nero_can_ctrl.launch.py')
        ),
        launch_arguments={
            'mode': 'sim',
            'scene': 'scene_nero_arm.xml',
            'rviz': arg('rviz'),
            'start_delay': str(start_delay),
            'viewer_script': script,
            'viewer_args': viewer_args,
        }.items(),
    )

    # hover_xyz: "[x, y, z]" (o "x,y,z"); vacio -> sobre el centro de la cinta a z = HOVER_Z
    hover_txt = arg('hover_xyz').strip()
    if hover_txt:
        hover = yaml.safe_load(hover_txt if hover_txt.startswith('[') else f'[{hover_txt}]')
        hover = [float(v) for v in hover]
        if len(hover) != 3:
            raise ValueError(f'hover_xyz necesita 3 valores, llego: {hover_txt}')
    else:
        hover = [float(arg('cinta_x')), float(arg('cinta_y')), HOVER_Z]

    cbf_node = Node(
        package='nero_ctrl', executable='cbf_control_node', name='cbf_control_node',
        output='screen',
        # RViz (default.rviz) ya muestra /parte2/markers; el interceptor no corre aqui.
        remappings=[('cbf/markers', 'parte2/markers')],
        parameters=[{
            'use_cbf': arg('use_cbf') == 'true',
            'alpha': float(arg('alpha')),
            'margin': float(arg('margin')),
            'cube_size': float(arg('cube_size')),
            'hover_xyz': hover,
            'sweep': True,
            'arm_speed': float(arg('arm_speed')),
            'return_speed': float(arg('return_speed')),
            'half_travel': float(arg('half_travel')),
            'belt_yaw': float(arg('cinta_yaw')),
            'cube_dir': float(arg('cube_dir')),
            'sync_cube': arg('sync_cube') == 'true',
            'max_lead': float(arg('max_lead')),
        }],
    )

    return [
        sim_and_core,
        TimerAction(period=start_delay + 1.0, actions=[cbf_node]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_cbf', default_value='true', choices=['true', 'false'],
                              description='Filtrar el comando con la CBF (false = solo nominal)'),
        DeclareLaunchArgument('alpha', default_value='1.0', description='Ganancia de la CBF'),
        DeclareLaunchArgument('margin', default_value='0.03', description='Margen de seguridad (m)'),
        DeclareLaunchArgument('hover_xyz', default_value='',
                              description='Punto fijo de pinch_site "[x, y, z]" (vacio: [cinta_x, cinta_y, 0.14])'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_delay', default_value='2.0',
                              description='Espera (s) antes de lanzar los nodos de control'),
        DeclareLaunchArgument('cinta_x', default_value='-0.45'),
        DeclareLaunchArgument('cinta_y', default_value='0.0'),
        DeclareLaunchArgument('cinta_yaw', default_value='1.5708',
                              description='Giro de la cinta (rad); 1.5708 = a lo largo del eje y'),
        DeclareLaunchArgument('cube_size', default_value='0.05',
                              description='Arista del cubo (m): simulador y filtro'),
        DeclareLaunchArgument('cube_speed', default_value='0.05', description='Velocidad del cubo (m/s)'),
        DeclareLaunchArgument('cube_dir', default_value='-1', choices=['-1', '1'],
                              description='Sentido del cubo sobre la banda'),
        DeclareLaunchArgument('cube_start_delay', default_value='8.0',
                              description='Segundos que el cubo espera antes de partir'),
        DeclareLaunchArgument('arm_speed', default_value='0.04',
                              description='Velocidad (m/s) del brazo contra el cubo'),
        DeclareLaunchArgument('return_speed', default_value='0.08',
                              description='Velocidad (m/s) de vuelta al extremo de partida'),
        DeclareLaunchArgument('half_travel', default_value='0.20',
                              description='Recorrido del brazo: +- (m) desde el centro de hover'),
        DeclareLaunchArgument('sync_cube', default_value='true', choices=['true', 'false'],
                              description='Partir el barrido solo cuando el cubo viene hacia el brazo'),
        DeclareLaunchArgument('max_lead', default_value='0.05',
                              description='Distancia max. (m) que el objetivo adelanta a la pinza'),
        OpaqueFunction(function=launch_setup),
    ])
