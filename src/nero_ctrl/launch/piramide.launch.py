"""
nero_ctrl — piramide.launch.py   (agarrar cubos en movimiento y armar una piramide)
===================================================================================
Misma estructura que parte_t2_2.launch.py, pero con piramide_node (sin CBF).

real:=false (default) — simulacion
  1. MuJoCo con la cinta y 6 cubos que se ponen de a uno (mujoco_piramide_bridge.py) + RViz
  2. main_node + can_module          (nero_can_ctrl.launch.py mode:=sim)
  3. piramide_node                   (TrackingIK + maquina de estados)

real:=true — brazo fisico + sensor ultrasonico
  1. agx_arm_ctrl por CAN + main_node + can_module   (nero_can_ctrl.launch.py mode:=real)
  2. serial_connection -> depth_sensor -> cube_from_distance   (Arduino -> cube/pose)
  3. piramide_node estimator:=robust

MARCO: todo en base_link. La mesa es z = z_mesa (real: 0, el robot esta apernado a la mesa).
En la simulacion base_link esta 1.3 cm sobre el piso (placa de la base en nero_arm.xml), asi
que ahi la mesa queda en z = -0.013 y la banda en 0.064 - 0.013 = 0.051.
Los destinos de la piramide son los de piramide_node.DESTINOS (z sobre la mesa).

MONTAJE DEL LABORATORIO (medido en la Tarea 2): cinta de 79 cm, centro a 34 cm del eje de la
base (cinta_x = -0.34), banda a 6.5 cm (cinta_z = 0.065), a lo largo de y, el cubo avanza
hacia +y (cube_dir = +1), sensor 5 cm antes del borde de entrada (sensor_offset = 0.445).
La simulacion usa la misma geometria.

Ejemplos:
  ros2 launch nero_ctrl piramide.launch.py                          # simulacion (piramide)
  ros2 launch nero_ctrl piramide.launch.py figura:=torre            # torre
  ros2 launch nero_ctrl piramide.launch.py manual_spawn:=true       # cubos a mano:
      ros2 topic pub --once /cube/spawn std_msgs/msg/Empty "{}"
  ros2 launch nero_ctrl piramide.launch.py real:=true prueba_seco:=true z_offset:=0.03   # 1a prueba
  ros2 launch nero_ctrl piramide.launch.py real:=true
  ros2 launch nero_ctrl piramide.launch.py real:=true figura:=torre close_lead:=0.30 intercept_s:=0.10

En otra terminal:
  ros2 topic echo /piramide/estado
  ros2 topic echo /depth_sensor/distance_cm        # (real) lecturas crudas del sensor
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_BASE_Z = 0.013      # altura de base_link sobre el piso en la escena (nero_arm.xml)
SIM_BELT_TOP = 0.068    # superficie de la banda en cinta.xml (marco de la cinta)

# (simulacion, real). Vacio en la linea de comando = este valor.
MODE_DEFAULTS = {
    'cinta_x':       ('-0.34', '-0.34'),
    'cinta_z':       (f'{SIM_BELT_TOP - SIM_BASE_Z:.3f}', '0.065'),
    'z_mesa':        (f'{-SIM_BASE_Z:.3f}', '0.0'),
    'cube_dir':      ('1', '1'),
    'sensor_offset': ('0.445', '0.445'),
    'cube_speed':    ('0.07', '0.0'),
    'estimator':     ('simple', 'robust'),
    'dq_max':        ('0.08', '0.04'),
    'joint_speed':   ('0.6', '0.41'),
    'move_speed':    ('0.10', '0.08'),
    'slow_speed':    ('0.03', '0.025'),
    'close_lead':    ('0.10', '0.15'),
}


def _vec3(text, name):
    v = yaml.safe_load(text if text.strip().startswith('[') else f'[{text}]')
    v = [float(x) for x in v]
    if len(v) != 3:
        raise ValueError(f'{name} necesita 3 valores, llego: {text}')
    return v


def launch_setup(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    real = arg('real') == 'true'

    def mode_arg(name):
        value = arg(name).strip()
        return value if value else MODE_DEFAULTS[name][1 if real else 0]

    start_delay = float(arg('start_delay'))
    cube_size = float(arg('cube_size'))
    cinta_x, cinta_y = float(mode_arg('cinta_x')), float(arg('cinta_y'))
    cinta_yaw = float(arg('cinta_yaw'))
    cinta_z = float(mode_arg('cinta_z'))
    cube_dir = float(mode_arg('cube_dir'))
    intercept_s = float(arg('intercept_s'))
    u = [cube_dir * math.cos(cinta_yaw), cube_dir * math.sin(cinta_yaw), 0.0]

    # Sensor aguas arriba (extremo por donde entra el cubo), a la altura del centro del cubo.
    off = float(mode_arg('sensor_offset'))
    sensor_txt = arg('sensor_xyz').strip()
    sensor_xyz = (_vec3(sensor_txt, 'sensor_xyz') if sensor_txt else
                  [cinta_x - off * u[0], cinta_y - off * u[1], cinta_z + cube_size / 2.0])
    sdir_txt = arg('sensor_dir').strip()
    sensor_dir = _vec3(sdir_txt, 'sensor_dir') if sdir_txt else u
    # Lecturas mas lejanas que esto se ignoran: el brazo esperando en la intercepcion
    # queda dentro del haz y NO debe confundirse con un cubo.
    max_txt = arg('sensor_max_cm').strip()
    if max_txt:
        sensor_max_cm = float(max_txt)
    else:
        s_int = off + intercept_s
        sensor_max_cm = min(75.0, 100.0 * (s_int - cube_size - 0.03))

    if real:
        core = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('nero_ctrl'), 'launch', 'nero_can_ctrl.launch.py')),
            launch_arguments={'mode': 'real', 'can_port': arg('can_port')}.items(),
        )
        sensor_nodes = [
            Node(package='arduino_nodes', executable='serial_connection',
                 name='arduino_serial_node', output='screen',
                 parameters=[{'port': arg('serial_port'), 'baudrate': int(arg('baudrate'))}]),
            Node(package='nero_ctrl', executable='depth_sensor',
                 name='depth_sensor_node', output='screen'),
            Node(package='nero_ctrl', executable='cube_from_distance',
                 name='cube_from_distance_node', output='screen',
                 parameters=[{'sensor_xyz': sensor_xyz, 'sensor_dir': sensor_dir,
                              'cube_size': cube_size, 'max_cm': sensor_max_cm,
                              'min_cm': float(arg('sensor_min_cm'))}]),
        ]
    else:
        script = os.path.join(get_package_share_directory('agx_arm_description'),
                              'scripts', 'mujoco_piramide_bridge.py')
        viewer_args = [
            '--cinta-pos', str(cinta_x), str(cinta_y), '0.0',
            '--cinta-yaw', str(cinta_yaw),
            '--cube-size', str(cube_size),
            '--cube-speed', str(float(mode_arg('cube_speed'))),
            '--cube-dir', str(cube_dir),
            '--first-spawn', arg('first_spawn'),
            '--spawn-gap', arg('spawn_gap'),
        ]
        if arg('manual_spawn') == 'true':
            viewer_args.append('--manual-spawn')
        if arg('headless') == 'true':
            viewer_args.append('--headless')
        core = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('nero_ctrl'), 'launch', 'nero_can_ctrl.launch.py')),
            launch_arguments={
                'mode': 'sim',
                'scene': 'scene_nero_arm.xml',
                'rviz': arg('rviz'),
                'start_delay': str(start_delay),
                'viewer_script': script,
                'viewer_args': ' '.join(viewer_args),
            }.items(),
        )
        sensor_nodes = []

    node = Node(
        package='nero_ctrl', executable='piramide_node', name='piramide_node', output='screen',
        parameters=[{
            'figura': arg('figura'),
            'z_mesa': float(mode_arg('z_mesa')),
            'z_offset': float(arg('z_offset')),
            'prueba_seco': arg('prueba_seco') == 'true',
            'pausa_s': float(arg('pausa_s')),
            'tool_yaw_deg': float(arg('tool_yaw_deg')),
            'cinta_x': cinta_x, 'cinta_y': cinta_y, 'cinta_yaw': cinta_yaw, 'cinta_z': cinta_z,
            'cube_dir': cube_dir, 'cube_size': cube_size,
            'intercept_s': intercept_s,
            'freeze_dist': float(arg('freeze_dist')),
            'cube_speed': float(mode_arg('cube_speed')),
            'close_lead': float(mode_arg('close_lead')),
            'follow_close': arg('follow_close') == 'true',
            'dq_max': float(mode_arg('dq_max')),
            'joint_speed': float(mode_arg('joint_speed')),
            'move_speed': float(mode_arg('move_speed')),
            'slow_speed': float(mode_arg('slow_speed')),
            'estimator': mode_arg('estimator'),
            'sensor_xyz': sensor_xyz, 'sensor_dir': sensor_dir,
            'sensor_max_cm': sensor_max_cm,
        }],
    )
    return [core, *sensor_nodes, TimerAction(period=start_delay + 1.0, actions=[node])]


def generate_launch_description():
    def mode_dependent(name, description):
        sim, real = MODE_DEFAULTS[name]
        return DeclareLaunchArgument(name, default_value='',
                                     description=f'{description} (vacio: {sim} sim / {real} real)')

    return LaunchDescription([
        DeclareLaunchArgument('real', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('figura', default_value='piramide', choices=['piramide', 'torre'],
                              description='Que armar (destinos en piramide_node.FIGURAS)'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_delay', default_value='2.0'),
        # --- geometria ---
        mode_dependent('cinta_x', 'Centro de la cinta en x (m, base_link)'),
        DeclareLaunchArgument('cinta_y', default_value='0.0'),
        mode_dependent('cinta_z', 'Superficie de la banda (m, base_link)'),
        DeclareLaunchArgument('cinta_yaw', default_value='1.5708'),
        mode_dependent('cube_dir', 'Sentido del cubo a lo largo de la cinta (+1 / -1)'),
        mode_dependent('z_mesa', 'z de la mesa en base_link (m)'),
        DeclareLaunchArgument('prueba_seco', default_value='false', choices=['true', 'false'],
                              description='Recorrer agarre y destinos con pausas (sin cubos)'),
        DeclareLaunchArgument('pausa_s', default_value='4.0'),
        DeclareLaunchArgument('z_offset', default_value='0.0',
                              description='(real) correccion de altura sumada a todos los '
                                          'objetivos; calibrar en la prueba en seco'),
        DeclareLaunchArgument('cube_size', default_value='0.05'),
        DeclareLaunchArgument('tool_yaw_deg', default_value='-90.0',
                              description='Giro de la pinza; -90 = mordazas cierran '
                                          'perpendicular a la cinta (NO cambiar sin verificar)'),
        # --- agarre ---
        DeclareLaunchArgument('intercept_s', default_value='0.15',
                              description='Punto de espera: m desde el centro de la cinta, en '
                                          'el sentido del cubo'),
        DeclareLaunchArgument('freeze_dist', default_value='0.15',
                              description='A esta distancia se congela la velocidad del cubo'),
        mode_dependent('cube_speed', 'Velocidad nominal de la cinta (m/s); 0 = solo estimada'),
        mode_dependent('close_lead', 's antes de la llegada en que se cierra la pinza'),
        DeclareLaunchArgument('follow_close', default_value='false', choices=['true', 'false'],
                              description='Acompanar al cubo mientras cierran los dedos'),
        # --- movimiento ---
        mode_dependent('dq_max', 'Paso maximo por joint y por tick (rad, a 50 Hz)'),
        mode_dependent('joint_speed', 'Velocidad del movimiento inicial articular (rad/s)'),
        mode_dependent('move_speed', 'Velocidad cartesiana de traslado (m/s)'),
        mode_dependent('slow_speed', 'Velocidad de aproximacion / bajada final (m/s)'),
        # --- estimador / sensor ---
        mode_dependent('estimator', 'simple (ajuste lineal) o robust (CubeTracker)'),
        mode_dependent('sensor_offset', 'Centro de la cinta -> sensor (m), aguas arriba'),
        DeclareLaunchArgument('sensor_xyz', default_value=''),
        DeclareLaunchArgument('sensor_dir', default_value=''),
        DeclareLaunchArgument('sensor_min_cm', default_value='2.0'),
        DeclareLaunchArgument('sensor_max_cm', default_value='',
                              description='Vacio: hasta 3 cm antes del cubo en la intercepcion'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('baudrate', default_value='115200'),
        DeclareLaunchArgument('can_port', default_value='can0'),
        # --- simulacion ---
        DeclareLaunchArgument('manual_spawn', default_value='false', choices=['true', 'false'],
                              description='(sim) cubos solo con /cube/spawn'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false'],
                              description='(sim) sin ventana de MuJoCo'),
        DeclareLaunchArgument('first_spawn', default_value='12.0',
                              description='(sim) s antes del primer cubo'),
        DeclareLaunchArgument('spawn_gap', default_value='20.0',
                              description='(sim) s entre que la cinta queda vacia y el siguiente cubo'),
        OpaqueFunction(function=launch_setup),
    ])
