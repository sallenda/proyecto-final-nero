"""
nero_ctrl — parte_t2_2.launch.py   (Tarea 2.2: recorrer la cinta contra el cubo y esquivarlo)
===========================================================================================
Igual que parte_t2.launch.py (Tarea 2.1), pero el controlador nominal ya no es un punto
fijo: pinch_site recorre la cinta a z constante en sentido CONTRARIO al cubo, y el filtro
CBF lo desvia cuando se cruzan.

real:=false (default) — simulacion
  1. Simulador MuJoCo con la cinta y el cubo (mujoco_cinta_bridge.py), + RViz.
  2. main_node + can_module          (nero_can_ctrl.launch.py mode:=sim)
  3. cbf_control_node sweep:=true    (TrackingIK sobre una trayectoria + filtro CBF)

real:=true — brazo fisico + sensor ultrasonico
  1. agx_arm_ctrl por CAN + main_node + can_module   (nero_can_ctrl.launch.py mode:=real)
  2. serial_connection -> depth_sensor -> cube_from_distance   (Arduino -> cube/pose)
  3. cbf_control_node sweep:=true estimator:=robust
     (CubeTracker: Kalman de velocidad constante sobre el haz del sensor; descarta lecturas
      raras y las del brazo tapando el haz, y sigue al cubo por prediccion mientras tanto)

Ciclo del brazo (se ve en el log como "Barrido: ..."):
  inicio  : va al extremo de partida (hover - half_travel en el sentido del brazo) y,
            con sync_cube:=true, espera a que el cubo venga hacia el (a mas de min_gap).
  barrido : avanza a arm_speed contra el cubo; la CBF lo hace esquivar al cruzarse.
  final   : se queda en el otro extremo hasta que el cubo ya no estorba la vuelta
            (paso el punto de partida, salio de la cinta, se perdio, o aparecio otro).
  vuelta  : regresa al inicio a return_speed.

MONTAJE DEL LABORATORIO: robot y cinta estan apernados, asi que con real:=true los valores
medidos ya estan en MODE_DEFAULTS (mas abajo) y no hay que pasarlos por comando:
  cinta de 79 cm, centro a 34 cm del eje de la base (28 cm desde su borde; cinta_x = -0.34),
  banda a 6.5 cm de altura
  (cinta_z = 0.065), orientada como en la simulacion (cinta_yaw = 1.5708) pero la banda avanza al reves
  (cube_dir = +1), y pinch_site 2 cm mas abajo que en la simulacion (hover_dz = 0.016),
  sensor 5 cm antes del borde por donde se pone el cubo (sensor_offset = 0.395 + 0.05).
Cualquiera de ellos se puede sobrescribir igual en la linea de comando.

PARAMETROS DE GEOMETRIA (todos en metros, en el marco base_link del brazo):
  cinta_x, cinta_y   centro de la cinta
  cinta_yaw          giro de la cinta en torno a z (rad); 1.5708 = cinta a lo largo de y
  cinta_z            altura de la superficie de la banda
  cube_dir           sentido del cubo: +1 / -1 a lo largo del eje de la cinta
                     (eje = [cos(cinta_yaw), sin(cinta_yaw), 0])
  sensor_offset      distancia del centro de la cinta al sensor, a lo largo de la cinta,
                     hacia el extremo por donde entra el cubo (si no se da sensor_xyz)
  sensor_xyz         posicion del sensor, a la altura del CENTRO del cubo. Debe ir AGUAS
                     ARRIBA (extremo por donde ENTRA el cubo): si va en el otro extremo el
                     brazo queda entre el sensor y el cubo y no lo deja ver.
  sensor_dir         hacia donde apunta el sensor (a lo largo de la cinta, hacia el brazo)
  sensor_max_cm      lecturas mayores se ignoran: poner MENOS que lo que mide el sensor
                     sin cubo (fondo / final de la cinta)
  cube_speed         velocidad de la cinta si se conoce (m/s); 0 = se estima

Ejemplos:
  ros2 launch nero_ctrl parte_t2_2.launch.py                       # simulacion
  ros2 launch nero_ctrl parte_t2_2.launch.py use_cbf:=false        # comparar sin filtro
  ros2 launch nero_ctrl parte_t2_2.launch.py estimator:=robust     # tracker en simulacion
  ros2 launch nero_ctrl parte_t2_2.launch.py real:=true            # robot del laboratorio
  ros2 launch nero_ctrl parte_t2_2.launch.py real:=true use_cbf:=false   # 1a prueba, sin cubo
  ros2 launch nero_ctrl parte_t2_2.launch.py real:=true sensor_max_cm:=70 serial_port:=/dev/ttyACM1

En otra terminal:
  ros2 topic echo /cbf/min_distance_measured
  ros2 topic echo /cbf/active
  ros2 topic echo /depth_sensor/distance_cm                        # (real) lecturas crudas
  ros2 topic pub --once /conveyor/speed std_msgs/msg/Float64 "{data: 0.05}"   # (sim)
  ros2 topic pub --once /cube/reset std_msgs/msg/Empty "{}"                    # (sim)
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

# Altura de espera de pinch_site sobre la superficie de la banda (hover_dz, en
# MODE_DEFAULTS). En la simulacion la banda esta en z=0.064 y el hover en z=0.1 (por
# debajo de la cara superior de un cubo de 5 cm: sin CBF el brazo choca; con CBF sube a
# ~0.19 al pasar el cubo). En el robot real el cubo pasaba justo por debajo -> 2 cm menos.

# Valores por defecto que dependen del modo: (simulacion, real). En el robot real se parte
# mas lento y con mas margen, y la geometria es la del montaje del laboratorio.
# Cualquiera se puede fijar a mano en la linea de comando.
MODE_DEFAULTS = {
    # --- montaje del laboratorio (robot y cinta apernados) ---
    'cinta_x':       ('-0.45', '-0.34'),   # centro de la cinta: 34 cm del eje de la base
    'cinta_z':       ('0.064', '0.065'),   # superficie de la banda: 6.5 cm
    'sensor_offset': ('0.40', '0.445'),    # 79 cm / 2 + 5 cm antes del borde
    'cube_dir':      ('-1', '1'),          # la banda real avanza al reves que la simulada
    'hover_dz':      ('0.036', '0.016'),   # pinch_site sobre la banda (real: 2 cm mas bajo)
    # --- control ---
    'margin':       ('0.03', '0.05'),
    'arm_speed':    ('0.04', '0.03'),
    'return_speed': ('0.15', '0.08'),
    'dq_max':       ('0.08', '0.03'),
    'cube_speed':   ('0.05', '0.0'),
    'estimator':    ('simple', 'robust'),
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
    cinta = [float(mode_arg('cinta_x')), float(arg('cinta_y'))]
    cinta_yaw = float(arg('cinta_yaw'))
    cinta_z = float(mode_arg('cinta_z'))
    belt_u = [math.cos(cinta_yaw), math.sin(cinta_yaw), 0.0]

    # hover_xyz explicito, o sobre el centro de la cinta a cinta_z + hover_dz
    hover_txt = arg('hover_xyz').strip()
    hover = (_vec3(hover_txt, 'hover_xyz') if hover_txt
             else [cinta[0], cinta[1], cinta_z + float(mode_arg('hover_dz'))])

    # Sensor: por defecto AGUAS ARRIBA (en el extremo por donde entra el cubo, a
    # sensor_offset del centro), a la altura del centro del cubo, apuntando en el sentido
    # en que avanza el cubo. Asi el cubo es lo mas cercano al sensor hasta que se cruza con el brazo; con el
    # sensor aguas abajo el brazo queda entre el sensor y el cubo y lo tapa todo el rato.
    cube_u = [float(mode_arg('cube_dir')) * c for c in belt_u]
    off = float(mode_arg('sensor_offset'))
    sensor_txt = arg('sensor_xyz').strip()
    sensor_xyz = (_vec3(sensor_txt, 'sensor_xyz') if sensor_txt else
                  [cinta[0] - off * cube_u[0], cinta[1] - off * cube_u[1],
                   cinta_z + cube_size / 2.0])
    sdir_txt = arg('sensor_dir').strip()
    sensor_dir = _vec3(sdir_txt, 'sensor_dir') if sdir_txt else cube_u
    sensor_max_cm = float(arg('sensor_max_cm'))

    if real:
        core = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('nero_ctrl'), 'launch',
                             'nero_can_ctrl.launch.py')),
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
                              'scripts', 'mujoco_cinta_bridge.py')
        viewer_args = ' '.join([
            '--cinta-pos', mode_arg('cinta_x'), arg('cinta_y'), '0.0',
            '--cinta-yaw', arg('cinta_yaw'),
            '--cube-size', arg('cube_size'),
            '--cube-speed', mode_arg('cube_speed'),
            '--cube-dir', mode_arg('cube_dir'),
            '--cube-start-delay', arg('cube_start_delay'),
        ])
        core = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('nero_ctrl'), 'launch',
                             'nero_can_ctrl.launch.py')),
            launch_arguments={
                'mode': 'sim',
                'scene': 'scene_nero_arm.xml',
                'rviz': arg('rviz'),
                'start_delay': str(start_delay),
                'viewer_script': script,
                'viewer_args': viewer_args,
            }.items(),
        )
        sensor_nodes = []

    cbf_node = Node(
        package='nero_ctrl', executable='cbf_control_node', name='cbf_control_node',
        output='screen',
        # RViz (default.rviz) ya muestra /parte2/markers; el interceptor no corre aqui.
        remappings=[('cbf/markers', 'parte2/markers')],
        parameters=[{
            'use_cbf': arg('use_cbf') == 'true',
            'alpha': float(arg('alpha')),
            'margin': float(mode_arg('margin')),
            'dq_max': float(mode_arg('dq_max')),
            'cube_size': cube_size,
            'hover_xyz': hover,
            'tool_yaw_deg': float(arg('tool_yaw_deg')),
            'gripper_width': float(arg('gripper_width')),
            'sweep': True,
            'arm_speed': float(mode_arg('arm_speed')),
            'return_speed': float(mode_arg('return_speed')),
            'half_travel': float(arg('half_travel')),
            'belt_yaw': cinta_yaw,
            'cube_dir': float(mode_arg('cube_dir')),
            'sync_cube': arg('sync_cube') == 'true',
            'min_gap': float(arg('min_gap')),
            'max_lead': float(arg('max_lead')),
            'estimator': mode_arg('estimator'),
            'sensor_xyz': sensor_xyz,
            'sensor_dir': sensor_dir,
            'sensor_max_cm': sensor_max_cm,
            'cube_speed': float(mode_arg('cube_speed')),
            'max_coast': float(arg('max_coast')),
            'beam_half_angle_deg': float(arg('beam_half_angle_deg')),
        }],
    )

    # En real no hay que esperar a MuJoCo, pero si a que el driver CAN publique feedback;
    # cbf_control_node igual espera a que el brazo este quieto antes de partir.
    return [
        core,
        *sensor_nodes,
        TimerAction(period=start_delay + 1.0, actions=[cbf_node]),
    ]


def generate_launch_description():
    def mode_dependent(name, description):
        sim, real = MODE_DEFAULTS[name]
        return DeclareLaunchArgument(name, default_value='',
                                     description=f'{description} (vacio: {sim} sim / {real} real)')

    return LaunchDescription([
        DeclareLaunchArgument('real', default_value='false', choices=['true', 'false'],
                              description='true: brazo fisico por CAN + sensor ultrasonico'),
        DeclareLaunchArgument('use_cbf', default_value='true', choices=['true', 'false'],
                              description='Filtrar el comando con la CBF (false = solo nominal)'),
        DeclareLaunchArgument('alpha', default_value='1.0', description='Ganancia de la CBF'),
        mode_dependent('margin', 'Margen de seguridad (m)'),
        mode_dependent('dq_max', 'Paso maximo por joint y por tick (rad, a 50 Hz)'),
        DeclareLaunchArgument('hover_xyz', default_value='',
                              description='Centro del recorrido "[x, y, z]" '
                                          '(vacio: [cinta_x, cinta_y, cinta_z + hover_dz])'),
        DeclareLaunchArgument('tool_yaw_deg', default_value='0.0',
                              description='Giro de la pinza en torno a la vertical (grados). '
                                          'En el modelo +-90 no es alcanzable y -30 ya falla: '
                                          'dejar en 0 salvo verificarlo'),
        DeclareLaunchArgument('gripper_width', default_value='0.0',
                              description='Apertura de la pinza (m, 0 = cerrada, 0.1 = abierta); '
                                          'se manda con cada comando'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='RViz (solo simulacion)'),
        DeclareLaunchArgument('start_delay', default_value='2.0',
                              description='Espera (s) antes de lanzar los nodos de control'),
        # --- cinta (medir en el laboratorio) ---
        mode_dependent('cinta_x', 'Centro de la cinta en x (m)'),
        DeclareLaunchArgument('cinta_y', default_value='0.0'),
        mode_dependent('cinta_z', 'Altura de la superficie de la banda (m)'),
        DeclareLaunchArgument('cinta_yaw', default_value='1.5708',
                              description='Giro de la cinta (rad); 1.5708 = a lo largo del eje y'),
        DeclareLaunchArgument('cube_size', default_value='0.05',
                              description='Arista del cubo (m): simulador, sensor y filtro'),
        mode_dependent('cube_speed', 'Velocidad del cubo (m/s); en real 0 = estimarla'),
        mode_dependent('cube_dir', 'Sentido del cubo a lo largo del eje de la cinta (+1 / -1)'),
        mode_dependent('hover_dz', 'Altura (m) de pinch_site sobre la banda (si no se da hover_xyz)'),
        DeclareLaunchArgument('cube_start_delay', default_value='8.0',
                              description='(sim) Segundos que el cubo espera antes de partir'),
        # --- sensor (medir en el laboratorio) ---
        DeclareLaunchArgument('sensor_xyz', default_value='',
                              description='Posicion del sensor "[x, y, z]" en base_link, a la '
                                          'altura del centro del cubo, en el extremo por donde '
                                          'ENTRA el cubo (vacio: ahi, a sensor_offset del centro)'),
        mode_dependent('sensor_offset', 'Distancia (m) del centro de la cinta al sensor, '
                                        'hacia el extremo por donde entra el cubo'),
        DeclareLaunchArgument('sensor_dir', default_value='',
                              description='Direccion del haz "[x, y, z]" (vacio: sentido del cubo)'),
        DeclareLaunchArgument('sensor_min_cm', default_value='2.0'),
        DeclareLaunchArgument('sensor_max_cm', default_value='75.0',
                              description='Lecturas mayores se ignoran (menos que el fondo)'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('baudrate', default_value='115200'),
        DeclareLaunchArgument('can_port', default_value='can0'),
        # --- estimador ---
        mode_dependent('estimator', 'simple (ajuste lineal) o robust (CubeTracker)'),
        DeclareLaunchArgument('max_coast', default_value='5.0',
                              description='(robust) s que se sigue al cubo sin lecturas validas'),
        DeclareLaunchArgument('beam_half_angle_deg', default_value='15.0',
                              description='(robust) Semiangulo del cono del sensor (grados)'),
        # --- barrido ---
        mode_dependent('arm_speed', 'Velocidad (m/s) del brazo contra el cubo'),
        mode_dependent('return_speed', 'Velocidad (m/s) de vuelta al extremo de partida'),
        DeclareLaunchArgument('half_travel', default_value='0.20',
                              description='Recorrido del brazo: +- (m) desde el centro de hover'),
        DeclareLaunchArgument('sync_cube', default_value='true', choices=['true', 'false'],
                              description='Partir el barrido solo cuando el cubo viene hacia el brazo'),
        DeclareLaunchArgument('min_gap', default_value='0.30',
                              description='Distancia (m) minima del cubo para partir el barrido'),
        DeclareLaunchArgument('max_lead', default_value='0.05',
                              description='Distancia max. (m) que el objetivo adelanta a la pinza'),
        OpaqueFunction(function=launch_setup),
    ])
