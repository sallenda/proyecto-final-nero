# ==============================================================================
# INICIO DE SIMULACIÓN MUJOCO + CINEMÁTICA INVERSA (NERO)
# ==============================================================================


# Terminal 1: luego de Calibración con 0 definido por chinos
cd /Projects/proyecto-final-nero
colcon build --packages-select nero_ctrl
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch nero_ctrl nero_calibration.launch.py \
  channel:=can0 \
  bitrate:=1000000 \
  firmware:=v111 \
  joint_index:=255

# Terminar de calibrar
ros2 service call /calibrate_joint std_srvs/srv/Trigger "{}"

#Luego, actvar:
cd ~/Projects/proyecto-final-nero
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch nero_ctrl nero_can_ctrl.launch.py mode:=real can_port:=can0


# En terminal 2:
source /opt/ros/jazzy/setup.bash
source ~/Projects/proyecto-final-nero/install/setup.bash
ros2 topic echo --once /feedback/joint_states
ros2 service call /enable_agx_arm std_srvs/srv/SetBool "{data: true}"

# En terminal 2: mover brazo:
ros2 topic pub --once /control/move_j sensor_msgs/msg/JointState \
  "{name: [joint1, joint2, joint3, joint4, joint5, joint6, joint7, gripper], position: [0.0, 0.383, 0.0, 1.8, 1.5708, 0.9, 0.0, 0.04], effort: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]}"

# En terminal 2: volver a cero:
ros2 topic pub --once /control/move_j sensor_msgs/msg/JointState \
  "{name: [joint1, joint2, joint3, joint4, joint5, joint6, joint7, gripper], position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], effort: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]}"

# En terminal 2: apagar motores:
ros2 service call /enable_agx_arm std_srvs/srv/SetBool "{data: false}"




#ROJO = X, VERDE = Y, AZUL = Z

# --- TERMINAL 1: Puente de control (reenvía ángulos de IK a /control/move_j) ---
source ~/Projects/proyecto-final-nero/install/setup.bash
ros2 run nero_ctrl can_module

# --- TERMINAL 2: Nodo principal (recibe coordenadas y convierte grados a radianes) ---
source ~/Projects/proyecto-final-nero/install/setup.bash
ros2 run nero_ctrl main_node

# --- TERMINAL 3: Cinemática inversa (calcula ángulos para llegar al punto xyz) ---
source ~/Projects/proyecto-final-nero/install/setup.bash
ros2 run nero_ctrl ik_node

# --- TERMINAL 4: Simulación MuJoCo con la cinta, los cubos y el puente ROS 2 ---
source ~/Projects/proyecto-final-nero/install/setup.bash
cd ~/Projects/proyecto-final-nero/src/mujoco/agilex_arm/agilex_nero
python3 codigo_piramide.py

# --- TERMINAL 5: Enviar destino de prueba [x, y, z, Rx, Ry, Rz, gripper] ---
source ~/Projects/proyecto-final-nero/install/setup.bash
ros2 topic pub --once /input_obj_position std_msgs/msg/Float64MultiArray \
  "{data: [-0.235, -0.325, 0.35, -95.0, 74.0, -179.0, 0.02]}"