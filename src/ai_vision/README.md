# Checklist para habilitar las camaras

## 1. Definir el marco base

- [ ] Fijar el origen fisico de `base_link`.
- [ ] Definir `X` e `Y` sobre la base y `Z` como altura positiva.
- [ ] Usar metros para todas las coordenadas reales.
- [ ] Mantener ambas camaras fijas despues de calibrar.
- [ ] Anotar la resolucion y el enfoque utilizados por cada camara.

## 2. Medir correspondencias para DLT

El `geometry_node.py` actual calcula una matriz de proyeccion para **cada
camara**. Completar estos cuatro arreglos en ese archivo:

- [ ] `WEBCAM_IMAGE_POINTS_PX`: puntos `[u, v]` medidos en la imagen de la
  webcam.
- [ ] `WEBCAM_WORLD_POINTS_BASE_M`: coordenadas `[x, y, z]` de esos puntos en
  `base_link`.
- [ ] `REALSENSE_IMAGE_POINTS_PX`: puntos `[u, v]` medidos en la imagen de
  color de RealSense.
- [ ] `REALSENSE_WORLD_POINTS_BASE_M`: coordenadas `[x, y, z]` correspondientes
  en `base_link`.
- [ ] Mantener el mismo orden dentro de cada pareja de arreglos: la fila `i`
  de pixeles debe ser el mismo punto fisico que la fila `i` de coordenadas
  reales.
- [ ] Usar al menos **6 pares no coplanares por camara**; se recomiendan mas,
  distribuidos en el volumen de trabajo y a distintas alturas.
- [ ] Verificar que las coordenadas reales no esten todas en un mismo plano.
  Con puntos coplanares no se puede estimar una proyeccion 3D completa.
- [ ] Tomar los pixeles en la misma resolucion e imagen que procesa cada nodo:
  no redimensionar ni recortar solo los puntos de calibracion.

Si ambas camaras ven los mismos puntos de referencia, se pueden reutilizar las
coordenadas XYZ; cada camara necesita su propia lista de pixeles.

## 3. Revisar la calidad de la calibracion

- [ ] Al iniciar `geometry_node`, revisar en el log las matrices DLT y el error
  RMS en pixeles de ambas camaras.
- [ ] Si el RMS es alto, revisar el orden de las correspondencias, las medidas
  XYZ y los pixeles marcados.
- [ ] La DLT supone una camara pinhole. Las imagenes actuales no se
  desdistorsionan; la distorsion del lente puede aumentar el error, sobre todo
  cerca de los bordes.
- [ ] Repetir la calibracion si cambia la posicion, resolucion o enfoque de
  alguna camara.

## 4. Asegurar que ambas detecciones representan el mismo punto

- [ ] Confirmar que la deteccion de la webcam y la de RealSense corresponden a
  la misma mano/objeto y a instantes cercanos.
- [ ] Tener en cuenta que actualmente YOLO publica el centro del bounding box,
  mientras RealSense usa el landmark 9 de MediaPipe. No son necesariamente el
  mismo punto fisico; para mayor precision, usar una caracteristica comun.
- [ ] Mantener timestamps validos en ambas entradas. `web_cam_node.py` asigna
  timestamp a la imagen y `geometry_node.py` sincroniza con `sync_slop` (0.05 s
  por defecto).

## 5. Preparar los nodos y modelos

- [ ] Guardar la exportacion NCNN en
  `src/ai_vision/models/open_hand_yolov8n_ncnn_model/best_ncnn_model/`.
- [ ] Confirmar que el modelo contiene una clase llamada exactamente
  `open_hand` e instalar `ultralytics` y `ncnn` en el entorno ROS.
- [ ] Guardar el modelo MediaPipe requerido por `real_sense_node.py` en
  `~/models/hand_landmarker.task`.
- [ ] Configurar el indice correcto de la webcam (`camera_index`).
- [ ] Probar solo webcam y YOLO con vista del bounding box:
  `ros2 launch ai_vision yolo_webcam_test.launch.py`.
- [ ] Si la webcam tiene otro indice, pasar `camera_index:=<indice>` al launch.
- [ ] El launch usa el `DISPLAY` actual o `:0` si no esta definido; si la
  pantalla es otra, pasar `display:=<display>`.
- [ ] Para usar pesos `.pt` u otra ubicacion, pasar `model_path:=<ruta>` al
  launch de prueba.
- [ ] El pipeline de profundidad inicia el driver RealSense con profundidad
  alineada al color y el relay, YOLO y el extractor.

## 6. Compilar y comprobar la salida

- [ ] Confirmar que ningun valor de calibracion siga en `None`; el nodo se
  detiene si falta alguno.
- [ ] Compilar: `colcon build --packages-select ai_vision`.
- [ ] Cargar el workspace: `source install/setup.bash`.
- [ ] Conectar la D435 y arrancar el driver, relay, YOLO y extractor:
  `ros2 launch ai_vision hand_depth_pipeline.launch.py`.
- [ ] Para usar otro modelo YOLO, pasar
  `model_path:=<ruta_al_modelo>` al launch.
- [ ] Revisar `/closest_hand_point` (`geometry_msgs/PointStamped`) para la
  coordenada 3D de la mano.
- [ ] Ejecutar `ros2 run ai_vision geometry_node`.
- [ ] Revisar `/object/position` (`geometry_msgs/PointStamped`); por defecto el
  marco de salida es `base_link`.
