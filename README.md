# TFG - Diseño y modelado del robot omnidireccional Robotino 4 para simulación en Gazebo

## Descripción del Proyecto
Diseño en SolidWorks del **Robotino 4**, un robot móvil omnidireccional de tres ruedas dispuestas a 120° ($r = 0{,}060\text{ m}$, $L = 0{,}1755\text{ m}$), con el objetivo de desarrollar una simulación física realista en **ROS 2 Jazzy** y **Gazebo Harmonic**. El proyecto abarca el modelado CAD e inercial, la optimización de colisiones, la parametrización de la fricción anisotrópica de las ruedas omnidireccionales ($\mu_1 = 0{,}03$, $\mu_2 = 0{,}6$), el control de velocidad mediante `ros2_control`, la implementación de la cinemática inversa y directa (odometría), la teleoperación holonómica y la validación experimental mediante trayectorias repetibles y comparativa gráfica frente al *ground truth* de Gazebo.

## Estructura y Función de los Paquetes
El espacio de trabajo (`~/Desktop/TFG`) está dividido en tres paquetes de ROS 2 para mantener el código organizado y modular:

* **`robotino_description`**: Contiene la definición física, cinemática e inercial del robot mediante archivos URDF y Xacro. Incluye las mallas 3D (`.STL`) exportadas desde SolidWorks, primitivas de colisión cilíndricas optimizadas, la configuración de `ros2_control`, los parámetros de fricción anisotrópica de las tres ruedas y el plugin `OdometryPublisher` de Gazebo para publicar la pose real (*ground truth*) en `/ground_truth`.
* **`robotino_bringup`**: Contiene los archivos de lanzamiento (`launch`) y de configuración de controladores (`robotino_controllers.yaml`). Inicia la simulación en Gazebo Harmonic, levanta el puente `ros_gz_bridge`, activa `joint_state_broadcaster` y `wheel_velocity_controller` (`JointGroupVelocityController`) y lanza el visualizador RViz2 (mediante `sim.launch.py` o `display.launch.py`).
* **`robotino_kinematics`**: Paquete Python (`ament_python`) que agrupa los nodos de control cinemático, odometría y validación experimental:
  * **`local_to_wheel_velocities_node`**: Cinemática inversa. Se suscribe a `/cmd_vel`, calcula las velocidades angulares individuales de las tres ruedas y las publica en `/wheel_velocity_controller/commands`, aplicando saturación proporcional según los límites de la reductora 32:1 y un mecanismo de seguridad *watchdog* de `0.5 s`.
  * **`odometry.py`**: Cinemática directa y odometría. Lee las velocidades reales de las articulaciones en `/joint_states`, reconstruye las velocidades locales del chasis ($v_x, v_y, \omega_z$) e integra la pose global del robot para publicarla en `/odom` y `/tf`.
  * **`velocity_plotter`**: Herramienta de monitorización gráfica en tiempo real (Matplotlib) que representa en tres ventanas independientes las velocidades de las ruedas (consigna frente a `/joint_states`), las velocidades locales del robot (`/cmd_vel` frente a `/odom`) y la pose global completa (`X`, `Y`, `θ`) comparando `/odom` frente a `/ground_truth`, sincronizada automáticamente mediante `/trajectory_active`.
  * **`square_trajectory`**: Generador de una trayectoria holonómica cerrada de referencia sincronizada con el reloj de simulación (`/clock`) y con `velocity_plotter`. Incorpora el parámetro configurable `pause_duration` para comparar ensayos continuos frente a ensayos con pausas entre tramos.

## Instrucciones de Ejecución

Sigue estos pasos en terminales separadas desde la raíz del espacio de trabajo (`~/Desktop/TFG`):

### 1. Compilar el espacio de trabajo
```bash
cd ~/Desktop/TFG
colcon build
```

### 2. Cargar el entorno y lanzar la simulación
Arranca Gazebo Harmonic, RViz2, el puente ROS-Gazebo y los controladores de `ros2_control`:
```bash
cd ~/Desktop/TFG
source install/setup.bash
ros2 launch robotino_bringup sim.launch.py
```

### 3. Iniciar los nodos de cinemática inversa y odometría
En dos terminales nuevas, carga el entorno y ejecuta el controlador cinemático y el nodo de odometría:
```bash
cd ~/Desktop/TFG
source install/setup.bash
ros2 run robotino_kinematics local_to_wheel_velocities_node
```
```bash
cd ~/Desktop/TFG
source install/setup.bash
ros2 run robotino_kinematics odometry.py
```

### 4. Opción A: Teleoperar el robot por teclado
En otra terminal, lanza el nodo de teleoperación para enviar consignas a `/cmd_vel`:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
*(Nota: mantén pulsada la tecla **Shift** para activar el modo holonómico y realizar desplazamientos laterales puros mediante las teclas **J** y **L**).*

### 5. Opción B: Ejecutar ensayos de validación y gráficas
Para registrar y comparar la odometría frente al *ground truth* de Gazebo:

1. En una terminal nueva, inicia el monitor gráfico:
```bash
cd ~/Desktop/TFG
source install/setup.bash
ros2 run robotino_kinematics velocity_plotter
```
*(Si el tópico de ground truth tiene otro nombre, añade `--ros-args -p ground_truth_topic:=/tu_topico`).*

2. En otra terminal, lanza la trayectoria de referencia:
* **Ensayo continuo (por defecto, `pause_duration = 0.0 s`):**
```bash
cd ~/Desktop/TFG
source install/setup.bash
ros2 run robotino_kinematics square_trajectory
```
* **Ensayo con pausas de `0.5 s` tras cada tramo:**
```bash
cd ~/Desktop/TFG
source install/setup.bash
ros2 run robotino_kinematics square_trajectory --ros-args -p pause_duration:=0.5
```