# rover_6wd

Rover rocker-bogie de 6 ruedas pensado para imprimir en 3D, con su simulación en ROS 2 Humble y Gazebo Harmonic.

<p align="center">
  <img src="docs/img/portada.png" width="85%">
</p>

El diseño sigue la idea de los rovers de Marte: suspensión rocker-bogie con diferencial entre los dos balancines,
tracción en las 6 ruedas y dirección en las 4 esquinas, así que puede girar sobre su propio eje. El CAD se hizo en
CadQuery y de ahí salen las mallas, masas e inercias del URDF, de modo que lo que se simula es lo mismo que se imprime.

<p align="center">
  <img src="docs/img/vistas.png" width="100%">
</p>

## Características

| | |
|---|---|
| Masa estimada | 4.63 kg (2.72 kg de filamento) |
| Dimensiones | 0.40 m entre ejes extremos, 0.284 m de vía, ruedas de 112 mm |
| Despeje | 191 mm |
| Tracción | 6 × JGB37-520 12 V 35 rpm con encoder |
| Dirección | 4 × servo DS3235SG (35 kg·cm) |
| Computadora | Raspberry Pi 4 + IMU BNO055 + cámara Pi Module 3 |
| Batería | LiPo 3S 2200 mAh |
| Estructura | PETG + tubo de aluminio 20×20, neumáticos en TPU 95A |

La lista completa de piezas, componentes y tornillería está en [`fabricacion/BOM.md`](fabricacion/BOM.md).

## Simulación

La pista de prueba (`worlds/pista_obstaculos.sdf`) tiene una plataforma, una zona de piedras, un slalom entre postes
y una colina. El rover la recorre solo siguiendo puntos de paso con persecución pura.

<p align="center">
  <img src="docs/img/recorrido.gif" width="85%">
</p>

<p align="center">
  <img src="docs/img/pista.jpg" width="100%">
</p>

Resultado del recorrido a 0.3 m/s:

| Tramo | Tiempo | Inclinación máx. |
|---|---|---|
| Plataforma | 8.8 s | 6.8° |
| Piedras | 12.4 s | 4.9° |
| Slalom | 38.6 s | 0.1° |
| Colina | 23.0 s | 10.1° |
| Meta | 6.9 s | 0.1° |
| **Total** | **108.5 s** | **10.1°** |

### Requisitos

- Ubuntu 22.04, ROS 2 Humble
- Gazebo Harmonic con `ros_gz` (`ros-humble-ros-gzharmonic`)
- `xacro`, `robot_state_publisher`, `joint_state_publisher_gui`, `rviz2`, `teleop_twist_keyboard`

### Compilar

```bash
mkdir -p ~/rover_ws/src && cd ~/rover_ws/src
git clone https://github.com/JPatrickRoman/rover-6wd.git rover_6wd
cd ~/rover_ws
colcon build --symlink-install
source install/setup.bash
```

### Uso

Abrir la simulación (Gazebo + RViz):

```bash
ros2 launch rover_6wd simulacion.launch.py mundo:=pista_obstaculos.sdf
```

Argumentos: `mundo` (`plano.sdf`, `terreno.sdf`, `pista_obstaculos.sdf`), `rviz`, `gui`, `x`, `y`, `yaw`.

Recorrido autónomo de la pista:

```bash
ros2 run rover_6wd recorrido_obstaculos.py --ros-args -p use_sim_time:=true -p velocidad:=0.3
```

Manejarlo con el teclado:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/rover_6wd/cmd_vel
```

Prueba de avance y giro (en `terreno.sdf` conviene `distancia:=7.5` para pasar el escalón, las piedras y la rampa):

```bash
ros2 run rover_6wd prueba_rover.py --ros-args -p use_sim_time:=true -p distancia:=3.0
```

Solo el modelo en RViz, con sliders para las juntas:

```bash
ros2 launch rover_6wd ver_rviz.launch.py
```

### Cómo funciona

`conduccion_rover.py` recibe un `Twist` en `/rover_6wd/cmd_vel` y calcula el ángulo de cada servo y la velocidad de
cada rueda con un centro de giro común (Ackermann en las 4 esquinas), para que ninguna rueda patine. Mientras las
direcciones no llegan a su ángulo, las ruedas esperan. El diferencial de los balancines se modela como un par
`τ = -k(q_izq + q_der) - c(q̇_izq + q̇_der)`, que deja libre el giro opuesto de los balancines y evita que el cuerpo
cabecee.

| Tópico | Tipo | |
|---|---|---|
| `/rover_6wd/cmd_vel` | `geometry_msgs/Twist` | entrada |
| `/rover_6wd/odom` | `nav_msgs/Odometry` | odometría de ruedas + rumbo de la IMU |
| `/rover_6wd/odom_real` | `nav_msgs/Odometry` | pose real de Gazebo |
| `/rover_6wd/imu` | `sensor_msgs/Imu` | |
| `/joint_states` | `sensor_msgs/JointState` | |

## Fabricación

```
fabricacion/
├── BOM.md, bom.csv   lista de materiales
├── stl/              piezas ya orientadas para imprimir (cama de 220 × 220 mm)
├── step/             piezas en STEP
├── planos/           planos con cotas (PDF, SVG, DXF y FreeCAD)
└── planos_step/
cad/                  STEP de cada eslabón y del ensamble completo
```

Notas de montaje:

- PETG con 4 perímetros y 30 % de relleno; los bujes de los balancines al 50 %.
- Los rodamientos 608 van a presión en los bujes.
- Centrar los servos (1500 µs) con las ruedas rectas antes de atornillar las horquillas.
- La barra del diferencial se ajusta con el rover en llano para que el cuerpo quede horizontal.

## Pendiente

- Un escalón de 0.8 veces el radio de la rueda que pisa un solo lado todavía no lo pasa.
- Pasar la conducción a `ros2_control` y probarla en el rover real.

## Estructura

```
├── launch/       simulacion.launch.py, ver_rviz.launch.py
├── urdf/         xacro del robot (CAD + plugins de Gazebo)
├── meshes/       mallas STL de cada eslabón
├── worlds/       plano, terreno y pista de obstáculos
├── config/       puente ROS-Gazebo y parámetros del robot
├── scripts/      conducción, recorrido autónomo y prueba
└── rviz/
```

## Licencia

MIT
