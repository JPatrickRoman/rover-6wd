import json
import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

# SIMULACIÓN EN GAZEBO HARMONIC + RViz del robot generado desde el CAD.
#   ros2 launch rover_6wd simulacion.launch.py
#   ros2 launch rover_6wd simulacion.launch.py mundo:=otro.sdf rviz:=false gui:=false
# Mover una junta:  ros2 topic pub --once /<junta>/cmd_pos std_msgs/msg/Float64 "{data: 0.5}"
# Las juntas controladas y la altura de aparición están en config/robot_info.json.

PAQUETE = "rover_6wd"


def armar(context):
    a = lambda n: context.launch_configurations[n]
    share = get_package_share_directory(PAQUETE)
    with open(os.path.join(share, "config", "robot_info.json"), encoding="utf-8") as f:
        info = json.load(f)
    robot_description = xacro.process_file(os.path.join(share, "urdf", info["robot"] + ".urdf.xacro")).toxml()
    # Gazebo no entiende package://: se pasa a ruta absoluta para que encuentre las mallas
    sim = robot_description.replace(f"package://{PAQUETE}/", "file://" + share + "/")
    sim_path = os.path.join(tempfile.gettempdir(), f"{PAQUETE}_gazebo.urdf")
    with open(sim_path, "w", encoding="utf-8") as f:
        f.write(sim)

    gz_launch = os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
    mundo = a("mundo") or info.get("mundo", "plano.sdf")
    gz_args = f"-r {os.path.join(share, 'worlds', mundo)}" + ("" if a("gui").lower() == "true" else " -s")
    sim_time = {"use_sim_time": True}
    z = a("z") or str(info["z_aparicion_m"])

    acc = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.dirname(share)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_launch),
                                 launch_arguments={"gz_args": gz_args}.items()),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-file", sim_path, "-name", info["robot"], "-x", a("x"), "-y", a("y"), "-z", z, "-Y", a("yaw")]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description}, sim_time]),
    ]
    # puente_cad.yaml (generado: reloj, juntas) + puente.yaml (tuyo: sensores, cmd_vel...), si tiene tópicos
    for nombre in ("puente_cad.yaml", "puente.yaml"):
        ruta = os.path.join(share, "config", nombre)
        with open(ruta, encoding="utf-8") as f:
            if yaml.safe_load(f):
                acc.append(Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                                name=nombre.replace(".yaml", ""), parameters=[{"config_file": ruta}]))
    # nodos del paquete que el robot necesita para moverse (p. ej. la conducción del rover), de robot_info.json
    for ejecutable in info.get("nodos", []):
        acc.append(Node(package=PAQUETE, executable=ejecutable, output="screen", parameters=[sim_time]))
    if a("rviz").lower() == "true":
        acc.append(Node(package="rviz2", executable="rviz2", output="log", parameters=[sim_time],
                        arguments=["-d", os.path.join(share, "rviz", "robot.rviz")]))
    return acc


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mundo", default_value="", description="archivo en worlds/ ('' = el de robot_info.json)"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true", description="false: Gazebo sin ventana (solo servidor)"),
        DeclareLaunchArgument("x", default_value="0.0"), DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="", description="'' = altura calculada desde el CAD"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        OpaqueFunction(function=armar),
    ])
