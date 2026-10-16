#!/usr/bin/env python3
"""Conducción del rover rover_6wd con dirección en las 4 esquinas (como los rovers de Marte).

/rover_6wd/cmd_vel (Twist: x, giro z) -> ángulo de cada dirección y velocidad de cada rueda, con un centro de giro
común: ninguna rueda patina. Con v = 0 gira sobre sí mismo. Las direcciones se mandan por velocidad
(/<junta>/cmd_vel) con un lazo proporcional sobre su ángulo en /joint_states.
Mientras las direcciones no llegan a su ángulo (error > `tolerancia_direccion`), las ruedas esperan quietas.
Diferencial (rocker-bogie): mismo par en los dos balancines, τ = -k(q_izq + q_der) - c(q̇_izq + q̇_der), por
/<balancin>/cmd_force: deja libres los giros opuestos de los balancines y frena el cabeceo del cuerpo.
Publica /rover_6wd/odom y el TF odom -> base_link: avance de las ruedas centrales (sin dirección) + rumbo de la IMU.
Geometría (posición de cada rueda, radio) leída de config/robot_info.json. Lo arranca simulacion.launch.py.
"""
import json
import math
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster

NS = "/rover_6wd"


def yaw_de(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Conduccion(Node):
    def __init__(self):
        super().__init__("conduccion_rover")
        with open(os.path.join(get_package_share_directory("rover_6wd"), "config", "robot_info.json"),
                  encoding="utf-8") as f:
            info = json.load(f)["rover"]
        self.ruedas, self.r = info["ruedas"], info["r_rueda_m"]
        self.v_max = self.declare_parameter("v_max", info["v_max"]).value
        self.w_max = self.declare_parameter("w_max", info["w_max"]).value
        self.tol = self.declare_parameter("tolerancia_direccion", 0.25).value    # [rad]
        self.kp_dir = self.declare_parameter("kp_direccion", 8.0).value           # [1/s]
        self.w_dir = self.declare_parameter("velocidad_direccion", 2.5).value     # [rad/s]
        self.altura = info["altura_base_m"]
        dif = info.get("diferencial")
        self.dif = dif["juntas"] if dif else []
        self.k_dif = self.declare_parameter("k_diferencial", dif["k"] if dif else 0.0).value
        self.c_dif = self.declare_parameter("c_diferencial", dif["c"] if dif else 0.0).value
        self.pub_dif = [self.create_publisher(Float64, f"/{j}/cmd_force", 10) for j in self.dif]
        self.pub_rueda = {n: self.create_publisher(Float64, f"/{d['junta']}/cmd_vel", 10) for n, d in self.ruedas.items()}
        self.pub_dir = {n: self.create_publisher(Float64, f"/{d['direccion']}/cmd_vel", 10)
                        for n, d in self.ruedas.items() if d["direccion"]}
        self.pub_odom = self.create_publisher(Odometry, NS + "/odom", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, NS + "/cmd_vel", self.al_cmd, 10)
        self.create_subscription(JointState, "/joint_states", self.al_juntas, 10)
        self.create_subscription(Imu, NS + "/imu", self.al_imu, 10)
        self.cmd, self.t_cmd = (0.0, 0.0), None
        self.angulos = {n: 0.0 for n in self.pub_dir}     # último ángulo pedido (se mantiene al parar)
        self.q, self.dq = {}, {}
        self.yaw0 = self.yaw = None
        self.wz = 0.0
        self.x = self.y = 0.0
        self.t_prev = None
        self.create_timer(0.01, self.paso)
        self.get_logger().info(f"conducción lista: {len(self.ruedas)} ruedas, {len(self.pub_dir)} con dirección")

    def al_cmd(self, m):
        self.cmd = (max(-self.v_max, min(self.v_max, m.linear.x)), max(-self.w_max, min(self.w_max, m.angular.z)))
        self.t_cmd = self.ahora()

    def al_juntas(self, m):
        for i, n in enumerate(m.name):
            self.q[n] = m.position[i]
            if i < len(m.velocity):
                self.dq[n] = m.velocity[i]

    def al_imu(self, m):
        yaw = yaw_de(m.orientation)
        if self.yaw0 is None:
            self.yaw0 = yaw
        self.yaw, self.wz = yaw - self.yaw0, m.angular_velocity.z

    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def paso(self):
        ahora = self.ahora()
        v, w = self.cmd
        if self.t_cmd is None or ahora - self.t_cmd > 0.5:      # sin órdenes recientes: parar
            v = w = 0.0
        # ----- cinemática: centro de giro común; cada rueda apunta según la velocidad de su punto de contacto
        vel = {}
        for n, d in self.ruedas.items():
            vx, vy = v - w * d["y"], w * d["x"]
            if d["direccion"]:
                if abs(v) > 1e-4 or abs(w) > 1e-4:
                    ang = math.atan2(vy, vx)
                    rapidez = math.hypot(vx, vy)
                    if abs(ang) > math.pi / 2:                      # mejor girar la rueda al revés que 180°
                        ang -= math.copysign(math.pi, ang)
                        rapidez = -rapidez
                    self.angulos[n] = ang
                else:
                    rapidez = 0.0
                vel[n] = rapidez
            else:
                vel[n] = vx                                       # rueda fija (centrales, en x = 0)
        error = max((abs(self.angulos[n] - self.q.get(self.ruedas[n]["direccion"], 0.0)) for n in self.pub_dir),
                    default=0.0)
        k = 1.0 if error < self.tol else 0.0                     # esperar a que las direcciones lleguen
        for n, pub in self.pub_dir.items():
            e = self.angulos[n] - self.q.get(self.ruedas[n]["direccion"], 0.0)
            pub.publish(Float64(data=max(-self.w_dir, min(self.w_dir, self.kp_dir * e))))
        for n, pub in self.pub_rueda.items():
            pub.publish(Float64(data=k * vel[n] / self.r))
        self.diferencial()
        self.odometria(ahora)

    def diferencial(self):
        if not self.dif or any(j not in self.q for j in self.dif):
            return
        suma = sum(self.q[j] for j in self.dif)
        dsuma = sum(self.dq.get(j, 0.0) for j in self.dif)
        par = -self.k_dif * suma - self.c_dif * dsuma
        for pub in self.pub_dif:
            pub.publish(Float64(data=par))

    def odometria(self, ahora):
        if self.yaw is None:
            return
        dt = 0.0 if self.t_prev is None else ahora - self.t_prev
        self.t_prev = ahora
        centrales = [d["junta"] for d in self.ruedas.values() if not d["direccion"]]
        v = self.r * sum(self.dq.get(j, 0.0) for j in centrales) / max(1, len(centrales))
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        stamp = self.get_clock().now().to_msg()
        qz, qw = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, "odom", "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = self.x, self.y, self.altura
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, self.wz
        self.pub_odom.publish(o)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, "odom", "base_link"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = self.x, self.y, self.altura
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    nodo = Conduccion()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for pub in list(nodo.pub_rueda.values()) + list(nodo.pub_dir.values()):
                pub.publish(Float64(data=0.0))
        except Exception:          # el contexto ya se cerró (Ctrl+C / kill)
            pass
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
