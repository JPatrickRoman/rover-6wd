#!/usr/bin/env python3
"""Recorrido autónomo del rover rover_6wd por worlds/pista_obstaculos.sdf: plataforma, piedras, slalom entre
postes y colina; se detiene en la meta. Sigue los puntos de paso de config/robot_info.json ("pista") con
persecución pura sobre la pose real de Gazebo (/odom_real).
    ros2 launch rover_6wd simulacion.launch.py mundo:=pista_obstaculos.sdf
    ros2 run rover_6wd recorrido_obstaculos.py --ros-args -p use_sim_time:=true -p velocidad:=0.3
Imprime por tramo el tiempo y la inclinación máxima, y RESULTADO OK/FALLO.
"""
import json
import math
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

NS = "/rover_6wd"
PAQUETE = "rover_6wd"


def rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def angulo(a):
    return math.atan2(math.sin(a), math.cos(a))


class Recorrido(Node):
    def __init__(self):
        super().__init__("recorrido_obstaculos")
        with open(os.path.join(get_package_share_directory(PAQUETE), "config", "robot_info.json"),
                  encoding="utf-8") as f:
            info = json.load(f)
        self.puntos = [tuple(p) for p in info["pista"]["puntos"]]
        self.tramos = info["pista"]["tramos"]
        self.meta_x = info["pista"]["meta_x"]
        self.v = self.declare_parameter("velocidad", 0.3).value              # [m/s]
        self.w_max = self.declare_parameter("w_max", info["rover"].get("w_max", 1.0)).value
        self.ld = self.declare_parameter("anticipacion", 0.7).value          # [m] distancia de mira
        self.atasco = self.declare_parameter("tiempo_atasco", 20.0).value    # [s] sin avanzar = FALLO
        self.pub = self.create_publisher(Twist, NS + "/cmd_vel", 10)
        self.create_subscription(Odometry, NS + "/odom_real", self.al_real, 10)
        self.create_subscription(Imu, NS + "/imu", self.al_imu, 10)
        self.pose = self.imu = None
        self.i = 1                                    # segmento actual: puntos[i-1] → puntos[i]
        self.t0 = self.t_ok = None
        self.mejor = -1e9                             # avance máximo a lo largo del camino [m]
        self.tramo = None
        self.datos = {n: {"t0": None, "t1": None, "incl": 0.0} for n, _, _ in self.tramos}
        self.incl_max, self.resultado = 0.0, None
        self.create_timer(0.05, self.paso)
        self.get_logger().info(f"recorrido: {len(self.puntos)} puntos, meta en x = {self.meta_x} m")

    def al_real(self, m):
        p = m.pose.pose.position
        self.pose = (p.x, p.y, rpy(m.pose.pose.orientation)[2])

    def al_imu(self, m):
        self.imu = rpy(m.orientation)

    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def mandar(self, v=0.0, w=0.0):
        t = Twist()
        t.linear.x, t.angular.z = v, w
        self.pub.publish(t)

    def objetivo(self, x, y):
        """Punto de mira: a `ld` metros por delante sobre el camino (persecución pura)."""
        while self.i < len(self.puntos) - 1:
            (ax, ay), (bx, by) = self.puntos[self.i - 1], self.puntos[self.i]
            dx, dy = bx - ax, by - ay
            u = ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)
            if u < 1.0 and math.hypot(bx - x, by - y) > self.ld:
                break
            self.i += 1
        (ax, ay), (bx, by) = self.puntos[self.i - 1], self.puntos[self.i]
        dx, dy = bx - ax, by - ay
        largo = math.hypot(dx, dy)
        u = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (largo * largo)))
        s = min(largo, u * largo + self.ld)
        return ax + dx * s / largo, ay + dy * s / largo

    def paso(self):
        if self.pose is None or self.imu is None:
            return
        ahora = self.ahora()
        if self.t0 is None:
            self.t0 = self.t_ok = ahora
            self.mandar()
            return
        if ahora - self.t0 < 2.0:                     # que se asiente
            self.mandar()
            return
        x, y, yaw = self.pose
        roll, pitch, _ = self.imu
        incl = math.degrees(max(abs(roll), abs(pitch)))
        self.incl_max = max(self.incl_max, incl)
        # tramo en el que está (por x)
        for n, a, b in self.tramos:
            d = self.datos[n]
            if a <= x < b:
                if d["t0"] is None:
                    d["t0"] = ahora
                    self.get_logger().info(f"tramo: {n}  pos=({x:.2f}, {y:.2f})")
                d["incl"] = max(d["incl"], incl)
            elif x >= b and d["t0"] is not None and d["t1"] is None:
                d["t1"] = ahora
        if incl > 45:
            self.mandar()
            return self.terminar(f"FALLO: volcó en x = {x:.2f} m (inclinación {incl:.0f}°)")
        if x >= self.meta_x:
            self.mandar()
            return self.terminar(self.informe(ahora, "OK"))
        if x > self.mejor + 0.05:
            self.mejor, self.t_ok = x, ahora
        elif ahora - self.t_ok > self.atasco:
            self.mandar()
            return self.terminar(self.informe(ahora, f"FALLO: atascado en x = {x:.2f} m"))
        ox, oy = self.objetivo(x, y)
        alfa = angulo(math.atan2(oy - y, ox - x) - yaw)
        dist = math.hypot(ox - x, oy - y)
        v = self.v * max(0.3, math.cos(alfa))          # frena si tiene que girar mucho
        w = max(-self.w_max, min(self.w_max, 2.0 * v * math.sin(alfa) / max(dist, 0.2)))
        self.mandar(v, w)

    def informe(self, ahora, estado):
        partes = []
        for n, _, _ in self.tramos:
            d = self.datos[n]
            if d["t0"] is not None:
                t1 = d["t1"] or ahora
                partes.append(f"{n} {t1 - d['t0']:.1f} s / {d['incl']:.1f}°")
        return (f"{estado}: llegó a x = {self.pose[0]:.2f} m en {ahora - self.t0 - 2.0:.1f} s, inclinación máx. "
                f"{self.incl_max:.1f}°; tramos (tiempo / inclinación): " + "; ".join(partes))

    def terminar(self, texto):
        if self.resultado is None:
            self.resultado = texto
            self.get_logger().info("RESULTADO " + texto)
            raise SystemExit


def main():
    rclpy.init()
    nodo = Recorrido()
    try:
        rclpy.spin(nodo)
    except SystemExit:
        pass
    for _ in range(5):                                # dejarlo parado en la meta
        nodo.mandar()
    ok = nodo.resultado is not None and nodo.resultado.startswith("OK")
    nodo.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
