#!/usr/bin/env python3
"""Prueba del rover rover_6wd: avanza `distancia` metros manteniendo el rumbo con la IMU, gira `giro` grados
sobre sí mismo y se detiene. Mide con la pose real de Gazebo y compara con la odometría de las ruedas.
Con Gazebo ya corriendo (en worlds/terreno.sdf usa distancia:=7.5 para pasar el escalón, las piedras y el lomo):
    ros2 run rover_6wd prueba_rover.py --ros-args -p use_sim_time:=true -p distancia:=3.0 -p velocidad:=0.4
Imprime RESULTADO OK/FALLO con avance, desvío, giro, deslizamiento, inclinación y recorrido de la suspensión.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState

NS = "/rover_6wd"


def rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def angulo(a):
    return math.atan2(math.sin(a), math.cos(a))


class PruebaRover(Node):
    def __init__(self):
        super().__init__("prueba_rover")
        self.distancia = self.declare_parameter("distancia", 3.0).value      # [m]
        self.v = self.declare_parameter("velocidad", 0.4).value              # [m/s]
        self.giro = math.radians(self.declare_parameter("giro", 90.0).value)
        self.w = self.declare_parameter("velocidad_giro", 0.6).value         # [rad/s]
        self.pub = self.create_publisher(Twist, NS + "/cmd_vel", 10)
        self.create_subscription(Odometry, NS + "/odom_real", self.al_real, 10)
        self.create_subscription(Odometry, NS + "/odom", self.al_ruedas, 10)
        self.create_subscription(Imu, NS + "/imu", self.al_imu, 10)
        self.create_subscription(JointState, "/joint_states", self.al_juntas, 10)
        self.real = self.ruedas = self.imu = None
        self.fase, self.t_fase = "esperar", None
        self.incl_max, self.z_max, self.susp = 0.0, -1e9, {}
        self.resultado = None
        self.create_timer(0.02, self.paso)

    def al_real(self, m):
        p = m.pose.pose.position
        self.real = (p.x, p.y, p.z, rpy(m.pose.pose.orientation)[2])

    def al_ruedas(self, m):
        p = m.pose.pose.position
        self.ruedas = (p.x, p.y)

    def al_imu(self, m):
        self.imu = rpy(m.orientation)

    def al_juntas(self, m):
        for n, q in zip(m.name, m.position):
            if n.startswith(("balancin", "bogie")):
                lo, hi = self.susp.get(n, (q, q))
                self.susp[n] = (min(lo, q), max(hi, q))

    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cambiar(self, fase):
        x, y, z, _ = self.real
        self.get_logger().info(f"fase: {fase}  pos=({x:.2f}, {y:.2f}, {z:.2f})")
        self.fase, self.t_fase = fase, self.ahora()

    def mandar(self, v=0.0, w=0.0):
        t = Twist()
        t.linear.x, t.angular.z = v, w
        self.pub.publish(t)

    def paso(self):
        if self.real is None or self.imu is None:
            return
        t = self.ahora() - (self.t_fase or self.ahora())
        roll, pitch, yaw = self.imu
        if self.fase not in ("esperar",):
            self.incl_max = max(self.incl_max, math.degrees(max(abs(roll), abs(pitch))))
            self.z_max = max(self.z_max, self.real[2])
        if self.incl_max > 45:
            self.mandar()
            return self.terminar(f"FALLO: volcó (inclinación {self.incl_max:.0f}°)")
        if self.fase == "esperar":
            self.mandar()
            if self.t_fase is None:
                self.t_fase = self.ahora()
            elif t > 2.0:                         # que se asiente en el suelo
                self.x0, self.y0, self.z0, self.yaw0 = self.real
                self.rumbo = yaw
                self.ruedas0 = self.ruedas
                self.susp = {}
                self.cambiar("avanzar")
        elif self.fase == "avanzar":
            dx, dy = self.real[0] - self.x0, self.real[1] - self.y0
            avance = dx * math.cos(self.yaw0) + dy * math.sin(self.yaw0)
            frenar = min(1.0, max(0.25, (self.distancia - avance) / 0.4))
            self.mandar(self.v * frenar, max(-0.5, min(0.5, 2.0 * angulo(self.rumbo - yaw))))
            if avance >= self.distancia:
                self.avance = avance
                self.desvio = -dx * math.sin(self.yaw0) + dy * math.cos(self.yaw0)
                rx, ry = self.ruedas[0] - self.ruedas0[0], self.ruedas[1] - self.ruedas0[1]
                self.avance_ruedas = math.hypot(rx, ry)
                self.yaw_ini_giro = self.real[3]
                self.cambiar("girar")
            elif t > 3 * self.distancia / self.v + 10:
                self.mandar()
                self.terminar(f"FALLO: solo avanzó {avance:.2f} de {self.distancia} m (¿atascado en un obstáculo?)")
        elif self.fase == "girar":
            girado = abs(angulo(self.real[3] - self.yaw_ini_giro))
            self.mandar(0.0, self.w)
            if girado >= self.giro - math.radians(3):
                self.cambiar("parar")
            elif t > 3 * self.giro / self.w + 10:
                self.mandar()
                self.terminar(f"FALLO: solo giró {math.degrees(girado):.0f}° (las ruedas patinan sin girar el rover)")
        elif self.fase == "parar":
            self.mandar()
            if t > 1.5:
                girado = math.degrees(abs(angulo(self.real[3] - self.yaw_ini_giro)))
                desl = 100 * (self.avance_ruedas - self.avance) / self.avance
                susp = "; ".join(f"{n.replace('_joint', '')} {math.degrees(lo):+.1f}..{math.degrees(hi):+.1f}°"
                                 for n, (lo, hi) in sorted(self.susp.items()))
                ok = abs(self.desvio) < 0.1 * self.distancia + 0.1 and abs(girado - math.degrees(self.giro)) < 15
                self.terminar(("OK" if ok else "FALLO") +
                              f": avanzó {self.avance:.2f} m (desvío lateral {self.desvio:+.3f} m), "
                              f"giró {girado:.0f}° de {math.degrees(self.giro):.0f}°, "
                              f"odometría de ruedas {self.avance_ruedas:.2f} m ({desl:+.1f} % de deslizamiento), "
                              f"inclinación máx. {self.incl_max:.1f}°, subió hasta {self.z_max - self.z0:+.3f} m"
                              + (f"; suspensión: {susp}" if susp else ""))

    def terminar(self, texto):
        if self.resultado is None:
            self.resultado = texto
            self.get_logger().info("RESULTADO " + texto)
            raise SystemExit


def main():
    rclpy.init()
    nodo = PruebaRover()
    try:
        rclpy.spin(nodo)
    except SystemExit:
        pass
    nodo.mandar()
    ok = nodo.resultado is not None and nodo.resultado.startswith("OK")
    nodo.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
