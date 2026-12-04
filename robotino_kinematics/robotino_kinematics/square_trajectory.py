#!/usr/bin/env python3

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool


class SquareTrajectoryNode(Node):
    def __init__(self):
        super().__init__(
            'square_trajectory_node',
            parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, True)
            ],
        )

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.active_pub = self.create_publisher(Bool, '/trajectory_active', 10)

        # Duración del tramo de regreso (1.0 m con rampa 3.0 -> 0.5 m/s saturada en 0.816 m/s)
        self.t_return = 1.26

        self.wait_start_time = None
        self.match_time = None
        self.move_start_time = None
        self.finished = False

        # Publica a 20 Hz para no disparar el watchdog de 0.5 s
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info("Esperando reloj de simulación (/clock)...")

    def control_loop(self):
        if self.finished:
            return

        now = self.get_clock().now().nanoseconds / 1e9
        if now <= 0.0:
            return

        msg = Twist()

        # Espera a que DDS conecte con velocity_plotter en /trajectory_active (máx. 1.5 s)
        if self.move_start_time is None:
            if self.wait_start_time is None:
                self.wait_start_time = now

            if self.active_pub.get_subscription_count() > 0:
                if self.match_time is None:
                    self.match_time = now
                ready = (now - self.match_time) >= 0.2
            else:
                ready = (now - self.wait_start_time) >= 1.5

            if not ready:
                self.cmd_pub.publish(msg)
                return

            self.move_start_time = now
            if self.match_time is not None:
                self.get_logger().info(
                    "Plotter conectado en /trajectory_active. Iniciando trayectoria..."
                )
            else:
                self.get_logger().warn(
                    "No se detectó velocity_plotter en /trajectory_active. Iniciando igualmente..."
                )

        t = now - self.move_start_time

        if t < 1.0:
            # Tramo 1: Recto adelante 1 s a 0.5 m/s
            msg.linear.x = 0.5

        elif t < 3.0:
            # Tramo 2: Derecha 2 s a 0.5 m/s
            msg.linear.y = -0.5

        elif t < 4.0:
            # Tramo 3: Marcha atrás 1 s a 0.5 m/s
            msg.linear.x = -0.5

        elif t < 5.0:
            # Tramo 4: Giro +90° (pi/2 rad) en 1 s
            msg.angular.z = math.pi / 2.0

        elif t < 5.0 + self.t_return:
            # Tramo 5: Recto al origen bajando linealmente de 3.0 m/s a 0.5 m/s
            progress = (t - 5.0) / self.t_return
            msg.linear.x = 3.0 - (3.0 - 0.5) * progress

        elif t < 6.0 + self.t_return:
            # Tramo 6: Giro -90° en 1 s para volver a la orientación inicial
            msg.angular.z = -math.pi / 2.0

        elif t < 6.5 + self.t_return:
            # 0.5 s detenido para registrar la parada final en el Gráfico 3
            pass

        else:
            self.cmd_pub.publish(Twist())
            self.active_pub.publish(Bool(data=False))
            self.get_logger().info("Trayectoria finalizada.")
            self.finished = True
            return

        # Reenvía True en cada ciclo para asegurar que el Gráfico 3 siempre capta el inicio
        self.active_pub.publish(Bool(data=True))
        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SquareTrajectoryNode()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            node.cmd_pub.publish(Twist())
            node.active_pub.publish(Bool(data=False))
            time.sleep(0.03)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()