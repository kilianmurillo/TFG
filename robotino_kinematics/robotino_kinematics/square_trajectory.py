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

        # Duración de la pausa entre tramos (0.0 s = ensayo continuo original)
        self.declare_parameter('pause_duration', 0.0)
        self.pause_duration = max(
            0.0,
            float(
                self.get_parameter('pause_duration')
                .get_parameter_value()
                .double_value
            ),
        )

        # Tramos base: (duración_s, vx, vy, wz)
        base_segments = [
            (1.0, 0.5, 0.0, 0.0),             # Tramo 1: Recto adelante 1 s (0.5 m)
            (2.0, 0.0, -0.5, 0.0),            # Tramo 2: Derecha 2 s (1.0 m)
            (1.0, -0.5, 0.0, 0.0),            # Tramo 3: Marcha atrás 1 s (0.5 m)
            (1.0, 0.0, 0.0, math.pi / 2.0),   # Tramo 4: Giro +90° en 1 s
            (2.0, 0.5, 0.0, 0.0),             # Tramo 5: Recto al origen 2 s (1.0 m)
            (1.0, 0.0, 0.0, -math.pi / 2.0),  # Tramo 6: Giro -90° en 1 s
        ]

        # Construye la secuencia temporal acumulada: (t_fin, vx, vy, wz)
        self.schedule = []
        t_acc = 0.0
        for idx, (dur, vx, vy, wz) in enumerate(base_segments):
            t_acc += dur
            self.schedule.append((t_acc, vx, vy, wz))

            # Inserta pausa entre tramos si pause_duration > 0
            if self.pause_duration > 0.0 and idx < len(base_segments) - 1:
                t_acc += self.pause_duration
                self.schedule.append((t_acc, 0.0, 0.0, 0.0))

        # Parada final (mínimo 0.5 s para registrar el asentamiento en el Gráfico 3)
        final_stop = max(0.5, self.pause_duration)
        t_acc += final_stop
        self.schedule.append((t_acc, 0.0, 0.0, 0.0))
        self.total_duration = t_acc

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.active_pub = self.create_publisher(Bool, '/trajectory_active', 10)

        self.wait_start_time = None
        self.match_time = None
        self.move_start_time = None
        self.finished = False

        # Publica a 20 Hz para no disparar el watchdog de 0.5 s
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(
            f"Modo configurado: pause_duration={self.pause_duration:.2f} s "
            f"(duración total: {self.total_duration:.2f} s). "
            "Esperando reloj de simulación (/clock)..."
        )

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

        if t >= self.total_duration:
            self.cmd_pub.publish(Twist())
            self.active_pub.publish(Bool(data=False))
            self.get_logger().info("Trayectoria finalizada.")
            self.finished = True
            return

        for t_end, vx, vy, wz in self.schedule:
            if t < t_end:
                msg.linear.x = vx
                msg.linear.y = vy
                msg.angular.z = wz
                break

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