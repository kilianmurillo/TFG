#!/usr/bin/env python3

import math
import threading
import time

import matplotlib.pyplot as plt
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState


class VelocityPlotterNode(Node):
    def __init__(self):
        super().__init__('velocity_plotter_node')

        # Parámetros geométricos del robot (mismos que en odometry.py)
        self.r = 0.060   # Radio de la rueda (m)
        self.L = 0.1755  # Distancia del centro del robot a cada rueda (m)

        self.joint_names = ['rueda_joint', 'izquierda_joint', 'derecha_joint']
        self.window_sec = 15.0  # Ventana deslizante en segundos de simulación

        self.lock = threading.Lock()
        self.start_sim_time = None

        # --- Datos Gráfico 1: Velocidades de ruedas (rad/s) ---
        self.wheel_time = []
        self.wheel_cmd_data = [[], [], []]   # Consigna teórica sin saturar
        self.wheel_real_data = [[], [], []]  # Velocidad real (/joint_states)

        # --- Datos Gráfico 2: Velocidades locales del robot (vx, vy, wz) ---
        self.local_time = []
        self.local_ref_data = [[], [], []]   # Referencia (/cmd_vel)
        self.local_odom_data = [[], [], []]  # Calculada (/odom)
        self.current_cmd_vel = [0.0, 0.0, 0.0]

        # Watchdog sincronizado con local_to_wheel_velocities_node (0.5 s)
        self.last_cmd_vel_time = self.get_clock().now()
        self.cmd_vel_timeout = 0.5

        # Suscriptores con depth=1 para evitar retrasos acumulados en cola
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 1
        )
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 1
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 1
        )

        self.get_logger().info("Nodo de visualización de velocidades inicializado.")

    def _get_sim_time(self, stamp):
        msg_time = Time.from_msg(stamp)
        if self.start_sim_time is None:
            self.start_sim_time = msg_time
        return (msg_time.nanoseconds - self.start_sim_time.nanoseconds) / 1e9

    def _get_active_cmd_vel(self):
        # Debe llamarse dentro de with self.lock:
        elapsed = (self.get_clock().now() - self.last_cmd_vel_time).nanoseconds / 1e9
        if elapsed > self.cmd_vel_timeout:
            return [0.0, 0.0, 0.0]
        return list(self.current_cmd_vel)

    def _cmd_vel_to_theoretical_wheels(self, vx, vy, wz):
        # Cinemática inversa SIN saturación (mismo criterio de signos que el controlador)
        v1 = vy - self.L * wz
        v2 = -(math.sqrt(3) / 2.0) * vx - 0.5 * vy - self.L * wz
        v3 = (math.sqrt(3) / 2.0) * vx - 0.5 * vy - self.L * wz
        return [v1 / self.r, v2 / self.r, v3 / self.r]

    def cmd_vel_callback(self, msg):
        with self.lock:
            self.current_cmd_vel = [msg.linear.x, msg.linear.y, msg.angular.z]
            self.last_cmd_vel_time = self.get_clock().now()

    def joint_state_callback(self, msg):
        try:
            w1 = msg.velocity[msg.name.index(self.joint_names[0])]
            w2 = msg.velocity[msg.name.index(self.joint_names[1])]
            w3 = msg.velocity[msg.name.index(self.joint_names[2])]
        except ValueError:
            return

        with self.lock:
            current_t = self._get_sim_time(msg.header.stamp)
            ref = self._get_active_cmd_vel()
            w_teorica = self._cmd_vel_to_theoretical_wheels(ref[0], ref[1], ref[2])

            self.wheel_time.append(current_t)
            for i in range(3):
                self.wheel_cmd_data[i].append(w_teorica[i])

            self.wheel_real_data[0].append(w1)
            self.wheel_real_data[1].append(w2)
            self.wheel_real_data[2].append(w3)

            while self.wheel_time and (current_t - self.wheel_time[0]) > self.window_sec:
                self.wheel_time.pop(0)
                for i in range(3):
                    self.wheel_cmd_data[i].pop(0)
                    self.wheel_real_data[i].pop(0)

    def odom_callback(self, msg):
        vx_odom = msg.twist.twist.linear.x
        vy_odom = msg.twist.twist.linear.y
        wz_odom = msg.twist.twist.angular.z

        with self.lock:
            current_t = self._get_sim_time(msg.header.stamp)
            ref = self._get_active_cmd_vel()

            self.local_time.append(current_t)
            for i in range(3):
                self.local_ref_data[i].append(ref[i])

            self.local_odom_data[0].append(vx_odom)
            self.local_odom_data[1].append(vy_odom)
            self.local_odom_data[2].append(wz_odom)

            while self.local_time and (current_t - self.local_time[0]) > self.window_sec:
                self.local_time.pop(0)
                for i in range(3):
                    self.local_ref_data[i].pop(0)
                    self.local_odom_data[i].pop(0)


def main(args=None):
    rclpy.init(args=args)
    node = VelocityPlotterNode()

    # Hilo secundario para ROS 2
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    # Hilo principal para Matplotlib (2 ventanas independientes)
    plt.ion()

    # --- Ventana 1: Velocidades de las 3 ruedas ---
    fig1, ax1 = plt.subplots(3, 1, figsize=(8, 8))
    fig1.suptitle("Gráfico 1: Velocidad de Ruedas (Consigna Teórica vs Real)")
    fig1.tight_layout(pad=3.0)

    nombres_ruedas = ["Rueda 1 (Trasera)", "Rueda 2 (Front-Der)", "Rueda 3 (Front-Izq)"]
    lines_w_cmd, lines_w_real = [], []

    for i in range(3):
        lc, = ax1[i].plot([], [], 'r--', label='Consigna teórica (/cmd_vel)')
        lr, = ax1[i].plot([], [], 'b-', label='Real (/joint_states)')
        lines_w_cmd.append(lc)
        lines_w_real.append(lr)
        ax1[i].set_title(nombres_ruedas[i])
        ax1[i].set_ylabel("rad/s")
        ax1[i].legend(loc="upper right")
        ax1[i].grid(True)
    ax1[2].set_xlabel("Tiempo Simulación (s)")

    # --- Ventana 2: Velocidades locales del robot ---
    fig2, ax2 = plt.subplots(3, 1, figsize=(8, 8))
    fig2.suptitle("Gráfico 2: Velocidad Local del Robot (/cmd_vel vs Odometría)")
    fig2.tight_layout(pad=3.0)

    nombres_local = ["Velocidad Lineal Vx", "Velocidad Lineal Vy", "Velocidad Angular Wz"]
    unidades_local = ["m/s", "m/s", "rad/s"]
    lines_l_ref, lines_l_odom = [], []

    for i in range(3):
        lref, = ax2[i].plot([], [], 'r--', label='Referencia (/cmd_vel)')
        lodom, = ax2[i].plot([], [], 'b-', label='Calculada (wheel_to_local)')
        lines_l_ref.append(lref)
        lines_l_odom.append(lodom)
        ax2[i].set_title(nombres_local[i])
        ax2[i].set_ylabel(unidades_local[i])
        ax2[i].legend(loc="upper right")
        ax2[i].grid(True)
    ax2[2].set_xlabel("Tiempo Simulación (s)")

    try:
        while rclpy.ok():
            fig1_open = plt.fignum_exists(fig1.number)
            fig2_open = plt.fignum_exists(fig2.number)
            if not fig1_open and not fig2_open:
                break

            with node.lock:
                t_w = list(node.wheel_time)
                c_w = [list(node.wheel_cmd_data[i]) for i in range(3)]
                r_w = [list(node.wheel_real_data[i]) for i in range(3)]

                t_l = list(node.local_time)
                ref_l = [list(node.local_ref_data[i]) for i in range(3)]
                odom_l = [list(node.local_odom_data[i]) for i in range(3)]

            if fig1_open and t_w:
                for i in range(3):
                    lines_w_cmd[i].set_data(t_w, c_w[i])
                    lines_w_real[i].set_data(t_w, r_w[i])
                    ax1[i].relim()
                    ax1[i].autoscale_view()
                fig1.canvas.draw()
                fig1.canvas.flush_events()

            if fig2_open and t_l:
                for i in range(3):
                    lines_l_ref[i].set_data(t_l, ref_l[i])
                    lines_l_odom[i].set_data(t_l, odom_l[i])
                    ax2[i].relim()
                    ax2[i].autoscale_view()
                fig2.canvas.draw()
                fig2.canvas.flush_events()

            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        plt.close('all')


if __name__ == '__main__':
    main()