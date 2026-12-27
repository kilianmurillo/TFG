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
from std_msgs.msg import Bool


class VelocityPlotterNode(Node):
    def __init__(self):
        super().__init__('velocity_plotter_node')

        # Parámetros geométricos del robot (mismos que en odometry.py)
        self.r = 0.060   # Radio de la rueda (m)
        self.L = 0.1755  # Distancia del centro del robot a cada rueda (m)

        self.joint_names = ['rueda_joint', 'izquierda_joint', 'derecha_joint']
        self.window_sec = 15.0  # Ventana deslizante para Gráficos 1 y 2

        # Parámetro configurable por si remapeas Gazebo a /odom_gz o /ground_truth
        self.declare_parameter('ground_truth_topic', '/ground_truth')
        gt_topic = self.get_parameter('ground_truth_topic').get_parameter_value().string_value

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

        # --- Datos Gráficos 3 y 4: Coordenadas globales (X, Y, theta en grados) ---
        # Solo graba mientras /trajectory_active == True (sin ventana deslizante)
        self.recording_pose = False
        self.pose_start_sim_time = None
        self.pose_dirty = False

        self.odom_pose_time = []
        self.odom_pose_data = [[], [], []]   # [x (m), y (m), theta (°)] desde /odom
        self._last_odom_yaw_raw = None
        self._odom_yaw_unwrapped = 0.0

        self.gt_pose_time = []
        self.gt_pose_data = [[], [], []]     # [x (m), y (m), theta (°)] desde Gazebo (ground_truth)
        self._last_gt_yaw_raw = None
        self._gt_yaw_unwrapped = 0.0

        # Watchdog sincronizado con local_to_wheel_velocities_node (0.5 s)
        self.last_cmd_vel_time = self.get_clock().now()
        self.cmd_vel_timeout = 0.5

        # Suscriptores
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 1
        )
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 1
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 1
        )
        self.gt_sub = self.create_subscription(
            Odometry, gt_topic, self.ground_truth_callback, 1
        )
        self.traj_active_sub = self.create_subscription(
            Bool, '/trajectory_active', self.trajectory_active_callback, 10
        )

        self.get_logger().info(
            f"Nodo de visualización inicializado (ground truth en '{gt_topic}'). "
            "Gráficos 3 y 4 esperando señal en /trajectory_active..."
        )

    @staticmethod
    def _yaw_from_quaternion(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _unwrap_angle(raw_angle, last_raw, unwrapped):
        if last_raw is None:
            return raw_angle, raw_angle
        delta = math.atan2(
            math.sin(raw_angle - last_raw),
            math.cos(raw_angle - last_raw)
        )
        return raw_angle, unwrapped + delta

    def _get_sim_time(self, stamp):
        msg_time = Time.from_msg(stamp)
        if self.start_sim_time is None:
            self.start_sim_time = msg_time
        return (msg_time.nanoseconds - self.start_sim_time.nanoseconds) / 1e9

    def _get_pose_sim_time(self, stamp):
        msg_time = Time.from_msg(stamp)
        if self.pose_start_sim_time is None:
            self.pose_start_sim_time = msg_time
        return (msg_time.nanoseconds - self.pose_start_sim_time.nanoseconds) / 1e9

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

    def trajectory_active_callback(self, msg):
        with self.lock:
            if msg.data and not self.recording_pose:
                # Reinicia los Gráficos 3 y 4 al comenzar una nueva trayectoria
                self.odom_pose_time.clear()
                self.gt_pose_time.clear()
                for i in range(3):
                    self.odom_pose_data[i].clear()
                    self.gt_pose_data[i].clear()
                self.pose_start_sim_time = None
                self.recording_pose = True
                self.pose_dirty = True
                self.get_logger().info("Gráficos 3 y 4: iniciando grabación de trayectoria.")
            elif not msg.data and self.recording_pose:
                self.recording_pose = False
                self.pose_dirty = True
                self.get_logger().info(
                    "Gráficos 3 y 4: grabación detenida (trayectoria completa congelada)."
                )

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

        x_odom = msg.pose.pose.position.x
        y_odom = msg.pose.pose.position.y
        raw_yaw_odom = self._yaw_from_quaternion(msg.pose.pose.orientation)

        with self.lock:
            current_t = self._get_sim_time(msg.header.stamp)
            ref = self._get_active_cmd_vel()

            # --- Gráfico 2: Velocidades locales ---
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

            # --- Gráficos 3 y 4: Pose estimada (/odom) ---
            # Mantiene el unwrap en radianes para no perder continuidad y guarda en grados
            self._last_odom_yaw_raw, self._odom_yaw_unwrapped = self._unwrap_angle(
                raw_yaw_odom, self._last_odom_yaw_raw, self._odom_yaw_unwrapped
            )

            if self.recording_pose:
                pose_t = self._get_pose_sim_time(msg.header.stamp)
                self.odom_pose_time.append(pose_t)
                self.odom_pose_data[0].append(x_odom)
                self.odom_pose_data[1].append(y_odom)
                self.odom_pose_data[2].append(math.degrees(self._odom_yaw_unwrapped))
                self.pose_dirty = True

    def ground_truth_callback(self, msg):
        x_gt = msg.pose.pose.position.x
        y_gt = msg.pose.pose.position.y
        raw_yaw_gt = self._yaw_from_quaternion(msg.pose.pose.orientation)

        with self.lock:
            # Mantiene el unwrap en radianes para no perder continuidad y guarda en grados
            self._last_gt_yaw_raw, self._gt_yaw_unwrapped = self._unwrap_angle(
                raw_yaw_gt, self._last_gt_yaw_raw, self._gt_yaw_unwrapped
            )

            if self.recording_pose:
                pose_t = self._get_pose_sim_time(msg.header.stamp)
                self.gt_pose_time.append(pose_t)
                self.gt_pose_data[0].append(x_gt)
                self.gt_pose_data[1].append(y_gt)
                self.gt_pose_data[2].append(math.degrees(self._gt_yaw_unwrapped))
                self.pose_dirty = True


def main(args=None):
    rclpy.init(args=args)
    node = VelocityPlotterNode()

    # Hilo secundario para ROS 2
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    # Hilo principal para Matplotlib (4 ventanas independientes)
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

    # --- Ventana 3: Coordenadas globales (X, Y, theta) ---
    fig3, ax3 = plt.subplots(3, 1, figsize=(8, 8))
    fig3.suptitle("Gráfico 3: Pose Global Completa (Ground Truth Gazebo vs Odometría)")
    fig3.tight_layout(pad=3.0)

    nombres_pose = ["Coordenada X", "Coordenada Y", "Orientación θ (Yaw)"]
    unidades_pose = ["m", "m", "grados (°)"]
    lines_p_gt, lines_p_odom = [], []

    for i in range(3):
        lgt, = ax3[i].plot([], [], 'r--', label='Ground Truth (Gazebo)')
        lodom, = ax3[i].plot([], [], 'b-', label='Odometría (/odom)')
        lines_p_gt.append(lgt)
        lines_p_odom.append(lodom)
        ax3[i].set_title(nombres_pose[i])
        ax3[i].set_ylabel(unidades_pose[i])
        ax3[i].legend(loc="upper right")
        ax3[i].grid(True)
    ax3[2].set_xlabel("Tiempo Trayectoria (s)")

    # --- NUEVO (Gráfico 4): Ventana 4 - Trayectoria en el plano XY ---
    fig4, ax4 = plt.subplots(figsize=(8.0, 7.0))
    fig4.suptitle("Gráfico 4: Trayectoria en el Plano XY (Deseada vs Odometría vs Ground Truth)")

    # Trayectoria deseada exacta de square_trajectory.py: (0,0)->(0.5,0)->(0.5,-1)->(0,-1)->(0,0)
    ref_x = [0.0, 0.5, 0.5, 0.0, 0.0]
    ref_y = [0.0, 0.0, -1.0, -1.0, 0.0]
    ax4.plot(ref_x, ref_y, 'k:', linewidth=1.8, label='Trayectoria deseada')

    # Flechas de sentido de avance sobre cada lado del rectángulo
    flechas = [
        ((0.18, 0.0), (0.32, 0.0)),
        ((0.5, -0.40), (0.5, -0.60)),
        ((0.32, -1.0), (0.18, -1.0)),
        ((0.0, -0.60), (0.0, -0.40)),
    ]
    for p_ini, p_fin in flechas:
        ax4.annotate(
            '', xy=p_fin, xytext=p_ini,
            arrowprops=dict(arrowstyle='->', color='#444444', lw=1.3)
        )

    # Curvas dinámicas y marcadores de inicio / fin (mismo estilo que Gráfico 3)
    ax4.plot([0.0], [0.0], 'ko', markersize=6, zorder=5, label='Inicio (0, 0)')
    line_xy_gt, = ax4.plot([], [], 'r--', linewidth=1.8, label='Ground Truth (Gazebo)')
    line_xy_odom, = ax4.plot([], [], 'b-', linewidth=1.8, label='Odometría (/odom)')
    end_xy_gt, = ax4.plot([], [], 'rx', markersize=8, markeredgewidth=2, zorder=6, label='Fin Ground Truth')
    end_xy_odom, = ax4.plot([], [], 'bx', markersize=8, markeredgewidth=2, zorder=6, label='Fin Odometría')

    ax4.set_aspect('equal', adjustable='box')
    ax4.margins(0.15)
    ax4.set_xlabel("Coordenada X (m)")
    ax4.set_ylabel("Coordenada Y (m)")
    ax4.grid(True, linestyle=':', alpha=0.7)
    ax4.legend(loc='upper left', bbox_to_anchor=(1.02, 1.0), borderaxespad=0.0)
    fig4.tight_layout()

    try:
        while rclpy.ok():
            fig1_open = plt.fignum_exists(fig1.number)
            fig2_open = plt.fignum_exists(fig2.number)
            fig3_open = plt.fignum_exists(fig3.number)
            # --- NUEVO (Gráfico 4): comprobar estado de la ventana 4 ---
            fig4_open = plt.fignum_exists(fig4.number)
            if not fig1_open and not fig2_open and not fig3_open and not fig4_open:
                break

            with node.lock:
                t_w = list(node.wheel_time)
                c_w = [list(node.wheel_cmd_data[i]) for i in range(3)]
                r_w = [list(node.wheel_real_data[i]) for i in range(3)]

                t_l = list(node.local_time)
                ref_l = [list(node.local_ref_data[i]) for i in range(3)]
                odom_l = [list(node.local_odom_data[i]) for i in range(3)]

                pose_needs_update = node.pose_dirty
                if pose_needs_update:
                    t_p_odom = list(node.odom_pose_time)
                    p_odom = [list(node.odom_pose_data[i]) for i in range(3)]
                    t_p_gt = list(node.gt_pose_time)
                    p_gt = [list(node.gt_pose_data[i]) for i in range(3)]
                    node.pose_dirty = False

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

            if fig3_open:
                if pose_needs_update:
                    for i in range(3):
                        lines_p_gt[i].set_data(t_p_gt, p_gt[i])
                        lines_p_odom[i].set_data(t_p_odom, p_odom[i])
                        ax3[i].relim()
                        ax3[i].autoscale_view()
                    fig3.canvas.draw()
                # Mantiene la ventana interactiva (zoom/guardar) aunque esté congelada
                fig3.canvas.flush_events()

            # --- NUEVO (Gráfico 4): actualizar trayectoria en el plano XY ---
            if fig4_open:
                if pose_needs_update:
                    line_xy_gt.set_data(p_gt[0], p_gt[1])
                    line_xy_odom.set_data(p_odom[0], p_odom[1])

                    if p_gt[0]:
                        end_xy_gt.set_data([p_gt[0][-1]], [p_gt[1][-1]])
                    else:
                        end_xy_gt.set_data([], [])

                    if p_odom[0]:
                        end_xy_odom.set_data([p_odom[0][-1]], [p_odom[1][-1]])
                    else:
                        end_xy_odom.set_data([], [])

                    ax4.relim()
                    ax4.autoscale_view()
                    fig4.canvas.draw()
                # Mantiene la ventana interactiva (zoom/guardar) aunque esté congelada
                fig4.canvas.flush_events()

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