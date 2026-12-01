#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import math
import numpy as np


def quaternion_from_euler(ai, aj, ak):
    ai /= 2.0
    aj /= 2.0
    ak /= 2.0
    ci = math.cos(ai)
    si = math.sin(ai)
    cj = math.cos(aj)
    sj = math.sin(aj)
    ck = math.cos(ak)
    sk = math.sin(ak)
    cc = ci * ck
    cs = ci * sk
    sc = si * ck
    ss = si * sk

    q = np.empty((4, ))
    q[0] = cj * sc - sj * cs
    q[1] = cj * ss + sj * cc
    q[2] = cj * cs - sj * sc
    q[3] = cj * cc + sj * ss
    return q


class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')

        # Parámetros del robot
        self.r = 0.060   # Radio de la rueda (m)
        self.L = 0.1755  # Distancia del centro a la rueda (m)

        # Variables de estado y cinemática
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_time = None

        self.current_vx = 0.0
        self.current_vy = 0.0
        self.current_wz = 0.0

        self.joint_names = ['rueda_joint', 'izquierda_joint', 'derecha_joint']

        # Solo escucha /joint_states y publica /odom y /tf
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 1
        )
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.get_logger().info("Nodo de odometría puro inicializado.")

    def wheel_to_local_velocities(self, w1, w2, w3, msg_stamp):
        current_time = Time.from_msg(msg_stamp)

        if self.last_time is None:
            self.last_time = current_time
            return self.x, self.y, self.theta

        dt = (current_time.nanoseconds - self.last_time.nanoseconds) / 1e9
        self.last_time = current_time

        if dt <= 0.0:
            return self.x, self.y, self.theta

        # Inversa exacta de la matriz de cinemática inversa:
        # Solo vx lleva el signo invertido; vy y wz van en positivo
        vx = self.r * ((-math.sqrt(3) / 3.0) * w2 + (math.sqrt(3) / 3.0) * w3)
        vy = self.r * ((2.0 / 3.0) * w1 - (1.0 / 3.0) * w2 - (1.0 / 3.0) * w3)
        wz = -(self.r / (3.0 * self.L)) * (w1 + w2 + w3)

        delta_x = (vx * math.cos(self.theta) - vy * math.sin(self.theta)) * dt
        delta_y = (vx * math.sin(self.theta) + vy * math.cos(self.theta)) * dt
        delta_theta = wz * dt

        self.x += delta_x
        self.y += delta_y
        self.theta += delta_theta

        self.current_vx = vx
        self.current_vy = vy
        self.current_wz = wz

        return self.x, self.y, self.theta

    def joint_state_callback(self, msg):
        try:
            w1 = msg.velocity[msg.name.index(self.joint_names[0])]
            w2 = msg.velocity[msg.name.index(self.joint_names[1])]
            w3 = msg.velocity[msg.name.index(self.joint_names[2])]
        except ValueError:
            return

        self.wheel_to_local_velocities(w1, w2, w3, msg.header.stamp)
        self.publish_odometry(msg.header.stamp)

    def publish_odometry(self, stamp):
        q = quaternion_from_euler(0, 0, self.theta)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]
        self.tf_broadcaster.sendTransform(t)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]
        odom.twist.twist.linear.x = self.current_vx
        odom.twist.twist.linear.y = self.current_vy
        odom.twist.twist.angular.z = self.current_wz
        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = OdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()