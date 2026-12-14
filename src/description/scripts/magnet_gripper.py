#! /usr/bin/env python3
"""Pinza magnetica con più muri: la richiesta di attach va al muro sotto la pinza (fase 6.4).

Struttura dei nodi publisher/subscriber del pacchetto del corso ros2_package.
Un DetachableJoint di Gazebo fissa un modello preciso, a qualsiasi distanza: il robot ha un giunto per ogni muro
(wall_1, wall_2, ...), e questo nodo sceglie quale, come farebbe la fisica di un magnete. Si attacca il muro il cui
centro, visto dall'alto, è entro max_distance dal grasp point (l'altezza della pinza sulla piastra la controlla
wall_grasp_node prima della richiesta). Le pose vere di Gazebo si usano solo qui, per simulare la pinza, non per
trovare i muri. Gli altri nodi vedono una pinza sola: /arm/gripper/attach, detach e state.
"""

import math

from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformException, TransformListener


class MagnetGripper(Node):

    def __init__(self):
        super().__init__('magnet_gripper')
        self.declare_parameter('walls', ['wall_1'])
        self.declare_parameter('max_distance', 0.03)     # m, i muri più lontani non si attaccano
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('gripper_frame', 'arm_grasp_point')

        self.base = None         # posa vera della base nel mondo (2D)
        self.poses = {}          # posa vera di ogni muro nel mondo
        self.held = None         # muro attaccato, o di cui si è chiesto l'attach
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.state_publisher = self.create_publisher(String, '/arm/gripper/state', 10)
        self.attach_publishers = {}
        self.detach_publishers = {}
        for wall in self.get_parameter('walls').value:
            self.attach_publishers[wall] = self.create_publisher(Empty, f'/arm/gripper/{wall}/attach', 10)
            self.detach_publishers[wall] = self.create_publisher(Empty, f'/arm/gripper/{wall}/detach', 10)
            self.create_subscription(String, f'/arm/gripper/{wall}/state',
                                     lambda msg, wall=wall: self.state_callback(wall, msg), 10)
            self.create_subscription(Pose, f'/model/{wall}/pose',
                                     lambda msg, wall=wall: self.poses.update({wall: msg}), 10)
        self.create_subscription(Odometry, '/platform/ground_truth', self.base_callback, 10)
        self.create_subscription(Empty, '/arm/gripper/attach', self.attach_callback, 10)
        self.create_subscription(Empty, '/arm/gripper/detach', self.detach_callback, 10)

    def base_callback(self, msg):
        self.base = msg.pose.pose

    def attach_callback(self, _):
        if self.base is None or not self.poses:
            self.get_logger().warn('Attach refused: no pose from Gazebo yet')
            return
        try:
            t = self.tf_buffer.lookup_transform(
                self.get_parameter('base_frame').value, self.get_parameter('gripper_frame').value, Time()).transform
        except TransformException as e:
            self.get_logger().warn(f'Attach refused: {e}')
            return
        # grasp point nel frame del mondo, visto dall'alto
        q = self.base.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        x = self.base.position.x + math.cos(yaw) * t.translation.x - math.sin(yaw) * t.translation.y
        y = self.base.position.y + math.sin(yaw) * t.translation.x + math.cos(yaw) * t.translation.y
        distance, wall = min((math.hypot(p.position.x - x, p.position.y - y), name) for name, p in self.poses.items())
        if distance > self.get_parameter('max_distance').value:
            self.get_logger().warn(f'Attach refused: the closest wall, {wall}, is {distance:.3f} m away')
            return
        self.get_logger().info(f'Attaching {wall}, centre {1000 * distance:.1f} mm from the grasp point')
        self.held = wall
        self.attach_publishers[wall].publish(Empty())

    def detach_callback(self, _):
        if self.held is not None:
            self.detach_publishers[self.held].publish(Empty())

    def state_callback(self, wall, msg):
        """Stato del giunto del muro tenuto: è lo stato della pinza."""
        if wall != self.held:
            return
        self.state_publisher.publish(msg)
        if msg.data == 'detached':
            self.held = None


def main():
    rclpy.init()
    try:
        rclpy.spin(MagnetGripper())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                     # fine della simulazione
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
