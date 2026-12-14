#! /usr/bin/env python3
"""Giro di mappatura dell'arena per la mappa salvata: la base segue un percorso fisso mentre slam_toolbox costruisce
la mappa.

Il percorso è una lista di pose (x, y, yaw) nel frame map, che slam_toolbox fissa sulla base alla prima scansione (la
base ferma dove Gazebo l'ha creata, quindi map coincide con il mondo). Per ogni posa la base va a (x, y), girando prima
sul posto se il punto non è davanti, poi si gira fino a yaw. Il percorso di default attraversa l'arena passando per
il varco nel divisorio, torna indietro in fondo a est (il lidar vede solo il semipiano davanti alla base), rientra al
punto di partenza e si gira come all'inizio: le scansioni lì chiudono il loop e correggono la deriva.
Le rotazioni sono lente: mentre la base gira sul posto le ruote slittano, ed è la prima fonte di errore
dell'odometria. I comandi vanno all'ingresso di navigazione di twist_mux (Nav2 non è attivo), così la tastiera può
sempre prendere il controllo.
Codice di uscita 0 quando il percorso è completo (poi map_arena.launch.py salva la mappa), 1 altrimenti.
"""

import math
import sys

from geometry_msgs.msg import Twist
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def angle_diff(a, b):
    """a - b riportato in [-pi, pi]."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


class ArenaMapper(Node):

    def __init__(self):
        super().__init__('arena_mapper')
        # pose (x, y, yaw) nel frame map, in una lista piatta: fondo est della stanza B rivolti a ovest, poi ritorno alla partenza
        self.declare_parameter('path', [6.0, 0.0, math.pi, 0.0, 0.0, 0.0])
        self.declare_parameter('linear_speed', 0.3)      # m/s
        self.declare_parameter('angular_speed', 0.25)    # rad/s
        self.declare_parameter('position_tolerance', 0.10)  # m
        self.declare_parameter('yaw_tolerance', 0.03)    # rad
        self.declare_parameter('settle_time', 5.0)       # s, base ferma prima di partire: le prime scansioni dello SLAM
        self.declare_parameter('final_wait', 5.0)        # s, ferma alla fine: più di map_update_interval (2 s)
        self.declare_parameter('timeout', 300.0)         # s, tutto il giro
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def param(self, name):
        return self.get_parameter(name).value

    def pose(self):
        """(x, y, yaw) di base_footprint nel frame map, oppure None."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time()).transform
        except TransformException:
            return None
        q = t.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    def send(self, v, w):
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)

    def wait(self, seconds):
        """Aspetta seconds secondi di tempo simulato, con la base ferma."""
        end = self.get_clock().now() + Duration(seconds=seconds)
        while rclpy.ok() and self.get_clock().now() < end:
            self.send(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)

    def step_towards(self, goal):
        """Un comando verso goal = (x, y, yaw). True quando la posa è raggiunta."""
        pose = self.pose()
        if pose is None:
            self.send(0.0, 0.0)
            return False
        x, y, yaw = pose
        v_max, w_max = self.param('linear_speed'), self.param('angular_speed')
        distance = math.hypot(goal[0] - x, goal[1] - y)
        if distance > self.param('position_tolerance'):
            heading = angle_diff(math.atan2(goal[1] - y, goal[0] - x), yaw)
            w = max(-w_max, min(w_max, 1.5 * heading))
            # punto non davanti: prima gira sul posto; poi avanti, rallentando alla fine e correggendo la direzione
            v = 0.0 if abs(heading) > 0.3 else min(v_max, 0.8 * distance)
            self.send(v, w)
            return False
        error = angle_diff(goal[2], yaw)
        if abs(error) > self.param('yaw_tolerance'):
            w = max(-w_max, min(w_max, 1.5 * error))
            self.send(0.0, math.copysign(max(abs(w), 0.05), w))
            return False
        self.send(0.0, 0.0)
        return True

    def run(self):
        # SLAM attivo: map -> odom -> base_footprint disponibile
        self.get_logger().info('Waiting for the map frame of SLAM ...')
        while rclpy.ok() and self.pose() is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.wait(self.param('settle_time'))
        flat = self.param('path')
        path = [tuple(flat[i:i + 3]) for i in range(0, len(flat) - len(flat) % 3, 3)]
        deadline = self.get_clock().now() + Duration(seconds=self.param('timeout'))
        for i, goal in enumerate(path):
            self.get_logger().info(f'Pose {i + 1}/{len(path)}: ({goal[0]:.2f}, {goal[1]:.2f}), yaw {goal[2]:.2f} rad')
            while rclpy.ok() and not self.step_towards(goal):
                if self.get_clock().now() > deadline:
                    self.send(0.0, 0.0)
                    self.get_logger().error('Mapping drive not completed within the timeout: map not saved')
                    return False
                rclpy.spin_once(self, timeout_sec=0.05)
        self.wait(self.param('final_wait'))
        x, y, yaw = self.pose()
        self.get_logger().info(f'Mapping drive completed at ({x:.2f}, {y:.2f}), yaw {yaw:.3f} rad')
        return True


def main():
    rclpy.init()
    mapper = ArenaMapper()
    try:
        done = mapper.run()
    except KeyboardInterrupt:
        done = False
    if rclpy.ok():
        mapper.send(0.0, 0.0)
        rclpy.shutdown()
    sys.exit(0 if done else 1)


if __name__ == '__main__':
    main()
