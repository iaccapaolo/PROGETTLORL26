#! /usr/bin/env python3
"""Navigazione verso un goal con riconoscimento del passaggio bloccato (da reach_goal.py del pacchetto del corso
ros2_fra2mo).

La base va al goal con Nav2. Il passaggio bloccato si riconosce in due modi (parametro obstacle_check):
- map: con la mappa salvata, ogni recupero di Nav2 ferma la base, poi la costmap globale deve contenere un ostacolo
  che non è nella mappa statica;
- sensors: in un ambiente sconosciuto (SLAM, senza mappa statica), come il rilevamento laser di Basiri et al.
  (sez. 3.4): un segmento della scansione lungo quanto la faccia del muro (laser_align_node, topic /wall_segments),
  confermato da un muro visto dalla telecamera del polso (wall_detector_node, topic /wall_detector/far) nello stesso
  punto. Il controllo dura tutta la navigazione, così la base si ferma mentre è ancora rivolta verso il muro, prima che
  Nav2 fallisca e avvii i suoi recuperi. La ferma anche un recupero con un muro visto poco prima dalla telecamera
  vicino alla base.
Con più muri il nodo ricorda quelli visti dalla telecamera, nel frame map, e quelli già posati dal braccio, che non
sono più ostacoli da togliere.
Quando il passaggio è bloccato il nodo annulla il goal, e la base si ferma; poi laser_align_node porta la base
davanti al muro.
"""

import math

from geometry_msgs.msg import PoseArray, PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener
import time


def yaw_of(q):
    """Yaw di un quaternione (rotazione attorno alla verticale)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quaternion_from_rpy(roll, pitch, yaw):
    """Quaternione (x, y, z, w) di R = Rz(yaw) Ry(pitch) Rx(roll), la convenzione di setRPY in tf2 e di RPY in KDL."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


class BlockedPassageNavigator(BasicNavigator):

    def __init__(self, node_name='blocked_passage_navigator'):
        super().__init__(node_name)
        # goal finale nel frame map
        self.declare_parameter('goal_x', 6.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('obstacle_check', 'map')  # map: ostacolo assente dalla mappa statica; sensors: scansione e telecamera
        self.declare_parameter('map_tolerance', 0.15)    # m, le celle di ostacolo così vicine a una parete della mappa sono parete
        self.declare_parameter('min_cells', 3)           # celle di ostacolo necessarie per accettare un ostacolo
        self.declare_parameter('wall_timeout', 10.0)     # s, a un recupero di Nav2 conta solo un muro visto così di recente
        self.declare_parameter('wall_range', 8.0)        # m, distanza massima tra la base e il muro visto
        self.declare_parameter('match_distance', 0.5)    # m, un segmento della scansione così vicino a un muro della telecamera è quel muro
        self.declare_parameter('approach_distance', 1.5) # m, centro della base dal muro prima dell'allineamento laser
        self.declare_parameter('approach_min_distance', 1.0)  # m, waypoint più vicino al muro, se più lontano non c'è spazio
        self.declare_parameter('face_tolerance', 0.5)    # rad, oltre questo angolo la base si gira verso il muro
        self.declare_parameter('turn_radius', 0.70)      # m, spazio per girare sul posto (angoli della base: 0,65 m)

        self.map = None
        # la mappa come array 2D (righe y, colonne x) e il conteggio delle celle non libere intorno a ogni cella
        # (free_in_map), calcolati una volta per mappa: lo SLAM pubblica una mappa nuova ogni map_update_interval (2 s)
        self.grid = None
        self.window = None
        self.window_k = None
        # map_server pubblica la mappa una volta sola, transient local: la riceve anche chi si iscrive dopo
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)

        # muri visti da lontano dalla telecamera: l'ultimo messaggio, l'istante della sua immagine una volta portato nel
        # frame map, e i muri ricordati, ognuno come posizione e yaw nel frame map con l'ultima volta che è stato visto
        self.walls_msg = None
        self.walls_stamp = None
        self.walls = []
        # muri posati dal braccio: posizioni nel frame map. Le immagini precedenti a walls_since non si usano
        self.placed = []
        self.walls_since = Time(clock_type=self.get_clock().clock_type)
        # muro che blocca il passaggio: posizione e yaw della sua normale nel frame map (dalla scansione se è stato
        # trovato lì, altrimenti dalla telecamera)
        self.blockage = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseArray, '/wall_detector/far', self.walls_callback, 10)
        # segmenti dell'ultima scansione lunghi quanto la faccia del muro (laser_align_node): l'ultimo messaggio e i
        # suoi segmenti come posizione e yaw della normale nel frame map, con l'istante della loro scansione
        self.segments_msg = None
        self.segments = []
        self.segments_stamp = None
        self.create_subscription(PoseArray, '/wall_segments', self.segments_callback, 10)

    def map_callback(self, msg):
        self.map = msg
        self.grid = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        self.window = None

    def wait_map(self):
        """Aspetta la prima mappa (map_server o SLAM)."""
        while self.map is None:
            rclpy.spin_once(self, timeout_sec=0.1)

    def map_cells(self, cx, cy, radius, condition):
        """Centri (array x, y nel frame map) delle celle della mappa nel quadrato di semilato radius attorno a (cx, cy)
        in cui vale condition (sui valori delle celle). Si legge solo quella parte della mappa, non tutta."""
        info = self.map.info
        res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
        c0 = max(int(math.floor((cx - radius - ox) / res)), 0)
        c1 = min(int(math.ceil((cx + radius - ox) / res)), info.width)
        r0 = max(int(math.floor((cy - radius - oy) / res)), 0)
        r1 = min(int(math.ceil((cy + radius - oy) / res)), info.height)
        if c0 >= c1 or r0 >= r1:
            return np.empty(0), np.empty(0)
        rows, cols = np.nonzero(condition(self.grid[r0:r1, c0:c1]))
        return ox + (cols + c0 + 0.5) * res, oy + (rows + r0 + 0.5) * res

    def to_map(self, header):
        """Trasformazione dal frame di un messaggio con stamp al frame map, all'istante del messaggio: la posa di quel
        frame in quell'istante viene dall'odometria (odom come frame fisso), la correzione dello SLAM (map -> odom) è
        l'ultima disponibile. slam_toolbox la pubblica in ritardo, e cercare map all'istante del messaggio
        richiederebbe un'estrapolazione nel futuro. Solleva TransformException se non è disponibile."""
        return self.tf_buffer.lookup_transform_full(
            'map', Time(), header.frame_id, Time.from_msg(header.stamp), 'odom')

    def walls_callback(self, msg):
        self.walls_msg = msg

    def pending_to_map(self, msg, done_stamp, what):
        """Trasformazione nel frame map (to_map) dell'ultimo messaggio di un topic, se è nuovo (stamp diverso da
        done_stamp); None se non c'è niente di nuovo o la trasformazione non è ancora disponibile. Si chiama nel ciclo
        di navigate, non nelle callback: l'odometria dell'istante del messaggio può arrivare qualche millisecondo dopo,
        e il listener TF di questo nodo la riceve solo tra due callback, quindi il messaggio si riprova al giro
        successivo. Avvisa solo se un messaggio resta senza trasformazione per più di 0,5 s: il rilevamento non
        avverrebbe mai."""
        if msg is None or msg.header.stamp == done_stamp:
            return None
        try:
            return self.to_map(msg.header)
        except TransformException as e:
            age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
            if age > 0.5:
                self.get_logger().warn(f'{what} skipped: {e}', throttle_duration_sec=2.0)
            return None

    def update_walls(self):
        """Muri visti dalla telecamera, nel frame map con la posa del braccio all'istante dell'immagine, così restano
        validi mentre la base si muove o gira. Un muro entro match_distance da uno ricordato è lo stesso muro visto di
        nuovo; uno entro match_distance da un muro posato dal braccio è quel muro, e si ignora."""
        transform = self.pending_to_map(self.walls_msg, self.walls_stamp, 'Walls seen by the camera')
        if transform is None:
            return
        self.walls_stamp = self.walls_msg.header.stamp
        if Time.from_msg(self.walls_stamp) < self.walls_since:
            return
        for pose in self.walls_msg.poses:
            p = do_transform_pose(pose, transform)
            x, y, yaw = p.position.x, p.position.y, yaw_of(p.orientation)
            if self.close_to(self.placed, x, y):
                continue
            known = self.close_to(self.walls, x, y)
            if not known:
                self.info(f'Wall seen by the camera at ({x:.2f}, {y:.2f}), yaw {yaw:.2f} rad, in the map frame')
            self.walls = [w for w in self.walls if w not in known] + [(x, y, yaw, self.get_clock().now())]

    def close_to(self, places, x, y, radius=None):
        """I luoghi (tuple che iniziano con x, y) entro radius dal punto (default match_distance), dal più vicino."""
        radius = self.param('match_distance') if radius is None else radius
        near = sorted(((math.hypot(p[0] - x, p[1] - y), p) for p in places), key=lambda n: n[0])
        return [p for d, p in near if d <= radius]

    def wall_placed(self, x, y):
        """Un muro è stato rimosso e posato in (x, y), frame map: non è più un ostacolo da togliere. I muri visti si
        dimenticano: quello rimosso non c'è più, e mentre il braccio lavora la telecamera vede il passaggio da vicino,
        dove parti dell'edificio possono sembrare un muro. Gli altri si rivedono dalla posa di trasporto."""
        self.placed.append((x, y))
        self.walls = []
        self.blockage = None
        self.walls_since = self.get_clock().now()

    def param(self, name):
        return self.get_parameter(name).value

    def make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        q = pose.pose.orientation
        q.x, q.y, q.z, q.w = quaternion_from_rpy(0.0, 0.0, yaw)
        return pose

    def segments_callback(self, msg):
        self.segments_msg = msg

    def update_segments(self):
        """Segmenti dell'ultima scansione lunghi quanto la faccia del muro, dal frame della base all'istante della
        scansione al frame map, una volta per scansione."""
        msg = self.segments_msg
        transform = self.pending_to_map(msg, self.segments_stamp, 'Wall segments of the scan')
        if transform is None:
            return
        self.segments = []
        for pose in msg.poses:
            p = do_transform_pose(pose, transform)
            self.segments.append((p.position.x, p.position.y, yaw_of(p.orientation)))
        self.segments_stamp = msg.header.stamp

    def wall_from_scan(self, point, wait=2.0):
        """Il segmento della scansione lungo quanto la faccia del muro più vicino a point (frame map), entro
        match_distance: (x, y, yaw della normale) nel frame map, oppure None. Usa una scansione fatta dopo la
        chiamata, quindi dopo un'eventuale rotazione della base; aspetta al massimo wait secondi."""
        since = self.get_clock().now()
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            msg = self.segments_msg
            if msg is None or Time.from_msg(msg.header.stamp) <= since:
                continue
            self.update_segments()
            if self.segments_stamp == msg.header.stamp:
                segments = self.close_to(self.segments, point[0], point[1])
                return segments[0] if segments else None
        return None

    def walls_near(self, base):
        """I muri visti dalla telecamera entro wall_range dalla base, dal più vicino."""
        self.update_walls()
        return [] if base is None else self.close_to(self.walls, base[0], base[1], self.param('wall_range'))

    def wall_in_scan(self, base):
        """Il muro più vicino trovato nella scansione e confermato dalla telecamera: (x, y, yaw della normale) nel frame
        map, oppure None. La telecamera distingue il muro da altri oggetti con una faccia della stessa lunghezza (la
        sua sommità è più bassa delle pareti dell'edificio); la scansione dà una posizione più precisa e la normale."""
        walls = self.walls_near(base)
        if walls:
            self.update_segments()
        for wall in walls:
            segments = self.close_to(self.segments, wall[0], wall[1])
            if segments:
                return segments[0]
        return None

    def wall_just_seen(self, base):
        """Il muro più vicino visto dalla telecamera meno di wall_timeout secondi fa, oppure None."""
        now = self.get_clock().now()
        for wall in self.walls_near(base):
            if (now - wall[3]).nanoseconds / 1e9 <= self.param('wall_timeout'):
                return wall[:3]
        return None

    def free_in_map(self, x, y):
        """Per array di punti (x, y) nel frame map: True dove tutte le celle della mappa entro map_tolerance sono
        libere. Si calcola su tutta la mappa insieme (NumPy), non cella per cella, e una sola volta per mappa."""
        info = self.map.info
        k = math.ceil(self.param('map_tolerance') / info.resolution)
        if self.window is None or self.window_k != k:
            # celle non libere (100 occupata, -1 sconosciuta); fuori dalla mappa conta come non libero
            padded = np.pad(self.grid != 0, k, constant_values=True).astype(np.int32)
            # celle non libere nella finestra (2k+1) x (2k+1) attorno a ogni cella, dall'immagine integrale
            s = np.pad(padded.cumsum(axis=0).cumsum(axis=1), ((1, 0), (1, 0)))
            w = 2 * k + 1
            self.window = s[w:, w:] - s[:-w, w:] - s[w:, :-w] + s[:-w, :-w]
            self.window_k = k
        window = self.window

        col = np.floor((x - info.origin.position.x) / info.resolution).astype(int)
        row = np.floor((y - info.origin.position.y) / info.resolution).astype(int)
        inside = (row >= 0) & (row < info.height) & (col >= 0) & (col < info.width)
        free = np.zeros(len(x), dtype=bool)
        free[inside] = window[row[inside], col[inside]] == 0
        return free

    def check_obstacle(self):
        """Il blocco è dovuto a un ostacolo che si può togliere? La sua posizione nel frame map, oppure None.

        sensors: il muro trovato quando il passaggio è risultato bloccato (scansione o telecamera).
        map: baricentro delle celle letali della costmap globale che sono libere nella mappa statica, senza quelle dei
        muri posati dal braccio. Con più di un ostacolo nuovo in vista è un punto tra di loro: i mondi con più muri
        vogliono obstacle_check sensors.
        """
        if self.param('obstacle_check') == 'sensors':
            return (self.blockage[0], self.blockage[1]) if self.blockage is not None else None

        self.wait_map()
        # il recupero che ha rivelato il blocco ha svuotato la costmap globale: si riprova mentre il lidar la riempie di nuovo
        min_cells = self.param('min_cells')
        for _ in range(10):
            costmap = self.getGlobalCostmap()
            m = costmap.metadata
            grid = np.asarray(costmap.data, dtype=np.uint8).reshape(m.size_y, m.size_x)
            j, i = np.nonzero(grid == 254)   # LETHAL_OBSTACLE
            # centri delle celle nel frame map
            x = m.origin.position.x + (i + 0.5) * m.resolution
            y = m.origin.position.y + (j + 0.5) * m.resolution
            free = self.free_in_map(x, y)
            for px, py in self.placed:
                free &= np.hypot(x - px, y - py) > self.param('match_distance')
            if np.count_nonzero(free) >= min_cells:
                return float(x[free].mean()), float(y[free].mean())
            time.sleep(0.5)
        return None

    def approach_pose(self, obstacle, base):
        """Posa davanti al muro lungo la sua normale, dalla parte della base, rivolta verso il muro: la base poi arriva
        dritta alla faccia del muro, come attraverso una porta (il waypoint vicino al bersaglio di Basiri et al., da cui
        parte l'allineamento laser). A approach_distance dal muro se lì la base può girare sul posto, altrimenti più
        vicino, fino a approach_min_distance: girando, gli angoli della base descrivono un cerchio di 0,65 m, quindi la
        mappa non deve avere ostacoli entro turn_radius. Se un posto così non c'è, quello con più spazio. Si legge solo
        la mappa intorno al muro: un ostacolo più lontano di approach_distance + turn_radius dal muro dista più di
        turn_radius da ogni waypoint, quindi non cambia la scelta."""
        normal = (math.cos(self.blockage[2]), math.sin(self.blockage[2]))
        if normal[0] * (base[0] - obstacle[0]) + normal[1] * (base[1] - obstacle[1]) < 0.0:
            normal = (-normal[0], -normal[1])
        # celle occupate della mappa (SLAM o mappa salvata), non della costmap globale: il recupero di Nav2 che può aver
        # rivelato il blocco ha appena svuotato la costmap, e il lidar non l'ha ancora riempita
        self.wait_map()
        a = self.param('approach_distance')
        turn_radius = self.param('turn_radius')
        # celle occupate (occupied_thresh di map_saver: 0.65) intorno al muro, centri nel frame map
        x, y = self.map_cells(obstacle[0], obstacle[1], a + turn_radius, lambda g: g >= 65)
        best = None
        while a >= self.param('approach_min_distance') - 1e-6:
            px, py = obstacle[0] + a * normal[0], obstacle[1] + a * normal[1]
            room = float(np.hypot(x - px, y - py).min()) if x.size else math.inf
            if best is None or room > best[2]:
                best = (px, py, room, a)
            if room >= turn_radius:
                break
            a -= 0.05
        px, py, room, a = best
        if room < turn_radius:
            self.warn(f'No room to turn in front of the wall: waypoint with {room:.2f} m to the closest obstacle')
        self.info(f'Waypoint {a:.2f} m in front of the wall, '
                  + (f'{room:.2f} m from the closest obstacle' if math.isfinite(room)
                     else f'no obstacle within {turn_radius:.2f} m'))
        return self.make_pose(px, py, math.atan2(-normal[1], -normal[0]))


    def face(self, point):
        """Gira la base sul posto verso point (frame map) con il behavior Spin di Nav2: il lidar vede solo il semipiano
        davanti alla base, e un recupero (spin) può aver lasciato il muro alle sue spalle."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException as e:
            self.warn(f'Base pose not available: {e}')
            return
        yaw = yaw_of(t.transform.rotation)
        bearing = math.atan2(point[1] - t.transform.translation.y, point[0] - t.transform.translation.x)
        angle = math.atan2(math.sin(bearing - yaw), math.cos(bearing - yaw))
        if abs(angle) < self.param('face_tolerance'):
            return
        self.info(f'Turning towards the wall by {angle:.2f} rad')
        self.turn(angle, 15)

    def turn(self, angle, time_allowance):
        """Gira la base sul posto di angle (rad) con il behavior Spin di Nav2, entro time_allowance secondi.
        True se la rotazione è stata completata."""
        self.spin(spin_dist=angle, time_allowance=time_allowance)
        return self.wait_task()

    def wait_task(self):
        """Aspetta la fine del compito di Nav2 in corso (goal, spin, annullamento), ricordando i muri visti nel
        frattempo. True se è riuscito."""
        while not self.isTaskComplete():
            self.update_walls()
        return self.getResult() == TaskResult.SUCCEEDED

    def go_to(self, pose):
        """Va a pose con Nav2, recuperi compresi. True se ci è arrivata."""
        self.goToPose(pose)
        return self.wait_task()

    def stop_navigation(self):
        """Annulla il goal, così la base si ferma, e ne aspetta il risultato: un goal mandato prima che arrivi verrebbe
        annullato anch'esso."""
        self.cancelTask()
        self.wait_task()

    def navigate(self, pose):
        """Va a pose con Nav2. Restituisce 'reached', 'failed' o 'blocked' (muro nella scansione, oppure un recupero
        causato dal muro: il goal viene annullato e la base si ferma), e l'ultima posizione della base nel frame map.
        Con 'blocked', self.blockage contiene il muro."""
        self.goToPose(pose)
        self.blockage = None
        base = None
        recoveries = 0
        camera = self.param('obstacle_check') == 'sensors'
        while not self.isTaskComplete():
            feedback = self.getFeedback()
            if not feedback:
                continue
            base = (feedback.current_pose.pose.position.x, feedback.current_pose.pose.position.y)
            # ambiente sconosciuto: muro trovato nella scansione e confermato dalla telecamera
            if camera:
                wall = self.wall_in_scan(base)
                if wall is not None:
                    self.stop_navigation()
                    self.blockage = wall
                    self.info(f'Wall in the scan at ({wall[0]:.2f}, {wall[1]:.2f}), confirmed by the camera: '
                              f'goal canceled')
                    return 'blocked', base
            # Nav2 ha avviato un nuovo recupero: il planner o il controller ha fallito, il percorso può essere bloccato
            if feedback.number_of_recoveries > recoveries:
                recoveries = feedback.number_of_recoveries
                if not camera:
                    self.stop_navigation()     # ostacolo cercato dopo nella costmap globale (check_obstacle)
                    return 'blocked', base
                wall = self.wall_just_seen(base)
                if wall is not None:
                    self.stop_navigation()
                    # la sola telecamera può sbagliare di 90 gradi lo yaw di un muro visto in parte (per esempio durante il
                    # giro iniziale): un segmento della scansione nello stesso punto dà posizione e normale
                    self.update_segments()
                    segments = self.close_to(self.segments, wall[0], wall[1])
                    self.blockage = segments[0] if segments else wall
                    self.info('Nav2 started a recovery with the wall seen by the camera close: goal canceled'
                              + (' (wall found in the scan)' if segments else ''))
                    return 'blocked', base
        if self.getResult() == TaskResult.SUCCEEDED:
            return 'reached', base
        return 'failed', base


def run(navigator):
    # attende che la navigazione sia del tutto attiva (come in reach_goal.py: AMCL ha già la posa iniziale)
    navigator.waitUntilNav2Active(localizer='smoother_server')

    # goal finale rivolto verso l'asse x della mappa
    outcome, base = navigator.navigate(navigator.make_pose(navigator.param('goal_x'), navigator.param('goal_y'), 0.0))
    if outcome == 'reached':
        navigator.info('Goal reached')
        return
    if outcome == 'failed':
        navigator.error('Goal failed')
        return

    navigator.warn('Path to the goal blocked: goal canceled')
    obstacle = navigator.check_obstacle()
    if obstacle is None:
        navigator.error('No removable obstacle found')
        return
    # la base è ferma dove è stato trovato il blocco: ora tocca a laser_align_node
    distance = math.hypot(obstacle[0] - base[0], obstacle[1] - base[1])
    navigator.info(f'Obstacle at ({obstacle[0]:.2f}, {obstacle[1]:.2f}) in the map frame, '
                   f'{distance:.2f} m from the base: passage blocked, run the laser alignment')


def main():
    rclpy.init()
    navigator = BlockedPassageNavigator()
    run(navigator)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
