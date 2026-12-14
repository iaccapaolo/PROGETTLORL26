#! /usr/bin/env python3
"""Coordinatore della missione: tutta la missione di sgombero, un passo dopo l'altro (fase 5, ambiente sconosciuto
nella fase 6.3, più muri nella fase 6.4).

La navigazione viene da blocked_passage.py (reach_goal.py del pacchetto del corso ros2_fra2mo); gli altri passi sono
goal delle action del progetto, mandati come nel client del tutorial ROS 2 "Writing an action server and client
(Python)":
0. braccio nella posa di trasporto: telecamera del polso rivolta in avanti, braccio dentro l'ingombro della base; in
   un ambiente sconosciuto la base poi gira sul posto, così il lidar vede tutto intorno prima del primo piano;
1. navigazione verso il goal finale con Nav2, finché il passaggio risulta bloccato (ostacolo che non è nella mappa
   salvata oppure, in un ambiente sconosciuto, muro trovato nella scansione e confermato dalla telecamera); in un
   ambiente sconosciuto, se il muro è più lontano di align_range, Nav2 porta poi la base a un waypoint davanti al
   muro (Basiri et al.);
2. allineamento della base davanti al muro (AlignBase, laser_align_node);
3. braccio nella posa di osservazione (MoveArm, arm_control_node);
4. lato del deposito dalla mappa, poi sequenza di presa (GraspStep, wall_grasp_node) e braccio di nuovo nella posa di
   trasporto. Dopo il lift il muro deve sparire dalla scansione (il lidar vede a 0,22 m dal pavimento, il muro
   sollevato è più in alto): se c'è ancora, la pinza lo lascia e la presa ricomincia;
5. di nuovo navigazione verso il goal finale: i passi 1-4 si ripetono per ogni muro trovato lungo la strada (fase 6.4).
Ogni passo ha un timeout; la missione si ferma al primo fallimento e dice dove.
"""

import math
import time

from action_msgs.msg import GoalStatus
from blocked_passage import BlockedPassageNavigator, quaternion_from_rpy, yaw_of
from husky_ur_interfaces.action import AlignBase, GraspStep, MoveArm
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.time import Time
from std_msgs.msg import Empty, String
from tf2_ros import TransformException


class MissionCoordinator(BlockedPassageNavigator):

    def __init__(self):
        super().__init__('mission_coordinator')
        self.declare_parameter('target_distance', 0.75)             # m, faccia del muro dal centro della base
        # pose del braccio per nome (config/mission.yaml): posizione del grasp point in arm_base_link, rollio, beccheggio, yaw
        for name in ('observation', 'travel'):
            self.declare_parameter(f'poses.{name}.position', [0.62, 0.0, 0.40])
            self.declare_parameter(f'poses.{name}.rpy', [0.0, math.pi, 0.0])
        self.declare_parameter('align_timeout', 60.0)               # s
        self.declare_parameter('step_timeout', 30.0)                # s, un moto del braccio o un passo di presa
        self.declare_parameter('retries', 3)                        # tentativi di approach, di grasp e della presa intera
        self.declare_parameter('lift_check_distance', 0.10)         # m, se la faccia è ancora nella scansione così vicino, non è sollevato
        self.declare_parameter('align_range', 2.0)                  # m, per i muri più lontani prima Nav2 fino a un waypoint
        self.declare_parameter('initial_spin', 2.0 * math.pi)       # rad di rotazione sul posto all'avvio (0: nessuna)
        # deposito a sinistra in arm_base_link, come deposit_position e deposit_yaw di wall_grasp_node; quello a destra è
        # la sua immagine speculare. Dimensioni del muro visto dall'alto: lungo il suo asse x e lungo l'asse y (lato lungo)
        self.declare_parameter('deposit_position', [-0.10, 0.65])   # m
        self.declare_parameter('deposit_yaw', math.pi / 2.0)        # rad
        self.declare_parameter('wall_size', [0.10, 0.40])           # m
        self.declare_parameter('deposit_side', 'left')              # lato preferito quando c'è posto da tutte e due le parti
        self.declare_parameter('deposit_margin', 0.15)              # m, nessun ostacolo così vicino al muro posato
        self.declare_parameter('deposit_room', 1.0)                 # m, più spazio di così conta allo stesso modo

        self.align_client = ActionClient(self, AlignBase, '/platform/align_base')
        self.move_client = ActionClient(self, MoveArm, '/arm/move_arm')
        self.grasp_client = ActionClient(self, GraspStep, '/arm/grasp_step')
        # pinza: rilascio dopo un lift fallito, e il suo stato (magnet_gripper.py)
        self.detach_publisher = self.create_publisher(Empty, '/arm/gripper/detach', 10)
        self.gripper_state = None
        self.create_subscription(String, '/arm/gripper/state', self.gripper_callback, 10)

    def gripper_callback(self, msg):
        self.gripper_state = msg.data

    def wait_for_servers(self):
        for name, client in (('align_base', self.align_client), ('move_arm', self.move_client),
                             ('grasp_step', self.grasp_client)):
            self.info(f'Waiting for the action server {name}...')
            client.wait_for_server()

    def run_action(self, client, goal, timeout, name):
        """Manda un goal e ne aspetta il risultato; lo annulla dopo timeout secondi. True se è riuscito."""
        start = self.get_clock().now()
        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=5.0)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.error(f'{name}: goal rejected (see the log of the server)')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=timeout)
        if not result_future.done():
            self.error(f'{name}: no result after {timeout:.0f} s, goal canceled')
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=5.0)
            return False

        response = result_future.result()
        duration = (self.get_clock().now() - start).nanoseconds / 1e9
        success = response.status == GoalStatus.STATUS_SUCCEEDED and response.result.success
        log = self.info if success else self.warn
        log(f'{name}: {response.result.message} ({duration:.1f} s)')
        return success

    def align(self, wall=None):
        """Base davanti al muro; wall: dove è stato visto nel frame map (telecamera), per trovarlo nella scansione."""
        goal = AlignBase.Goal()
        goal.target_distance = self.param('target_distance')
        if wall is not None:
            goal.wall_hint.header.frame_id = 'map'
            goal.wall_hint.point.x, goal.wall_hint.point.y = wall
        return self.run_action(self.align_client, goal, self.param('align_timeout'), 'Alignment')

    def move_arm(self, pose_name):
        """Braccio nella posa con questo nome (poses.<nome> in config/mission.yaml)."""
        goal = MoveArm.Goal()
        position = goal.pose.position
        orientation = goal.pose.orientation
        position.x, position.y, position.z = self.param(f'poses.{pose_name}.position')
        orientation.x, orientation.y, orientation.z, orientation.w = quaternion_from_rpy(
            *self.param(f'poses.{pose_name}.rpy'))
        return self.run_action(self.move_client, goal, self.param('step_timeout'), f'Arm to {pose_name}')

    def grasp_step(self, command, side=''):
        goal = GraspStep.Goal()
        goal.command = command
        goal.side = side
        return self.run_action(self.grasp_client, goal, self.param('step_timeout'), f'Grasp step {command}')

    def deposit_side(self):
        """Lato della base dove posare il muro, 'left' o 'right', dalla mappa (SLAM o mappa salvata): lì il muro posato,
        grande come il muro più deposit_margin intorno, non deve contenere celle occupate né muri posati prima. Un lato
        con celle sconosciute in quella zona viene dopo uno che non ne ha; tra due lati con posto vince quello con più
        spazio fino all'ostacolo più vicino (fino a deposit_room), poi deposit_side. None se non c'è posto da nessuna
        parte. Si legge solo la mappa intorno a ogni deposito: una cella più lontana dal centro di mezza diagonale del
        muro + deposit_room (o deposit_margin) è più lontana di così anche dal muro, quindi non cambia la scelta."""
        self.wait_map()
        try:
            t = self.tf_buffer.lookup_transform('map', 'arm_base_link', Time()).transform
        except TransformException as e:
            self.warn(f'Pose of the arm base not available: {e}; deposit on the {self.param("deposit_side")}')
            return self.param('deposit_side')
        base_yaw = yaw_of(t.rotation)
        px, py = self.param('deposit_position')
        half_x, half_y = 0.5 * self.param('wall_size')[0], 0.5 * self.param('wall_size')[1]
        margin = self.param('deposit_margin')
        radius = math.hypot(half_x, half_y) + max(self.param('deposit_room'), margin)
        sides = []
        for side, sign in (('left', 1.0), ('right', -1.0)):
            # muro posato su questo lato, nel frame map: centro e yaw
            c, s = math.cos(base_yaw), math.sin(base_yaw)
            cx = t.translation.x + c * px - s * sign * py
            cy = t.translation.y + s * px + c * sign * py
            yaw = base_yaw + sign * self.param('deposit_yaw')

            def distance(x, y):
                """Distanza dei punti dal rettangolo del muro posato (0 al suo interno)."""
                dx = (x - cx) * math.cos(yaw) + (y - cy) * math.sin(yaw)
                dy = -(x - cx) * math.sin(yaw) + (y - cy) * math.cos(yaw)
                return np.hypot(np.maximum(np.abs(dx) - half_x, 0.0), np.maximum(np.abs(dy) - half_y, 0.0))

            # celle occupate (occupied_thresh di map_saver: 0.65) e sconosciute intorno al muro posato
            occupied = self.map_cells(cx, cy, radius, lambda g: g >= 65)
            unknown = self.map_cells(cx, cy, radius, lambda g: g < 0)
            room = float(distance(*occupied).min()) if occupied[0].size else math.inf
            # muri posati prima, come punti: il loro centro, che dista dal bordo mezzo lato lungo
            for wx, wy in self.placed:
                room = min(room, float(distance(np.array(wx), np.array(wy))) - half_y)
            unseen = int(np.count_nonzero(distance(*unknown) < margin)) if unknown[0].size else 0
            sides.append((side, room, unseen))
        free = [entry for entry in sides if entry[1] >= margin]
        report = ', '.join((f'{side} {room:.2f} m' if math.isfinite(room) else f'{side} more than {radius:.2f} m')
                           + (f' ({unseen} unknown cells)' if unseen else '')
                           for side, room, unseen in sides)
        if not free:
            self.error(f'No room to set the wall down on either side of the base (closest obstacle: {report})')
            return None
        preferred = self.param('deposit_side')
        side = min(free, key=lambda e: (e[2] > 0, -min(e[1], self.param('deposit_room')), e[0] != preferred))[0]
        self.info(f'Deposit on the {side} (closest obstacle: {report})')
        return side

    def wall_face(self):
        """Faccia del muro davanti alla base allineata, dall'ultima scansione: (x, y) nel frame della base, oppure None.
        È il segmento della scansione più vicino al punto a target_distance davanti alla base, entro le tolleranze
        dell'allineamento."""
        msg = self.segments_msg
        if msg is None:
            return None
        faces = [(p.position.x, p.position.y) for p in msg.poses]
        faces = [f for f in faces if math.hypot(f[0] - self.param('target_distance'), f[1]) < 0.3]
        return min(faces, key=lambda f: math.hypot(f[0] - self.param('target_distance'), f[1]), default=None)

    def wall_lifted(self, face):
        """True se il muro non è più nella scansione dove c'era la sua faccia (face: (x, y) nel frame della base, che
        da allora non si è mossa). Il lidar vede a 0,22 m dal pavimento e il muro sollevato è più in alto: un muro
        ancora lì non è stato sollevato (magnete che non ha tenuto, muro scivolato). Aspetta una scansione fatta
        dopo il lift."""
        since = self.get_clock().now()
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            msg = self.segments_msg
            if msg is not None and Time.from_msg(msg.header.stamp) > since:
                distance = self.param('lift_check_distance')
                return not any(math.hypot(p.position.x - face[0], p.position.y - face[1]) < distance
                               for p in msg.poses)
        self.warn('No scan after the lift: the lift is not checked')
        return True

    def let_go(self):
        """Dopo una presa fallita: apre la pinza e riporta il braccio nella posa di osservazione, per rivedere il muro.
        True se il braccio ci è arrivato. La richiesta di detach parte comunque (magnet_gripper.py la ignora se non
        tiene nessun muro): lo stato 'attached' può arrivare qui un attimo dopo la fine del passo attach. Aspetta
        'detached' al massimo 3 s (non arriva se la pinza non teneva niente)."""
        self.detach_publisher.publish(Empty())
        deadline = time.monotonic() + 3.0
        while self.gripper_state != 'detached' and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.move_arm('observation')

    def pick_up(self):
        """approach, grasp, attach e lift, poi il controllo che il muro si sia staccato dal pavimento. True se il muro
        è sollevato. approach e grasp possono riuscire a un tentativo successivo: posa del muro rilevata un attimo dopo
        il moto, oppure muro spostato (il passo grasp fa un nuovo approach e finisce con success false)."""
        face = self.wall_face()
        if face is None:
            self.warn('Wall face not in the scan: the lift will not be checked')
        for command in ('approach', 'grasp'):
            for _ in range(self.param('retries')):
                if self.grasp_step(command):
                    break
                time.sleep(1.0)
            else:
                return False
        if not (self.grasp_step('attach') and self.grasp_step('lift')):
            return False
        if face is not None and not self.wall_lifted(face):
            self.warn('The wall is still on the floor after the lift (still in the scan)')
            return False
        if face is not None:
            self.info('Wall lifted: no longer in the scan')
        return True

    def remove_wall(self):
        """Lato del deposito, posa di osservazione, presa (ripetuta se il muro non si solleva), deposito, braccio di
        nuovo nella posa di trasporto. True se il muro è stato rimosso."""
        side = self.deposit_side()
        if side is None:
            return False
        if not self.move_arm('observation'):
            return False
        retries = self.param('retries')
        for attempt in range(1, retries + 1):
            if self.pick_up():
                break
            if attempt == retries or not self.let_go():
                self.error(f'Wall not picked up after {attempt} attempts')
                return False
            self.warn(f'Pick-up failed (attempt {attempt} of {retries}): grasp again')
        for command in ('place', 'lower'):
            if not self.grasp_step(command, side if command == 'place' else ''):
                return False
        # il muro è sotto il grasp point e sta per essere posato: qui resterà, nel frame map
        try:
            place = self.tf_buffer.lookup_transform('map', 'arm_grasp_point', Time()).transform.translation
        except TransformException as e:
            self.error(f'Deposit position not available: {e}')
            return False
        if not self.grasp_step('release'):
            return False
        # braccio nella posa di trasporto prima che la base riparta, passando per l'osservazione: il segmento diretto dal
        # deposito passa vicino alla singolarità di spalla (velocità dei giunti oltre i limiti dell'UR5e)
        if not (self.move_arm('observation') and self.move_arm('travel')):
            return False
        self.wall_placed(place.x, place.y)
        self.info(f'Wall set down at ({place.x:.2f}, {place.y:.2f}) in the map frame')
        return True

    def navigate_to(self, goal):
        """navigate, con un nuovo goal se fallisce. In un ambiente sconosciuto Nav2 può arrendersi prima che la
        telecamera abbia visto il muro (per esempio il planner fallisce a un angolo mentre la mappa si corregge)."""
        for attempt in range(1, self.param('retries') + 1):
            outcome, base = self.navigate(goal)
            if outcome != 'failed':
                break
            self.warn(f'Navigation failed without a wall in sight (attempt {attempt} of {self.param("retries")})')
        return outcome, base

    def base_position(self):
        """(x, y) di base_footprint nel frame map, oppure None."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time()).transform.translation
        except TransformException:
            return None
        return t.x, t.y

    def wall_pose_for_approach(self, obstacle, base):
        """Posizione del muro per il waypoint di avvicinamento, e se viene dalla scansione. La base si gira verso il
        muro; se il lidar ne trova la faccia, self.blockage prende posizione e normale della faccia. Se no la normale
        è la linea di vista dal muro alla base: da lontano l'imbardata della telecamera non è affidabile."""
        self.face(obstacle)
        segment = self.wall_from_scan(obstacle)
        if segment is not None:
            self.info(f'Wall face found in the scan at ({segment[0]:.2f}, {segment[1]:.2f}), normal {segment[2]:.2f} rad')
            self.blockage = segment
            return (segment[0], segment[1]), True
        self.info('Wall face not found in the scan: waypoint on the line of sight')
        self.blockage = (obstacle[0], obstacle[1], math.atan2(base[1] - obstacle[1], base[0] - obstacle[0]))
        return obstacle, False

    def clear_passage(self, obstacle, base):
        """Base davanti al muro in obstacle (frame map), poi rimozione del muro. True se il passaggio è libero."""
        # In un ambiente sconosciuto la base si ferma appena scansione e telecamera vedono il muro, fino a wall_range di
        # distanza. Come in Basiri et al. l'allineamento laser parte entro align_range dal muro (2 m nell'articolo); più
        # lontano, prima Nav2 porta la base a un waypoint davanti al muro. Se non ci riesce (per esempio non c'è spazio
        # per girare vicino a una parete) l'allineamento parte da dove si trova la base. All'allineamento si passa la
        # posizione del muro, per trovarlo nella scansione ovunque sia
        hint = None
        if self.param('obstacle_check') == 'sensors':
            hint = obstacle
            if math.hypot(obstacle[0] - base[0], obstacle[1] - base[1]) > self.param('align_range'):
                # da lontano la telecamera può sbagliare di 90 gradi l'imbardata di un muro visto in parte, e il
                # waypoint finirebbe di fianco al muro, davanti alla testata. Prima di calcolarlo la base si gira verso
                # il muro: se il lidar ne trova la faccia, posizione e normale vengono dalla scansione; se no il
                # waypoint va sulla linea di vista, e la normale si ricontrolla da lì, a 1,5 m dal muro
                obstacle, from_scan = self.wall_pose_for_approach(obstacle, base)
                if self.go_to(self.approach_pose(obstacle, base)):
                    self.info('Base in front of the wall')
                    if not from_scan:
                        here = self.base_position()
                        normal = self.blockage[2]
                        obstacle, from_scan = self.wall_pose_for_approach(obstacle, here or base)
                        if from_scan and abs(math.sin(self.blockage[2] - normal)) > math.sin(0.3):
                            self.info('Normal of the wall different from the line of sight: second waypoint')
                            if self.go_to(self.approach_pose(obstacle, here or base)):
                                self.info('Base in front of the wall')
                else:
                    self.warn('Approach with Nav2 failed: laser alignment from here')
                hint = obstacle
            # il lidar vede solo il semipiano davanti alla base: prima si gira verso il muro, nel caso un recupero di
            # Nav2 (spin) l'abbia lasciato alle spalle
            self.face(hint)
        if not self.align(hint):
            self.error('Mission failed: alignment')
            return False
        if not self.remove_wall():
            self.error('Mission failed: wall removal')
            return False
        return True


def run(coordinator):
    start = coordinator.get_clock().now()

    def elapsed():
        return (coordinator.get_clock().now() - start).nanoseconds / 1e9

    coordinator.waitUntilNav2Active(localizer='smoother_server')
    coordinator.wait_for_servers()
    # goal finale rivolto verso l'asse x della mappa
    goal = coordinator.make_pose(coordinator.param('goal_x'), coordinator.param('goal_y'), 0.0)

    # 0. Braccio nella posa di trasporto: la telecamera guarda avanti mentre la base si muove
    if not coordinator.move_arm('travel'):
        coordinator.error('Mission failed: arm to the travel pose')
        return

    # ambiente sconosciuto: le costmap contengono solo quello che vede il lidar, e il lidar vede solo il semipiano
    # davanti alla base. Un giro sul posto all'avvio mostra tutto l'intorno (fino a 10 m) alle costmap e allo SLAM,
    # così il primo piano conosce già le pareti intorno alla base invece di scoprirle lungo la strada
    spin_angle = coordinator.param('initial_spin')
    if coordinator.param('obstacle_check') == 'sensors' and spin_angle > 0.0:
        coordinator.info(f'Initial spin: turning on the spot by {spin_angle:.2f} rad')
        if coordinator.turn(spin_angle, 30):
            coordinator.info(f'Initial spin completed ({elapsed():.1f} s)')
        else:
            coordinator.warn('Initial spin not completed: navigation with what the lidar has seen')

    # 1-5. Navigazione finché il passaggio risulta bloccato, rimozione del muro, di nuovo navigazione, fino al goal
    removed = 0
    while True:
        outcome, base = coordinator.navigate_to(goal)
        if outcome == 'reached':
            break
        if outcome == 'failed':
            coordinator.error('Mission failed: navigation')
            return
        coordinator.warn('Path to the goal blocked: goal canceled')
        obstacle = coordinator.check_obstacle()
        if obstacle is None:
            # mappa salvata: Nav2 ha avviato un recupero, ma non c'è un ostacolo nuovo. Prima della prima rimozione la
            # causa è sconosciuta, quindi la missione fallisce. Dopo una rimozione il recupero può essere normale (per
            # esempio Nav2 che esce dal passaggio con il muro posato accanto alla base), quindi si rimanda il goal
            if removed > 0 and coordinator.go_to(goal):
                break
            coordinator.error('Mission failed: no removable obstacle found')
            return
        distance = math.hypot(obstacle[0] - base[0], obstacle[1] - base[1])
        coordinator.info(f'Obstacle {removed + 1} at ({obstacle[0]:.2f}, {obstacle[1]:.2f}) in the map frame, '
                         f'{distance:.2f} m from the base ({elapsed():.1f} s)')
        if not coordinator.clear_passage(obstacle, base):
            return
        removed += 1
        coordinator.info(f'Wall {removed} removed ({elapsed():.1f} s)')

        # il muro non è più nel passaggio: va tolto dalle costmap. Con lo SLAM le costmap contengono solo quello che
        # vede il lidar (niente strato statico, navigation.launch.py), quindi il passaggio vi risulta libero appena il
        # lidar lo vede, anche se la base è rimasta ferma durante la rimozione
        coordinator.clearAllCostmaps()
    coordinator.info(f'Mission completed in {elapsed():.1f} s, walls removed: {removed}')


def main():
    rclpy.init()
    coordinator = MissionCoordinator()
    run(coordinator)
    rclpy.shutdown()


if __name__ == '__main__':
    main()