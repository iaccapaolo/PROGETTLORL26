#! /usr/bin/env python3
"""Avvia la simulazione, in pausa al lancio, solo quando il robot è pronto (fase 6.4).

Sostituisce gli spawner di controller_manager e l'avvio dopo un tempo fisso. Uno spawner la cui prima richiesta resta
senza risposta (può perdersi mentre i nodi si stanno ancora scoprendo) riprova solo dopo il suo timeout, 30 s: nel
frattempo la simulazione era partita, e il braccio, senza coppie, era caduto. Qui niente dipende dal tempo:
1. i controller si caricano e si configurano guardando il loro stato dopo ogni richiesta, così una risposta persa non fa danni;
2. i muri, attaccati alla pinza appena il robot compare, si staccano;
3. si chiede l'attivazione, poi si avvia la simulazione: i controller si attivano al suo primo passo.
"""

import subprocess
import time

from controller_manager_msgs.srv import ConfigureController, ListControllers, LoadController, SwitchController
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String


class SimulationStarter(Node):

    def __init__(self):
        super().__init__('simulation_starter')
        self.declare_parameter('world', 'arena')
        self.declare_parameter('walls', ['wall_1'])
        self.declare_parameter('controllers', ['joint_state_broadcaster'])
        self.declare_parameter('timeout', 60.0)          # s, tempo reale, per ogni fase
        self.controllers = self.get_parameter('controllers').value
        self.service_clients = {
            name: self.create_client(service, f'/controller_manager/{name}')
            for name, service in (('list_controllers', ListControllers), ('load_controller', LoadController),
                                  ('configure_controller', ConfigureController),
                                  ('switch_controller', SwitchController))}
        self.detached = set()
        self.detach_publishers = {}
        for wall in self.get_parameter('walls').value:
            self.detach_publishers[wall] = self.create_publisher(Empty, f'/arm/gripper/{wall}/detach', 10)
            self.create_subscription(String, f'/arm/gripper/{wall}/state',
                                     lambda msg, wall=wall: self.state_callback(wall, msg), 10)

    def state_callback(self, wall, msg):
        if msg.data == 'detached':
            self.detached.add(wall)

    def call(self, name, request):
        """Risposta di un servizio di controller_manager, oppure None se non arriva entro 2 s."""
        client = self.service_clients[name]
        if not client.wait_for_service(timeout_sec=2.0):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        return future.result() if future.done() else None

    def wait_until(self, step):
        """Ripete step finché non restituisce True. False dopo timeout secondi."""
        end = time.monotonic() + self.get_parameter('timeout').value
        while time.monotonic() < end:
            if step():
                return True
            rclpy.spin_once(self, timeout_sec=0.2)
        return False

    def states(self):
        answer = self.call('list_controllers', ListControllers.Request())
        return None if answer is None else {c.name: c.state for c in answer.controller}

    def configure(self):
        """Una richiesta per il primo controller non ancora configurato. True quando lo sono tutti."""
        states = self.states()
        if states is None:
            return False
        for name in self.controllers:
            if name not in states:
                self.call('load_controller', LoadController.Request(name=name))
                return False
            if states[name] == 'unconfigured':
                self.call('configure_controller', ConfigureController.Request(name=name))
                return False
        return True

    def detach(self):
        """Richiesta di detach ai muri ancora attaccati. True quando non ce ne sono più."""
        for wall, publisher in self.detach_publishers.items():
            if wall not in self.detached:
                publisher.publish(Empty())
        return len(self.detached) == len(self.detach_publishers)

    def unpause(self):
        world = self.get_parameter('world').value
        answer = subprocess.run(
            ['ign', 'service', '-s', f'/world/{world}/control', '--reqtype', 'ignition.msgs.WorldControl',
             '--reptype', 'ignition.msgs.Boolean', '--timeout', '3000', '--req', 'pause: false'],
            capture_output=True, text=True)
        return 'data: true' in answer.stdout

    def active(self):
        states = self.states()
        return states is not None and all(states.get(name) == 'active' for name in self.controllers)

    def run(self):
        """True se la simulazione è in corso con i controller attivi."""
        log = self.get_logger()
        if not self.wait_until(self.configure):
            log.error('Simulation not started: controllers not configured')
            return False
        if not self.wait_until(self.detach):
            log.error('Simulation not started: walls not detached from the gripper')
            return False
        switch = self.service_clients['switch_controller']
        if not switch.wait_for_service(timeout_sec=self.get_parameter('timeout').value):
            log.error('Simulation not started: controllers cannot be activated')
            return False
        # la risposta arriva dopo il primo passo di simulazione: la richiesta si manda senza aspettarla
        request = SwitchController.Request(
            activate_controllers=self.controllers, strictness=SwitchController.Request.STRICT)
        request.timeout.sec = 20
        future = switch.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        if not self.wait_until(self.unpause):
            log.error('Simulation not started: no answer from Gazebo')
            return False
        if not self.wait_until(self.active):
            log.error('Simulation started, but the controllers are not active')
            return False
        log.info('Simulation started, controllers active')
        return True


def main():
    rclpy.init()
    success = SimulationStarter().run()
    rclpy.shutdown()
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
