"""Collect live ROS data and handle explicit operator commands in one node."""

import json
import math
import os
from time import monotonic

from controller_manager_msgs.srv import ListControllers
from control_msgs.msg import JointTrajectoryControllerState
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Joy
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory

JOINTS = tuple(f'joint_{index}' for index in range(1, 7))

class OperatorMonitor:
    def __init__(self, node, directory, serial_input, selectable_modes):
        self.node = node
        self.directory = directory
        self.serial_input = serial_input
        self.selectable_modes = selectable_modes
        self.panel = False
        self.latest = {}
        self.response = ''
        self.controllers = {}
        self.details = False
        self.request = self.list_request = None
        self.next_list = 0
        self.command_count = 0
        node.create_subscription(Joy, '/stm32_joy' if serial_input else '/joy',
                                 self.on_joy, qos_profile_sensor_data)
        node.create_subscription(JointState, '/joint_states', self.on_joint_state, qos_profile_sensor_data)
        node.create_subscription(JointTrajectoryControllerState, '/arm_trajectory_controller/controller_state',
                                 self.on_controller_state, qos_profile_sensor_data)
        node.create_subscription(JointTrajectory, '/arm_trajectory_controller/joint_trajectory',
                                 self.on_waypoint, 1)
        node.create_subscription(DiagnosticArray, '/sim_joystick/status',
                                 lambda msg: self.note('teleop', msg.status), 1)
        if serial_input:
            node.create_subscription(DiagnosticArray, '/stm32_joystick_bridge/status',
                                     lambda msg: self.note('bridge', msg.status), 1)
        self.mode_client = node.create_client(SetParametersAtomically, '/sim_joystick/set_parameters_atomically')
        self.rearm_client = node.create_client(Trigger, '/stm32_joystick_bridge/rearm')
        self.controller_client = node.create_client(ListControllers, '/controller_manager/list_controllers')
        self.motion_clients = {kind: node.create_client(Trigger, f'/sim_joystick/{service}')
                               for kind, service in [('home', 'home'), ('positive', 'step_positive'),
                                                     ('negative', 'step_negative'), ('stop', 'stop_motion')]}

    def note(self, key, value):
        self.latest[key] = (monotonic(), value)

    def recent(self, key, fallback, timeout=0.8):
        updated, value = self.latest.get(key, (-math.inf, fallback))
        return value if monotonic() - updated <= timeout else fallback

    def on_joy(self, message):
        valid = (len(message.axes) >= 2 and len(message.buttons) > 0
                 and all(-1 <= axis <= 1 for axis in message.axes[:2])
                 and message.buttons[0] in (0, 1))
        self.note('joystick', [*message.axes[:2], message.buttons[0]] if valid else None)

    def on_joint_state(self, message):
        self.note('positions', self.angles(message.name, message.position))

    @staticmethod
    def angles(names, values):
        return {name: math.degrees(value) for name, value in zip(names, values)
                if name in JOINTS and math.isfinite(value)}

    def on_controller_state(self, message):
        self.note('reference', self.angles(message.joint_names, message.reference.positions))

    def on_waypoint(self, message):
        if message.points:
            self.command_count += 1
            self.note('waypoint', self.angles(message.joint_names, message.points[-1].positions))

    def tick(self):
        for _ in range(7):
            rclpy.spin_once(self.node, timeout_sec=0)
        now = monotonic()
        if self.list_request is not None:
            deadline, future = self.list_request
            if future.done():
                self.controllers = {entry.name: entry.state for entry in future.result().controller}
                self.list_request = None
            elif now >= deadline:
                self.controller_client.remove_pending_request(future)
                self.controllers = {}
                self.list_request = None
        if self.list_request is None and now >= self.next_list:
            self.next_list = now + 2
            if self.controller_client.service_is_ready():
                self.list_request = (now + 1.5, self.controller_client.call_async(ListControllers.Request()))
            else:
                self.controllers = {}
        if self.request is not None:
            deadline, client, future, describe = self.request
            if future.done():
                self.response = describe(future.result())
                self.request = None
            elif now >= deadline:
                client.remove_pending_request(future)
                self.request = None
                self.response = 'İstek zaman aşımına uğradı. Canlı durumu kontrol edin.'

    def key(self, key):
        if key == 'd':
            self.details = not self.details
            return
        if key == 'r':
            if not self.serial_input:
                self.response = 'Bu oturumda seri bağlantı kullanılmıyor.'
                return

            def describe(result):
                if result.success:
                    return 'Açık yeniden kurma kabul edildi. Taze bırakma bekleniyor.'
                return f'Yeniden kurma reddedildi · {result.message}'
            self.send(self.rearm_client, Trigger.Request(), describe)
        elif self.selectable_modes and key in ('1', '2', '3'):
            self.select(pair=int(key))

    def select(self, *, pair=None, joint=0):
        def integer(name, value):
            return Parameter(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=value))

        parameters = [integer('individual_joint', joint)]
        if pair is not None:
            parameters.append(integer('mode', pair))

        def describe(result):
            if result.result.successful:
                label = f'joint_{joint}' if joint else f'Çift {pair}'
                return f'{label} seçildi. Deadman düğmesini bırakın ve joysticki ortalayın.'
            return f'Seçim reddedildi · {result.result.reason}'

        self.send(self.mode_client, SetParametersAtomically.Request(parameters=parameters), describe)

    def motion(self, kind):
        def describe(result):
            if result.success:
                return ('Durdurma istendi.' if kind == 'stop' else
                        'Deadman düğmesini basılı ve joysticki ortada tutun.')
            reasons = {
                'Need fresh feedback and an armed deadman with both axes centered':
                    'Deadman etkin olmalı ve iki eksen ortada kalmalı.',
                'Wait for the last joystick waypoint to finish': 'Son joystick hareketinin bitmesini bekleyin.',
                'Another operator motion is in progress': 'Bir operatör hareketi sürüyor.',
                'Select one individual joint for a manual step': 'Elle adım için bir eklem seçin.',
                'Step would exceed the allowed command range': 'Adım izin verilen sınırı aşar.',
            }
            return reasons.get(result.message, f'Hareket reddedildi · {result.message}')

        if kind == 'stop' and self.request is not None:
            _, client, future, _ = self.request
            client.remove_pending_request(future)
            self.request = None
        self.send(self.motion_clients[kind], Trigger.Request(), describe)

    def send(self, client, request, describe):
        if self.request is not None:
            return
        if client.service_is_ready():
            self.response = 'İstek gönderildi…'
            self.request = (monotonic() + 2, client, client.call_async(request), describe)
        else:
            self.response = 'ROS hizmeti şu anda erişilemiyor.'

    def snapshot(self, rviz):
        teleop = self.recent('teleop', [])
        values = {value.key: value.value for status in teleop for value in status.values}
        bridge = self.recent('bridge', [])
        joystick = self.recent('joystick', None, 0.3)
        link = bridge[0].message if bridge else 'offline'
        if (self.serial_input and link != 'receiving') or joystick is None:
            joystick = None
        return {
            'phase': 'running', 'domain': os.environ['ROS_DOMAIN_ID'], 'mode': values.get('mode', '—'),
            'selectable_modes': self.selectable_modes, 'panel': self.panel,
            'individual_joint': values.get('individual_joint', '0'),
            'motion': values.get('motion', 'idle'),
            'selection': values.get('selection', '—').replace(' ', ' / '),
            'link': link if self.serial_input else ('receiving' if joystick else 'offline'),
            'safety': teleop[0].message if teleop else 'offline', 'joystick': joystick,
            'positions': self.recent('positions', {}, 0.5), 'controllers': self.controllers,
            'reference': self.recent('reference', {}, 0.5),
            'waypoint': self.recent('waypoint', {}, 0.4), 'command_count': self.command_count,
            'response': self.response, 'rviz': 'çalışıyor' if rviz else 'kapalı',
        }


def write_snapshot(directory, data):
    pending = directory / '.operator.json'
    pending.write_text(json.dumps(data, allow_nan=False))
    pending.replace(directory / 'operator.json')
