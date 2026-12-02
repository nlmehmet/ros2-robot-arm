"""Collect live ROS data and handle explicit operator commands in one node."""

import json
import math
import os
from time import monotonic

from controller_manager_msgs.srv import ListControllers
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Joy
from std_srvs.srv import Trigger

class OperatorMonitor:
    def __init__(self, node, directory, serial_input):
        self.node = node
        self.directory = directory
        self.serial_input = serial_input
        self.latest = {}
        self.response = ''
        self.controllers = {}
        self.details = False
        self.request = self.list_request = None
        self.next_list = 0
        node.create_subscription(Joy, '/stm32_joy' if serial_input else '/joy',
                                 self.on_joy, qos_profile_sensor_data)
        node.create_subscription(JointState, '/joint_states', self.on_joint_state, qos_profile_sensor_data)
        node.create_subscription(DiagnosticArray, '/sim_joystick/status',
                                 lambda msg: self.note('teleop', msg.status), 1)
        if serial_input:
            node.create_subscription(DiagnosticArray, '/stm32_joystick_bridge/status',
                                     lambda msg: self.note('bridge', msg.status), 1)
        self.mode_client = node.create_client(SetParametersAtomically, '/sim_joystick/set_parameters_atomically')
        self.rearm_client = node.create_client(Trigger, '/stm32_joystick_bridge/rearm')
        self.controller_client = node.create_client(ListControllers, '/controller_manager/list_controllers')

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
        names = {f'joint_{index}' for index in range(1, 7)}
        positions = {name: math.degrees(value) for name, value in zip(message.name, message.position)
                     if name in names and math.isfinite(value)}
        self.note('positions', positions)

    def tick(self):
        for _ in range(5):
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
        if key not in ('1', '2', '3', 'r') or self.request is not None:
            return
        if key == 'r':
            if not self.serial_input:
                self.response = 'Bu oturumda seri bağlantı kullanılmıyor.'
                return
            client, request = self.rearm_client, Trigger.Request()

            def describe(result):
                if result.success:
                    return 'Açık yeniden kurma kabul edildi. Taze bırakma bekleniyor.'
                return f'Yeniden kurma reddedildi · {result.message}'
        else:
            if self.snapshot(False)['mode'] == key:
                self.response = f'Mod {key} zaten seçili.'
                return
            client = self.mode_client
            value = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=int(key))
            request = SetParametersAtomically.Request(parameters=[Parameter(name='mode', value=value)])

            def describe(result):
                if result.result.successful:
                    return f'Mod {key} seçildi. Deadman ve joysticki bırakıp ortalayın.'
                return f'Mod seçilemedi · {result.result.reason}'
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
            'selection': values.get('selection', '—').replace(' ', ' / '),
            'link': link if self.serial_input else ('receiving' if joystick else 'offline'),
            'safety': teleop[0].message if teleop else 'offline', 'joystick': joystick,
            'positions': self.recent('positions', {}, 0.5), 'controllers': self.controllers,
            'response': self.response, 'rviz': 'çalışıyor' if rviz else 'kapalı',
        }


def write_snapshot(directory, data):
    pending = directory / '.operator.json'
    pending.write_text(json.dumps(data, allow_nan=False))
    pending.replace(directory / 'operator.json')
