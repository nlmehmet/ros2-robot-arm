"""Translate joystick input into bounded Fortress trajectory waypoints."""

from dataclasses import dataclass
import math
import signal
from time import monotonic

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import JointState, Joy
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


COMMAND_PERIOD = 0.05
COMMAND_HORIZON = 0.20
FEEDBACK_TIMEOUT = 0.25
DEADZONE = 0.10
# Fortress can report a sub-microradian numerical overshoot at a physical stop.
STOP_FEEDBACK_EPSILON = 1e-6


def bounded_target(position, offset, lower, upper):
    target = position + offset
    # A measurement in the clearance band may move inward only if the bounded
    # step can enter the command range. Clamping an outward step would reverse it.
    if (position < lower and target < lower) or (position > upper and target > upper):
        return position
    return min(upper, max(lower, target))


JOINT_PAIRS = (('joint_1', 'joint_2'), ('joint_3', 'joint_4'), ('joint_5', 'joint_6'))


@dataclass(frozen=True)
class JointLimit:
    lower: float
    upper: float
    physical_lower: float
    physical_upper: float
    velocity: float

    def valid(self, rate):
        return (all(map(math.isfinite, vars(self).values()))
                and self.physical_lower <= self.lower < self.upper <= self.physical_upper
                and 0.0 < rate <= self.velocity)

    def contains_feedback(self, position):
        return (self.physical_lower - STOP_FEEDBACK_EPSILON <= position
                <= self.physical_upper + STOP_FEEDBACK_EPSILON)


class SimJoystick(Node):
    def __init__(self):
        super().__init__('sim_joystick')

        def startup_parameter(name, default):
            return self.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value

        self.paired = startup_parameter('paired', False)
        self.button = startup_parameter('deadman_button', 0)
        self.rate = startup_parameter('scale_rad_s', 0.4)
        self.timeout = startup_parameter('input_timeout_s', 0.25)
        if self.paired:
            self.limits = {
                name: JointLimit(*startup_parameter(f'limits.{name}', [0.0] * 5))
                for pair in JOINT_PAIRS for name in pair
            }
            self.axes = (0, 1)
            self.declare_parameter('mode', 1)
            self.add_on_set_parameters_callback(self.validate_mode)
        else:
            joint = startup_parameter('joint', '')
            lower = startup_parameter('lower_rad', 0.0)
            upper = startup_parameter('upper_rad', 0.0)
            self.limits = {joint: JointLimit(
                lower, upper,
                startup_parameter('physical_lower_rad', lower),
                startup_parameter('physical_upper_rad', upper),
                startup_parameter('max_rate_rad_s', 0.0),
            )}
            self.axes = (startup_parameter('axis', 0),)
        if ('' in self.limits or min(*self.axes, self.button) < 0
                or not all(limit.valid(self.rate) for limit in self.limits.values())
                or not COMMAND_PERIOD < self.timeout <= 1.0):
            raise ValueError('Invalid joystick mapping, simulation limits, rate or input timeout')
        if self.paired and self.mode not in (1, 2, 3):
            raise ValueError('Initial mode must be 1, 2 or 3')

        self.joy_at = self.position_at = self.clock_at = -math.inf
        self.clock_stamp = None
        self.mode_ready_at = None
        self.positions = {}
        self.disarm()
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Joy, 'joy', self.on_joy, latest)
        self.create_subscription(JointState, 'joint_states', self.on_state, latest)
        self.create_subscription(ClockMessage, 'clock', self.on_clock, latest)
        self.publisher = self.create_publisher(JointTrajectory, '~/joint_trajectory', 1)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(COMMAND_PERIOD, self.publish_command, clock=steady)
        if self.paired:
            self.status = self.create_publisher(DiagnosticArray, '~/status', 1)
            self.create_timer(0.25, self.publish_status, clock=steady)

    @property
    def mode(self):
        return self.get_parameter('mode').value if self.paired else 0

    @property
    def selection(self):
        return JOINT_PAIRS[self.mode - 1] if self.paired else tuple(self.limits)

    def validate_mode(self, parameters):
        mode = next((parameter for parameter in parameters if parameter.name == 'mode'), None)
        if mode is None:
            return SetParametersResult(successful=True)
        if len(parameters) != 1 or mode.type_ != Parameter.Type.INTEGER or mode.value not in (1, 2, 3):
            return SetParametersResult(successful=False, reason='Set mode alone to 1, 2 or 3')
        if mode.value != self.mode:
            self.disarm()
            # Let the last bounded waypoint expire in simulation time before
            # accepting the neutral release for another pair.
            if self.clock_stamp is not None:
                self.mode_ready_at = self.clock_stamp + round((COMMAND_HORIZON + COMMAND_PERIOD) * 1e9)
        return SetParametersResult(successful=True)

    def disarm(self):
        self.released = self.armed = False
        self.directions = (0.0,) * len(self.axes)

    def feedback_ready(self, now):
        return now - self.clock_at <= FEEDBACK_TIMEOUT and now - self.position_at <= FEEDBACK_TIMEOUT

    def on_clock(self, message):
        stamp = message.clock.sec * 10**9 + message.clock.nanosec
        if self.clock_stamp is not None:
            if stamp > self.clock_stamp:
                self.clock_at = monotonic()
            elif stamp < self.clock_stamp:
                self.clock_at = self.position_at = -math.inf
                self.mode_ready_at = None
                self.disarm()
        self.clock_stamp = stamp

    def on_state(self, message):
        if len(message.name) == len(message.position) and len(set(message.name)) == len(message.name):
            positions = dict(zip(message.name, message.position))
            if all(name in positions and limit.contains_feedback(positions[name])
                   for name, limit in self.limits.items()):
                self.positions = positions
                self.position_at = monotonic()
                return
        self.position_at = -math.inf
        self.disarm()

    def on_joy(self, message):
        now = monotonic()
        if now - self.joy_at > self.timeout:
            self.disarm()
        if (not self.feedback_ready(now) or max(self.axes) >= len(message.axes)
                or self.button >= len(message.buttons)
                or not all(-1.0 <= message.axes[axis] <= 1.0 for axis in self.axes)
                or message.buttons[self.button] not in (0, 1)):
            self.joy_at = -math.inf
            self.disarm()
            return
        self.joy_at = now
        directions = tuple(message.axes[axis] if abs(message.axes[axis]) > DEADZONE else 0.0
                           for axis in self.axes)
        neutral = not any(directions)
        if self.mode_ready_at is not None:
            if self.clock_stamp < self.mode_ready_at:
                self.disarm()
                return
            self.mode_ready_at = None
        if message.buttons[self.button] == 0:
            self.disarm()
            self.released = neutral or not self.paired
        elif self.released and (self.armed or neutral or not self.paired):
            self.armed = True
            self.directions = directions
        else:
            self.disarm()

    def publish_command(self):
        now = monotonic()
        if now - self.joy_at > self.timeout or not self.feedback_ready(now):
            self.disarm()
            return
        joints = []
        targets = []
        for joint, direction in zip(self.selection, self.directions):
            if direction == 0.0:
                continue
            position = self.positions[joint]
            limit = self.limits[joint]
            target = bounded_target(position, direction * self.rate * COMMAND_HORIZON,
                                    limit.lower, limit.upper)
            if target != position:
                joints.append(joint)
                targets.append(target)
        if joints:
            point = JointTrajectoryPoint(positions=targets)
            point.time_from_start.nanosec = round(COMMAND_HORIZON * 1e9)
            self.publisher.publish(JointTrajectory(joint_names=joints, points=[point]))

    def publish_status(self):
        now = monotonic()
        if not self.feedback_ready(now):
            state = 'feedback_stale'
        elif now - self.joy_at > self.timeout:
            state = 'input_stale'
        elif self.mode_ready_at is not None:
            state = 'finishing_waypoint'
        elif self.armed:
            state = 'armed'
        elif self.released:
            state = 'awaiting_press'
        else:
            state = 'awaiting_neutral_release'
        status = DiagnosticStatus(name='joystick_safety', message=state,
                                  level=DiagnosticStatus.OK if state == 'armed' else DiagnosticStatus.WARN)
        status.values = [KeyValue(key='mode', value=str(self.mode)),
                         KeyValue(key='selection', value=' '.join(self.selection))]
        self.status.publish(DiagnosticArray(status=[status]))


def main(args=None):
    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    previous_handlers = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    node = None
    try:
        node = SimJoystick()
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in previous_handlers.items():
            signal.signal(sig, handler)
