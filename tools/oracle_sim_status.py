"""Read the local Fortress graph and check that feedback is advancing."""

import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState


def main():
    samples = {}

    def record(topic, stamp):
        value = stamp.sec * 10**9 + stamp.nanosec
        first, _ = samples.get(topic, (value, value))
        samples[topic] = (first, value)

    rclpy.init()
    node = rclpy.create_node('oracle_sim_status')
    try:
        node.create_subscription(
            Clock, '/clock', lambda msg: record('/clock', msg.clock), qos_profile_sensor_data,
        )
        node.create_subscription(
            JointState, '/joint_states',
            lambda msg: record('/joint_states', msg.header.stamp), qos_profile_sensor_data,
        )
        manager = node.create_client(ListControllers, '/controller_manager/list_controllers')
        response = None
        # Keep one DDS participant alive long enough for discovery and samples.
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if response is None and manager.service_is_ready():
                response = manager.call_async(ListControllers.Request())

        names = sorted(f'{ns.rstrip("/")}/{name}' for name, ns in
                       node.get_node_names_and_namespaces() if name != node.get_name())
        print('\n'.join(names))
        controllers = {}
        if response is not None and response.done():
            controllers = {item.name: item.state for item in response.result().controller}
        print(f'Controllers: {controllers}')
        required = ('joint_state_broadcaster', 'arm_trajectory_controller')
        bridges = names.count('/stm32_joystick_bridge')
        healthy = (names.count('/controller_manager') == 1 and bridges <= 1 and
                   all(controllers.get(name) == 'active' for name in required))
        for topic in ('/clock', '/joint_states', '/stm32_joy',
                      '/arm_trajectory_controller/joint_trajectory'):
            publishers = node.get_publishers_info_by_topic(topic)
            subscribers = [entry for entry in node.get_subscriptions_info_by_topic(topic)
                           if entry.node_name != node.get_name()]
            print(f'{topic}: publishers {[entry.node_name for entry in publishers]}, '
                  f'subscribers {[entry.node_name for entry in subscribers]}')
            if topic in ('/clock', '/joint_states'):
                first, last = samples.get(topic, (None, None))
                print(f'  timestamps (ns) {first} -> {last}')
                healthy &= len(publishers) == 1 and first is not None and last > first
            elif topic == '/stm32_joy' and bridges:
                healthy &= (len(publishers) == 1 and
                            sum(entry.node_name == 'sim_joystick' for entry in subscribers) == 1)
            elif topic.endswith('/joint_trajectory'):
                healthy &= sum(entry.node_name == 'arm_trajectory_controller'
                               for entry in subscribers) == 1
        return 0 if healthy else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
