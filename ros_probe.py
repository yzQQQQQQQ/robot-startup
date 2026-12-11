"""Read-only ROS checks. Usage: ros_probe.py graph|state|data."""
from collections import Counter, defaultdict
import json
import math
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data


LIFECYCLE = (
    'lift_controller', 'map_server', 'amcl', 'bt_navigator',
    'controller_server', 'planner_server',
)


def spin_for(node, seconds, done=lambda: False):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline and not done():
        rclpy.spin_once(node, timeout_sec=.06)


def read_data(node):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan

    topics = {
        '/camera/color/image_raw': Image, '/camera/depth/image_raw': Image,
        '/camera/color/camera_info': CameraInfo,
        '/left/camera/image_raw': Image, '/right/camera/image_raw': Image,
        '/right/camera/camera_info': CameraInfo,
        '/joint_states': JointState, '/odom': Odometry,
        '/scan_filtered': LaserScan, '/imu/data_raw': Imu,
    }
    stamps = defaultdict(list)
    joint_stamps, camera = {}, {}

    def receive(message, topic):
        stamp = message.header.stamp
        ts = stamp.sec + stamp.nanosec * 1e-9
        if ts <= 0:
            return
        stamps[topic].append(ts)
        if isinstance(message, JointState):
            for name, position in zip(message.name, message.position):
                if math.isfinite(position):
                    joint_stamps[name] = max(joint_stamps.get(name, 0), ts)
        if isinstance(message, (Image, CameraInfo)):
            camera[topic] = {
                'frame': message.header.frame_id,
                'size': [message.width, message.height],
            }
            if isinstance(message, Image):
                camera[topic]['encoding'] = message.encoding

    for topic, cls in topics.items():
        node.create_subscription(cls, topic, lambda msg, key=topic: receive(msg, key),
                                 qos_profile_sensor_data)
    spin_for(node, 5)
    now = node.get_clock().now().nanoseconds * 1e-9
    fresh = lambda ts: 0 <= now - ts <= 1
    rgb, depth = '/camera/color/image_raw', '/camera/depth/image_raw'
    ci = '/camera/color/camera_info'
    profiles = [camera.get(topic, {}) for topic in (rgb, depth, ci)]
    aligned = (all(profiles) and len({p['frame'] for p in profiles}) == 1
               and bool(profiles[0]['frame']) and len({tuple(p['size']) for p in profiles}) == 1
               and profiles[1].get('encoding') == '16UC1')
    # Match distinct exposures rather than reusing one depth frame for several colors.
    i = j = pairs = 0
    a, b = sorted(set(stamps[rgb])), sorted(set(stamps[depth]))
    while i < len(a) and j < len(b):
        delta = a[i] - b[j]
        if abs(delta) <= .020:
            pairs += 1
            i += 1
            j += 1
        elif delta < 0:
            i += 1
        else:
            j += 1
    return {
        'topics': {topic: {
            'frames': len(stamps[topic]),
            'fresh': bool(stamps[topic]) and fresh(max(stamps[topic])),
            **camera.get(topic, {}),
        } for topic in topics},
        'fresh_joints': sorted(name for name, ts in joint_stamps.items() if fresh(ts)),
        'rgbd_aligned_profile': bool(aligned),
        'rgbd_pairs_20ms': pairs,
    }


def request_state(node, nodes):
    from lifecycle_msgs.srv import GetState
    from rcl_interfaces.srv import GetParameters

    queries = []
    for name in LIFECYCLE:
        if '/' + name in nodes:
            queries.append((name, '/' + name + '/get_state', GetState, GetState.Request(),
                            lambda reply: reply.current_state.label))
    if '/map_server' in nodes:
        queries.append(('map_file', '/map_server/get_parameters', GetParameters,
                        GetParameters.Request(names=['yaml_filename']),
                        lambda reply: reply.values[0].string_value))
    if '/move_group' in nodes:
        queries.append(('execution', '/move_group/get_parameters', GetParameters,
                        GetParameters.Request(names=['allow_trajectory_execution']),
                        lambda reply: reply.values[0].bool_value if reply.values[0].type == 1 else None))
    if '/controller_manager' in nodes:
        # The X5 installation may not include the ros2_control messages.
        try:
            from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
        except ImportError:
            pass
        else:
            queries.extend([
                ('controllers', '/controller_manager/list_controllers', ListControllers,
                 ListControllers.Request(), lambda reply: {c.name: c.state for c in reply.controller}),
                ('hardware', '/controller_manager/list_hardware_components', ListHardwareComponents,
                 ListHardwareComponents.Request(),
                 lambda reply: [{'name': h.name, 'state': h.state.label} for h in reply.component]),
            ])
    pending = []
    for key, service, cls, req, decode in queries:
        client = node.create_client(cls, service)
        pending.append((key, client.call_async(req), decode))
    spin_for(node, 3, lambda: all(f.done() for _, f, _ in pending))
    result = {}
    for key, future, decode in pending:
        try:
            result[key] = decode(future.result()) if future.done() else {'error': 'service timeout'}
        except Exception as exc:
            result[key] = {'error': str(exc)}
    return result


def main():
    mode = sys.argv[1]
    rclpy.init(args=[])
    node = rclpy.create_node('robot_startup_probe')
    try:
        spin_for(node, 1.4)
        counts = Counter(ns.rstrip('/') + '/' + name for name, ns in node.get_node_names_and_namespaces())
        result = {'nodes': sorted(counts), 'duplicates': sorted(name for name, count in counts.items() if count > 1)}
        if mode in ('state', 'data'):
            result.update(request_state(node, counts))
        if mode == 'data':
            result.update(read_data(node))
        print(json.dumps(result))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
