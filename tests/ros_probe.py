"""Independent DDS subscriber: checks actual published data, not Python mocks."""
from collections import Counter
import math
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data as SENSOR
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, BatteryState, JointState
from tf2_msgs.msg import TFMessage


def require(ok, name):
    if not ok:
        raise RuntimeError('ROS: ' + name)


def main():
    rclpy.init(args=[])
    n = rclpy.create_node('foc_observer_test')
    got = Counter()
    tallies = {'clock': -1, 'height': 0., 'faults': 0, 'motors': False, 'signed': False}

    def on_clock(m):
        ns = m.clock.sec*10**9 + m.clock.nanosec
        require(ns > tallies['clock'] and ns % 125000 == 0, 'clock order / dt')
        tallies['clock'] = ns

    def on_motors(m):
        require(len(m.status) == 5, 'four motors + timing')
        for i in range(4):
            status = m.status[i]
            require(status.name.startswith(f'FOC/M{i}_'), 'motor labels')
            v = {kv.key: float(kv.value) for kv in status.values}
            require(10. <= v['bus'] <= 30., 'bus voltage')
            require(abs(v['u']+v['v']+v['w']) < 5.e-5, 'Kirchhoff phase sum')
            if status.message == 'FAULT':
                tallies['faults'] += 1
        if all(s.message == 'FOC' for s in m.status[:4]):
            tallies['motors'] = True

    def on_odom(m):
        require(m.header.frame_id == 'world' and m.child_frame_id == 'base_link', 'frames')
        tallies['height'] = max(m.pose.pose.position.z, tallies['height'])

    def on_rotors(m):
        require(len(m.velocity) == 4, 'speeds')
        if all(x * direction > 450 for x, direction in zip(m.velocity, (-1, 1, 1, -1))):
            tallies['signed'] = True

    def on_imu(m):
        q = m.orientation
        require(abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.) < 1.e-5, 'quaternion norm')
        require(math.isfinite(m.linear_acceleration.z), 'specific force')

    def on_pack(m):
        require(10. <= m.voltage <= 25.3 and math.isnan(m.current), 'modeled pack')

    def on_tf(m):
        require(bool(m.transforms), 'transform')

    def on_wind(m):
        require(math.isfinite(m.vector.x), 'wind')

    topics = {
        '/clock': (Clock, on_clock), '/foc/imu': (Imu, on_imu),
        '/foc/odom': (Odometry, on_odom), '/foc/wind': (Vector3Stamped, on_wind),
        '/foc/battery': (BatteryState, on_pack), '/foc/rotors': (JointState, on_rotors),
        '/foc/motors': (DiagnosticArray, on_motors), '/tf': (TFMessage, on_tf)
    }

    def handler(key, callback):
        def update(m):
            callback(m)
            got[key] += 1
        return update

    for topic, (kind, callback) in topics.items():
        n.create_subscription(kind, topic, handler(topic, callback), SENSOR)
    end = time.monotonic() + 42.
    try:
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=.1)
            if tallies['clock'] > 11*10**9 and all(got[key] > 30 for key in topics):
                break
        print('Received:', dict(got), tallies)
        require(all(got[key] > 30 for key in topics), 'topics')
        require(tallies['motors'] and tallies['height'] > .12 and tallies['signed'], 'takeoff')
        print('PASS independent ROS 2 Jazzy subscriber')
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
