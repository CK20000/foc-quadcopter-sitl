"""ROS 2 Jazzy telemetry, entirely off the motor/physics path."""
import argparse
import signal
from pathlib import Path
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR
from rclpy.signals import SignalHandlerOptions
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, BatteryState, JointState
from tf2_ros import TransformBroadcaster

from stream import FIELDS, STATES, POSITIONS, Stream, display, motor


def vector(msg, x, y, z):
    msg.x, msg.y, msg.z = x, y, z


def diagnostics(name, message, items, level=DiagnosticStatus.OK):
    return DiagnosticStatus(level=level, name=name, message=message, hardware_id='SITL',
                            values=[KeyValue(key=k, value=f'{v:.8g}') for k, v in items])


class Instruments(Node):
    def __init__(self):
        super().__init__('foc_flight_lab')
        self.clk = self.create_publisher(Clock, '/clock', SENSOR)
        self.imu = self.create_publisher(Imu, '/foc/imu', SENSOR)
        self.battery = self.create_publisher(BatteryState, '/foc/battery', SENSOR)
        self.motors = self.create_publisher(DiagnosticArray, '/foc/motors', SENSOR)
        self.rotors = self.create_publisher(JointState, '/foc/rotors', SENSOR)
        self.odom = self.create_publisher(Odometry, '/foc/odom', SENSOR)
        self.wind = self.create_publisher(Vector3Stamped, '/foc/wind', SENSOR)
        self.tf = TransformBroadcaster(self)

    def send(self, d):
        sec, ns = divmod(d['tick'] * 125000, 1000000000)
        stamp = Time(sec=sec, nanosec=ns)
        self.clk.publish(Clock(clock=stamp))
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, 'base_link'
        q = imu.orientation
        q.w, q.x, q.y, q.z = d['qw'], d['qx'], d['qy'], d['qz']
        vector(imu.angular_velocity, d['wx'], d['wy'], d['wz'])
        vector(imu.linear_acceleration, d['ax'], d['ay'], d['az'])
        self.imu.publish(imu)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, 'world'
        odom.child_frame_id = 'base_link'
        pose = odom.pose.pose
        pose.orientation = q
        vector(pose.position, d['x'], d['y'], d['z'])
        # Odometry.twist must be in the child frame. Rotate ENU velocity by q*.
        w, x, y, z = q.w, q.x, q.y, q.z
        a, b, c = d['vx'], d['vy'], d['vz']
        vector(odom.twist.twist.linear,
               (1-2*(y*y+z*z))*a + 2*(x*y+w*z)*b + 2*(x*z-w*y)*c,
               2*(x*y-w*z)*a + (1-2*(x*x+z*z))*b + 2*(y*z+w*x)*c,
               2*(x*z+w*y)*a + 2*(y*z-w*x)*b + (1-2*(x*x+y*y))*c)
        odom.twist.twist.angular = imu.angular_velocity
        self.odom.publish(odom)
        transform = TransformStamped()
        transform.header, transform.child_frame_id = odom.header, odom.child_frame_id
        transform.transform.rotation = q
        vector(transform.transform.translation, d['x'], d['y'], d['z'])
        self.tf.sendTransform(transform)
        wind = Vector3Stamped()
        wind.header = odom.header
        vector(wind.vector, d['wind_x'], d['wind_y'], d['wind_z'])
        self.wind.publish(wind)
        pack = BatteryState()
        pack.header = imu.header
        pack.voltage = d['pack']
        pack.present = True
        for field in ('current', 'percentage', 'temperature', 'capacity', 'charge', 'design_capacity'):
            setattr(pack, field, float('nan'))
        self.battery.publish(pack)
        rotors = JointState()
        rotors.header = imu.header
        rotors.name = [f'shaft_{i}' for i in range(4)]
        rotors.velocity = [d[f'm{i}_spin'] for i in range(4)]
        self.rotors.publish(rotors)
        report = DiagnosticArray()
        report.header = imu.header
        for i, location in enumerate(POSITIONS):
            m = motor(d, i)
            fault = int(d['fault_mask']) & (1 << i)
            level = DiagnosticStatus.ERROR if fault else DiagnosticStatus.OK
            report.status.append(diagnostics(f'FOC/M{i}_{location}', STATES[int(m['state'])],
                                             m.items(), level))
        issue = (d['stale'] or not d['connected'] or d['missed_logs'] or 0 < d['rtf'] < .97)
        report.status.append(diagnostics('FOC/timing', 'Check link or timing' if issue else 'running',
                                         [(k, d[k]) for k in FIELDS[20:]],
                                         DiagnosticStatus.WARN if issue else DiagnosticStatus.OK))
        self.motors.publish(report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--quiet', action='store_true')
    args = parser.parse_args()
    stream = Stream(Path.cwd())
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Instruments()
    running = True

    def interrupt(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGINT, interrupt)
    refresh = 0.
    terminal = sys.stdout.isatty() and not args.quiet
    if terminal:
        print('\x1b[2J\x1b[?25l', end='', flush=True)
    Path('ros.ready').touch()
    try:
        while running:
            row = stream.read()
            if row:
                node.send(row)
                now = time.monotonic()
                if terminal and now >= refresh:
                    display(row, stream.gaps)
                    refresh = now + .1
            rclpy.spin_once(node, timeout_sec=0.)
    finally:
        stream.close()
        if terminal:
            print('\x1b[?25h\n')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
