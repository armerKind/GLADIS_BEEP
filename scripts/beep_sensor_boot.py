#!/usr/bin/env python3
"""Report systemd readiness only after the actual sensor-only launch publishes scans."""
from math import isfinite
from glob import iglob
import os
from pathlib import Path
import signal
import socket
import subprocess
import time


class BootScans:
    def __init__(self):
        self.previous = None
        self.consecutive = 0

    def observe(self, msg, now):
        header = msg.header
        stamp = header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
        if (header.frame_id != 'laser_frame' or stamp <= 0 or len(msg.ranges) < 20
                or not any(isfinite(r) and msg.range_min <= r <= msg.range_max for r in msg.ranges)):
            self.previous, self.consecutive = None, 0
            return
        prev = self.previous
        if prev is None:
            self.consecutive = 1
        elif stamp > prev[0]:
            self.consecutive = self.consecutive + 1 if 0 < now - prev[1] <= .6 else 1
        else:
            # Repeated or backwards sensor stamps don't refresh readiness.
            return
        self.previous = (stamp, now)

    def ready(self, now):
        return self.consecutive >= 3 and self.previous is not None and 0 <= now - self.previous[1] <= .6


def wait_for_scans(proc, spins, clock, scans, timeout_s=14.):
    end = clock() + timeout_s
    while proc.poll() is None and clock() < end:
        spins(min(.25, max(0., end - clock())))
        now = clock()
        if now < end and proc.poll() is None and scans.ready(now):
            return True
    return False


def notify_ready():
    address = os.environ.get('NOTIFY_SOCKET')
    if not address:
        raise RuntimeError('sensor boot requires systemd notification socket')
    if address.startswith('@'):
        address = '\0' + address[1:]
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
        sock.connect(address)
        sock.sendall(b'READY=1\nSTATUS=MS200 published three distinct recent scans')


def terminate_launch(proc):
    # Signal the isolated ROS process group, never another service or device.
    try:
        os.killpg(proc.pid, signal.SIGINT)  # ROS launch handles Ctrl-C as orderly child shutdown.
    except ProcessLookupError:
        pass
    try:
        proc.wait(timeout=3.)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.wait(timeout=2.)


def visible_lidar_owners():
    owners = set()
    for descriptor in iglob('/proc/[0-9]*/fd/*'):
        try:
            if os.readlink(descriptor) == '/dev/ttyAMA1':
                owners.add(int(descriptor.split('/')[2]))
        except OSError:
            pass  # Includes raced descriptor closes and inaccessible unrelated users.
    return owners


def main():
    import rclpy  # pyright: ignore[reportMissingImports]  # Installed on the Pi only.
    from rclpy.qos import qos_profile_sensor_data  # pyright: ignore[reportMissingImports]
    from sensor_msgs.msg import LaserScan  # pyright: ignore[reportMissingImports]

    def stop(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    launch_file = Path(__file__).with_name('beep_sensor_stack.launch.py')
    rclpy.init()
    node = None
    proc = None
    try:
        for attempt in (1, 2):
            if visible_lidar_owners():
                raise RuntimeError('refusing duplicate MS200 serial owner')
            scans = BootScans()
            node = rclpy.create_node('beep_ms200_startup_check')
            node.create_subscription(LaserScan, '/scan', lambda msg: scans.observe(msg, time.monotonic()),
                                     qos_profile_sensor_data)
            proc = subprocess.Popen(['ros2', 'launch', str(launch_file)], start_new_session=True)
            if (wait_for_scans(proc, lambda seconds: rclpy.spin_once(node, timeout_sec=seconds), time.monotonic, scans)
                    and [info.node_name for info in node.get_publishers_info_by_topic('/scan')] == ['MS200']):
                break
            print(f'MS200 startup attempt {attempt} did not verify one live scan source', flush=True)
            terminate_launch(proc)
            proc = None
            node.destroy_node()
            node = None
        else:
            raise RuntimeError('MS200 did not produce fresh scans after two attempts')
        notify_ready()
        # Do not keep a second scan consumer active after commissioning the boot.
        node.destroy_node()
        node = None
        rclpy.shutdown()
        proc.wait()
        # A launch exit is unexpected until systemd actually stops the service.
        raise RuntimeError('sensor-only launch exited')
    except KeyboardInterrupt:
        return 0
    finally:
        if node is not None:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        if proc is not None:
            terminate_launch(proc)


if __name__ == '__main__':
    raise SystemExit(main())
