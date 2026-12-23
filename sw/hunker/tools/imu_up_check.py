#!/usr/bin/env python3
"""Read-only IMU check: fused "up" vs accelerometer "up", per heading.

Listens to /imu (sends nothing to the motors) and prints, twice a second:
  hdg      fusion yaw, degrees (only to tell headings apart)
  fused    world up in the IMU frame from the quaternion, as angles of up from the
           y-z plane / x-z plane / x-y plane (asin of each component), degrees
  accel    the same from the accelerometer direction alone (scale error cancels)
  diff     angle between the two vectors, degrees

With the robot still, fused and accel should agree. A diff that changes with heading
means the fusion's idea of "up" is off; a constant one is a sensor/mount offset.

Run (ROS env from the run_hunker.sh cache):
  set -a; . ~/hunker/.ros_env_cache; set +a; python3 tools/imu_up_check.py
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def deg(a):
    return math.degrees(a)


class UpCheck(Node):
    def __init__(self):
        super().__init__("imu_up_check")
        self.n = 0
        self.f = [0.0, 0.0, 0.0]
        self.a = [0.0, 0.0, 0.0]
        self.hdg = 0.0
        self.create_subscription(Imu, "/imu", self.cb, qos_profile_sensor_data)
        # Since 2026-12-23 /imu carries no accel (0x2A only); it comes on /imu/accel.
        self.accel = None
        self.create_subscription(Imu, "/imu/accel", self.accel_cb, qos_profile_sensor_data)
        self.create_timer(0.5, self.report)

    def accel_cb(self, m):
        self.accel = m.linear_acceleration

    def cb(self, m):
        if self.accel is None:
            return
        q = m.orientation
        n = math.sqrt(q.w**2 + q.x**2 + q.y**2 + q.z**2)
        if n < 0.5:
            return
        w, x, y, z = q.w / n, q.x / n, q.y / n, q.z / n
        u = (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y))
        acc = self.accel
        an = math.sqrt(acc.x**2 + acc.y**2 + acc.z**2)
        if an < 1.0:
            return
        a = (acc.x / an, acc.y / an, acc.z / an)
        # Running average over each 0.5 s report.
        for i in range(3):
            self.f[i] += u[i]
            self.a[i] += a[i]
        self.n += 1
        self.hdg = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def report(self):
        if self.n == 0:
            print("no /imu data", flush=True)
            return
        f = [v / self.n for v in self.f]
        a = [v / self.n for v in self.a]
        nf = math.sqrt(sum(v * v for v in f))
        na = math.sqrt(sum(v * v for v in a))
        f = [v / nf for v in f]
        a = [v / na for v in a]
        dot = max(-1.0, min(1.0, sum(p * q for p, q in zip(f, a))))
        fa = [deg(math.asin(max(-1.0, min(1.0, v)))) for v in f]
        aa = [deg(math.asin(max(-1.0, min(1.0, v)))) for v in a]
        print("hdg %7.1f | fused x %6.2f y %6.2f z %6.2f | accel x %6.2f y %6.2f z %6.2f | diff %5.2f"
              % (deg(self.hdg), *fa, *aa, deg(math.acos(dot))), flush=True)
        self.n = 0
        self.f = [0.0, 0.0, 0.0]
        self.a = [0.0, 0.0, 0.0]


def main():
    rclpy.init()
    node = UpCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
