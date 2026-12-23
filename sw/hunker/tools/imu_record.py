#!/usr/bin/env python3
"""Read-only: record raw /imu (gyro + accel) to a CSV for offline gyro calibration.

Columns: t (s, header stamp), gx, gy, gz (rad/s), ax, ay, az (m/s^2)
Run (ROS env from the run_hunker.sh cache):
  set -a; . ~/hunker/.ros_env_cache; set +a; python3 -u tools/imu_record.py out.csv
Stop with Ctrl-C (or SIGINT).
"""
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class Rec(Node):
    def __init__(self, path):
        super().__init__("imu_record")
        self.f = open(path, "w")
        self.f.write("t,gx,gy,gz,ax,ay,az\n")
        self.n = 0
        self.create_subscription(Imu, "/imu", self.cb, qos_profile_sensor_data)
        # Since 2026-12-23 /imu carries no accel (0x2A only); it comes on /imu/accel.
        self.accel = None
        self.create_subscription(Imu, "/imu/accel", self.accel_cb, qos_profile_sensor_data)

    def accel_cb(self, m):
        self.accel = m.linear_acceleration

    def cb(self, m):
        if self.accel is None:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        w, a = m.angular_velocity, self.accel
        self.f.write("%.6f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f\n" % (t, w.x, w.y, w.z, a.x, a.y, a.z))
        self.n += 1
        if self.n % 3000 == 0:
            self.f.flush()
            print("%d samples" % self.n, flush=True)


def main():
    rclpy.init()
    node = Rec(sys.argv[1])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.f.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
