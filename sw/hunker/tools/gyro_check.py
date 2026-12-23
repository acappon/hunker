#!/usr/bin/env python3
"""Read-only gyro check: does integrating the gyro keep track of "up"?

Listens to /imu (sends nothing to the motors). Each time the robot goes still -> moving ->
still again, it prints one line:
  turned     rotation about the vertical during the move (gyro . up), degrees
  rotated    total rotation angle integrated from the gyro, degrees
  up error   angle between the gyro-predicted "up" and the accelerometer's "up", degrees,
             with its pitch part (tilt = asin(up.x), + = predicted tilt higher than accel)
With a good gyro the up error stays well under 1 deg after any hand move.

Run (ROS env from the run_hunker.sh cache):
  set -a; . ~/hunker/.ros_env_cache; set +a; python3 -u tools/gyro_check.py
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

STILL_RATE = math.radians(2.0)    # |gyro| below this counts as still
STILL_TIME = 1.0                  # s of stillness before a move counts as finished
MOVE_RATE = math.radians(8.0)     # |gyro| above this starts a move


def norm(v):
    n = math.sqrt(sum(c * c for c in v))
    return [c / n for c in v]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def angle(a, b):
    return math.degrees(math.acos(max(-1.0, min(1.0, sum(x * y for x, y in zip(a, b))))))


class GyroCheck(Node):
    def __init__(self):
        super().__init__("gyro_check")
        self.t_last = None
        self.state = "still"       # still / moving / settling
        self.acc_sum = [0.0, 0.0, 0.0]
        self.acc_n = 0
        self.up_ref = None         # accel up at the end of the last still period
        self.u = None              # gyro-propagated up during a move
        self.turned = 0.0
        self.rotated = 0.0
        self.still_since = None
        self.moves = 0
        self.create_subscription(Imu, "/imu", self.cb, qos_profile_sensor_data)
        # Since 2026-12-23 /imu carries no accel (0x2A only); it comes on /imu/accel.
        self.accel = None
        self.create_subscription(Imu, "/imu/accel", self.accel_cb, qos_profile_sensor_data)
        print("waiting for the robot to be still...", flush=True)

    def accel_cb(self, m):
        self.accel = m.linear_acceleration

    def cb(self, m):
        if self.accel is None:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.t_last is None else min(max(t - self.t_last, 0.0), 0.02)
        self.t_last = t
        w = [m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z]
        a = [self.accel.x, self.accel.y, self.accel.z]
        if math.sqrt(sum(c * c for c in a)) < 1.0:
            return
        a = norm(a)
        wn = math.sqrt(sum(c * c for c in w))

        if self.u is not None:
            c = cross(self.u, w)                       # du/dt = u x w
            self.u = norm([self.u[i] + c[i] * dt for i in range(3)])
            self.turned += sum(self.u[i] * w[i] for i in range(3)) * dt
            self.rotated += wn * dt

        if self.state == "still":
            if wn > MOVE_RATE and self.up_ref is not None:
                self.state = "moving"
                self.u = list(self.up_ref)
                self.turned = self.rotated = 0.0
            else:
                self.acc_sum = [self.acc_sum[i] + a[i] for i in range(3)]
                self.acc_n += 1
                if self.acc_n >= 300:                  # ~1 s of still data
                    self.up_ref = norm(self.acc_sum)
                    if not getattr(self, "announced", False):
                        self.announced = True
                        print("ready: move it, then hold still ~2 s; one line per move", flush=True)
                    self.acc_sum = [0.0, 0.0, 0.0]
                    self.acc_n = 0
        elif self.state == "moving":
            if wn < STILL_RATE:
                if self.still_since is None:
                    self.still_since = t
                elif t - self.still_since > STILL_TIME:
                    self.state = "settling"
                    self.acc_sum = [0.0, 0.0, 0.0]
                    self.acc_n = 0
            else:
                self.still_since = None
        elif self.state == "settling":
            if wn > MOVE_RATE:                         # moved again before we finished: keep going
                self.state = "moving"
                self.still_since = None
                return
            self.acc_sum = [self.acc_sum[i] + a[i] for i in range(3)]
            self.acc_n += 1
            if self.acc_n >= 150:                      # 0.5 s averaged accel
                acc_up = norm(self.acc_sum)
                self.moves += 1
                pitch = math.degrees(math.asin(self.u[0]) - math.asin(acc_up[0]))
                print("move %2d: turned %+7.1f deg, rotated %6.1f deg | up error %5.2f deg (pitch %+5.2f) | tilt now %5.1f deg"
                      % (self.moves, math.degrees(self.turned), math.degrees(self.rotated),
                         angle(self.u, acc_up), pitch, math.degrees(math.asin(acc_up[0]))), flush=True)
                self.up_ref = acc_up
                self.u = None
                self.still_since = None
                self.state = "still"
                self.acc_sum = [0.0, 0.0, 0.0]
                self.acc_n = 0


def main():
    rclpy.init()
    node = GyroCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
