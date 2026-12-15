#!/usr/bin/env python3
"""
drive_stop_test.py

Drives the rover at a fixed velocity for a given distance, then commands zero velocity.
Reports: achieved steady-state speed, start latency, stop reaction latency,
time to fully stop, and distance traveled after the stop command.

Usage:
  python3 drive_stop_test.py --ros-args -p speed:=0.5 -p distance:=3.0
  python3 drive_stop_test.py --ros-args -p speed:=1.0 -p distance:=5.0 -p csv_path:=/tmp/run1.csv
"""
import csv
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class DriveStopTest(Node):
    def __init__(self):
        super().__init__("drive_stop_test")
        self.declare_parameter("speed", 0.5)  # m/s commanded linear.x
        self.declare_parameter("distance", 2.0)  # m to drive before commanding stop
        self.declare_parameter("rate", 50.0)  # Hz, publish + pose sampling
        self.declare_parameter("fixed_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("cmd_topic", "/nav_vel_cmd")
        self.declare_parameter("speed_window", 0.1)  # s, window for finite-difference speed
        self.declare_parameter("stopped_speed", 0.02)  # m/s below which we call it "stopped"
        self.declare_parameter("stopped_hold", 0.5)  # s the rover must stay below that
        self.declare_parameter("max_drive_time", 30.0)  # s safety cutoff for drive phase
        self.declare_parameter("max_stop_time", 8.0)  # s safety cutoff for stop phase
        self.declare_parameter("csv_path", "")  # optional raw-data dump

        p = self.get_parameter
        self.speed = p("speed").value
        self.target_dist = p("distance").value
        self.rate = p("rate").value
        self.fixed = p("fixed_frame").value
        self.base = p("base_frame").value
        self.win = p("speed_window").value
        self.stopped_speed = p("stopped_speed").value
        self.stopped_hold = p("stopped_hold").value
        self.max_drive = p("max_drive_time").value
        self.max_stop = p("max_stop_time").value
        self.csv_path = p("csv_path").value

        self.pub = self.create_publisher(Twist, p("cmd_topic").value, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.samples = []  # (pose_stamp_s, x, y)
        self.phase = "WAIT_TF"
        self.t_start_cmd = None
        self.t_stop_cmd = None
        self.start_xy = None
        self.done = False
        self.phase_entered = self.now_s()
        self.timer = self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(
            f"Test: speed={self.speed} m/s, distance={self.target_dist} m. Waiting for TF "
            f"{self.fixed}->{self.base}"
        )

    # ---------- helpers ----------
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send(self, v):
        msg = Twist()
        msg.linear.x = float(v)
        self.pub.publish(msg)

    def sample_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.fixed, self.base, Time())
        except TransformException:
            return False
        t = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        if self.samples and t <= self.samples[-1][0]:
            return True  # no new pose yet
        self.samples.append((t, tf.transform.translation.x, tf.transform.translation.y))
        return True

    def pose_at(self, t):
        a = np.array(self.samples)
        return np.interp(t, a[:, 0], a[:, 1]), np.interp(t, a[:, 0], a[:, 2])

    def is_stopped(self):
        """True if pose has barely moved over the last `stopped_hold` seconds."""
        if len(self.samples) < 2:
            return False
        t_end = self.samples[-1][0]
        recent = [s for s in self.samples if s[0] >= t_end - self.stopped_hold]
        if recent[-1][0] - recent[0][0] < self.stopped_hold * 0.9:
            return False
        d = math.hypot(recent[-1][1] - recent[0][1], recent[-1][2] - recent[0][2])
        return d / (recent[-1][0] - recent[0][0]) < self.stopped_speed

    # ---------- state machine ----------
    def tick(self):
        if self.done:
            return
        have_pose = self.sample_pose()
        now = self.now_s()

        if self.phase == "WAIT_TF":
            self.send(0.0)
            if have_pose and len(self.samples) >= 5:
                self.get_logger().info("TF ok. Starting drive.")
                self.start_xy = (self.samples[-1][1], self.samples[-1][2])
                self.t_start_cmd = now
                self.phase = "DRIVE"
            elif now - self.phase_entered > 10.0:
                self.get_logger().error("No TF after 10 s, aborting.")
                self.finish(analyze=False)

        elif self.phase == "DRIVE":
            self.send(self.speed)
            traveled = math.hypot(
                self.samples[-1][1] - self.start_xy[0], self.samples[-1][2] - self.start_xy[1]
            )
            if traveled >= self.target_dist:
                self.t_stop_cmd = now
                self.send(0.0)
                self.phase = "STOP"
                self.get_logger().info(f"Reached {traveled:.3f} m, commanded STOP.")
            elif now - self.t_start_cmd > self.max_drive:
                self.get_logger().error("Drive timeout, stopping.")
                self.t_stop_cmd = now
                self.phase = "STOP"

        elif self.phase == "STOP":
            self.send(0.0)
            if now - self.t_stop_cmd > 0.3 and self.is_stopped():
                self.finish()
            elif now - self.t_stop_cmd > self.max_stop:
                self.get_logger().warn("Rover did not settle within max_stop_time.")
                self.finish()

    # ---------- analysis ----------
    def finish(self, analyze=True):
        self.done = True
        for _ in range(5):
            self.send(0.0)
        if analyze:
            self.analyze()
        rclpy.shutdown()

    def windowed_speed(self):
        a = np.array(self.samples)
        t, x, y = a[:, 0], a[:, 1], a[:, 2]
        v = np.zeros(len(t))
        for i in range(len(t)):
            j = np.searchsorted(t, t[i] - self.win)
            if j >= i:
                continue
            v[i] = math.hypot(x[i] - x[j], y[i] - y[j]) / (t[i] - t[j])
        return t, v

    def analyze(self):
        a = np.array(self.samples)
        t, x, y = a[:, 0], a[:, 1], a[:, 2]
        t_start, t_stop = self.t_start_cmd, self.t_stop_cmd
        _, v = self.windowed_speed()
        d_from_start = np.hypot(x - self.start_xy[0], y - self.start_xy[1])

        # Steady-state speed: slope of distance vs time between 30% and 90% of target distance
        mask = (t >= t_start) & (t <= t_stop) & (d_from_start > 0.3 * self.target_dist) \
            & (d_from_start < 0.9 * self.target_dist)
        if mask.sum() >= 3:
            v_ss = np.polyfit(t[mask], d_from_start[mask], 1)[0]
        else:
            v_ss = float("nan")
            self.get_logger().warn("Too few samples for steady-state fit (distance too short?).")

        # Start latency: first time speed exceeds threshold after first drive command
        moving = np.where((t >= t_start) & (v > self.stopped_speed))[0]
        start_latency = t[moving[0]] - t_start if len(moving) else float("nan")

        # Reaction latency: first time speed falls below 90% of steady state after stop cmd
        after = t >= t_stop
        react_idx = np.where(after & (v < 0.9 * v_ss))[0]
        react_latency = t[react_idx[0]] - t_stop if len(react_idx) else float("nan")

        # Time to full stop: first time after which speed stays below the stopped threshold
        stop_time = float("nan")
        idxs = np.where(after)[0]
        for k, i in enumerate(idxs):
            if np.all(v[idxs[k:]] < self.stopped_speed):
                stop_time = t[i] - t_stop
                break

        # Distance moved after stop command
        x_cmd, y_cmd = self.pose_at(t_stop)
        stop_dist = math.hypot(x[-1] - x_cmd, y[-1] - y_cmd)

        total = math.hypot(x[-1] - self.start_xy[0], y[-1] - self.start_xy[1])
        print("\n========== RESULTS ==========")
        print(f"Commanded speed:             {self.speed:.3f} m/s")
        print(f"Measured steady-state speed: {v_ss:.3f} m/s  ({100 * v_ss / self.speed:.1f}% of cmd)")
        print(f"Start latency (cmd->motion): {start_latency:.3f} s")
        print(f"Stop reaction latency:       {react_latency:.3f} s   (cmd 0 -> speed < 90% of steady)")
        print(f"Time to full stop:           {stop_time:.3f} s   (cmd 0 -> speed stays < {self.stopped_speed} m/s)")
        print(f"Distance after stop cmd:     {stop_dist:.3f} m")
        print(f"Total distance traveled:     {total:.3f} m  (target {self.target_dist} m)")
        print("=============================\n")

        if self.csv_path:
            with open(self.csv_path, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "x", "y", "speed", "t_rel_stop_cmd"])
                for i in range(len(t)):
                    w.writerow([t[i], x[i], y[i], v[i], t[i] - t_stop])
            print(f"Raw data written to {self.csv_path}")


def main():
    rclpy.init()
    node = DriveStopTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Always leave the rover commanded to zero
        if rclpy.ok():
            for _ in range(5):
                node.send(0.0)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
