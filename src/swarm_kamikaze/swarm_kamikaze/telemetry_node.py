#!/usr/bin/env python3
"""
Telemetry Logger Node
=====================
Subscribes to drone odometry and swarm status; writes a timestamped CSV
log to ~/drone_swarm_logs/ every 100 ms and prints a final mission report
on clean shutdown.

CSV columns:
  t_s, drone, x, y, z, vx, vy, vz, speed_mps, dist_to_target_m
"""

import os
import csv
import time
from datetime import datetime

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose
from std_msgs.msg import String, Float32MultiArray


LOG_DIR = os.path.expanduser('~/drone_swarm_logs')
DRONE_NAMES = [f'drone{i}' for i in range(6)]


class TelemetryLogger(Node):

    def __init__(self):
        super().__init__('telemetry_logger')

        os.makedirs(LOG_DIR, exist_ok=True)
        timestamp  = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.csv_path = os.path.join(LOG_DIR, f'mission_{timestamp}.csv')

        self._csv_fh  = open(self.csv_path, 'w', newline='')
        self._writer  = csv.writer(self._csv_fh)
        self._writer.writerow([
            't_s', 'drone',
            'x', 'y', 'z',
            'vx', 'vy', 'vz',
            'speed_mps', 'dist_to_target_m'])

        # Per-drone local state
        self._drone = {
            n: {'pos': np.zeros(3), 'vel': np.zeros(3),
                '_pp': None, '_pt': None, 'max_spd': 0.0}
            for n in DRONE_NAMES
        }
        self._target_pos = np.zeros(3)
        self._t0         = time.time()

        qos_be  = QoSProfile(depth=10,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)
        qos_rel = QoSProfile(depth=10,
                             reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)

        for name in DRONE_NAMES:
            self.create_subscription(
                Odometry,
                f'/model/{name}/odometry',
                lambda msg, n=name: self._odom_cb(msg, n),
                qos_be)

        self.create_subscription(Pose, '/model/target/pose',
                                 self._target_cb, qos_rel)
        self.create_subscription(String, '/swarm/mission_status',
                                 self._status_cb, qos_rel)

        self._log_timer = self.create_timer(0.1, self._log_row)

        self.get_logger().info(
            f"📊 Telemetry Logger ONLINE  →  {self.csv_path}")

    # ──────────────────────────────────────────────────────────────────────────

    def _target_cb(self, msg: Pose):
        self._target_pos = np.array([
            msg.position.x, msg.position.y, msg.position.z])

    def _odom_cb(self, msg: Odometry, name: str):
        d   = self._drone[name]
        now = time.time()
        pos = np.array([msg.pose.pose.position.x,
                        msg.pose.pose.position.y,
                        msg.pose.pose.position.z])
        if d['_pp'] is not None:
            dt = now - d['_pt']
            if 0 < dt < 0.5:
                v          = (pos - d['_pp']) / dt
                d['vel']   = 0.7 * d['vel'] + 0.3 * v
                d['pos']   = pos
                spd        = float(np.linalg.norm(d['vel']))
                if spd > d['max_spd']:
                    d['max_spd'] = spd
        d['_pp'] = pos.copy()
        d['_pt'] = now

    def _status_cb(self, msg: String):
        # Echo swarm status to console at reduced rate
        self.get_logger().info(msg.data, throttle_duration_sec=5.0)

    def _log_row(self):
        t = time.time() - self._t0
        for name, d in self._drone.items():
            dist = float(np.linalg.norm(d['pos'] - self._target_pos))
            spd  = float(np.linalg.norm(d['vel']))
            self._writer.writerow([
                f'{t:.3f}', name,
                f'{d["pos"][0]:.4f}', f'{d["pos"][1]:.4f}', f'{d["pos"][2]:.4f}',
                f'{d["vel"][0]:.4f}', f'{d["vel"][1]:.4f}', f'{d["vel"][2]:.4f}',
                f'{spd:.4f}', f'{dist:.4f}'])
        self._csv_fh.flush()

    # ──────────────────────────────────────────────────────────────────────────

    def destroy_node(self):
        self._csv_fh.close()
        self.get_logger().info("")
        self.get_logger().info("╔══════════════  MISSION REPORT  ══════════════╗")
        self.get_logger().info(f"  Log file : {self.csv_path}")
        for name, d in self._drone.items():
            dist = float(np.linalg.norm(d['pos'] - self._target_pos))
            self.get_logger().info(
                f"  {name:<7}  peak_speed={d['max_spd']:5.1f} m/s   "
                f"final_dist={dist:6.1f} m")
        self.get_logger().info("╚══════════════════════════════════════════════╝")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryLogger()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
