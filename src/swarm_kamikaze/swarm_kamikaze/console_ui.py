#!/usr/bin/env python3
"""
Real-world Console Dashboard for Swarm Telemetry
================================================
Displays a real-time, terminal-based dashboard mapping the Gazebo 
drone swarm data to real-world equivalents like GPS location, 
Battery capacity, Speed, and Status.
"""

import os
import sys
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray
from datetime import datetime

# Real-world base coordinates (e.g. New Delhi, India)
BASE_LAT = 28.6139
BASE_LON = 77.2090
M_PER_DEG_LAT = 111320.0
M_PER_DEG_LON = 111320.0 * math.cos(math.radians(BASE_LAT))

DRONES = ['drone0', 'drone1', 'drone2', 'drone3', 'drone4', 'drone5']
STATE_MAP = {0: 'IDLE', 1: 'FORMATION', 2: 'CRUISE', 3: 'TERMINAL', 4: 'IMPACTED'}

class ConsoleUI(Node):
    def __init__(self):
        super().__init__('console_ui')
        
        qos_be  = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)
        qos_rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)
        
        self.drone_data = {
            name: {
                'lat': BASE_LAT, 'lon': BASE_LON, 'alt': 0.0,
                'state': 'UNKNOWN', 'spd': 0.0, 'batt': 100.0,
                'flown_m': 0.0, 'dist_to_tgt': 0.0
            } for name in DRONES
        }

        # Subscriptions
        for name in DRONES:
            self.create_subscription(
                Odometry, f'/model/{name}/odometry',
                lambda msg, n=name: self._odom_cb(msg, n), qos_be)

        self.create_subscription(
            Float32MultiArray, '/swarm/telemetry', 
            self._telemetry_cb, qos_rel)
            
        self.create_timer(1.0, self._render_ui)
        
        # Clear screen on start
        self._clear_screen()

    def _clear_screen(self):
        # ANSI escape to clear screen and return cursor to home
        sys.stdout.write('\033[2J\033[H')
        sys.stdout.flush()

    def _odom_cb(self, msg: Odometry, name: str):
        pos = msg.pose.pose.position
        # Convert local XY to pseudo-GPS
        lat = BASE_LAT + (pos.y / M_PER_DEG_LAT)
        lon = BASE_LON + (pos.x / M_PER_DEG_LON)
        self.drone_data[name]['lat'] = lat
        self.drone_data[name]['lon'] = lon
        self.drone_data[name]['alt'] = pos.z

    def _telemetry_cb(self, msg: Float32MultiArray):
        data = msg.data
        if len(data) >= 30: # 6 drones * 5 values
            for i, name in enumerate(DRONES):
                idx = i * 5
                state_val = int(data[idx])
                self.drone_data[name]['state'] = STATE_MAP.get(state_val, 'UNKNOWN')
                self.drone_data[name]['spd'] = data[idx+1]
                self.drone_data[name]['batt'] = data[idx+2]
                self.drone_data[name]['flown_m'] = data[idx+3]
                self.drone_data[name]['dist_to_tgt'] = data[idx+4]

    def _render_ui(self):
        self._clear_screen()
        
        now = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        
        print("\033[1;36m" + "═"*90 + "\033[0m")
        print(f"\033[1;32m      KAMIKAZE SWARM TACTICAL CONSOLE                        LOCAL TIME: {now}\033[0m")
        print("\033[1;36m" + "═"*90 + "\033[0m")
        
        header = f" | {'CALLSIGN':<8} | {'STATUS':<11} | {'GPS LOCATION (LAT, LON)':<24} | {'ALT':<5} | {'SPEED':<7} | {'BATT.':<6} | {'TGT DIST':<9} |"
        print("\033[1;33m" + header + "\033[0m")
        print(" |" + "-"*86 + "|")
        
        for name in DRONES:
            d = self.drone_data[name]
            
            # Formatting values
            lat_str = f"{d['lat']:.6f}"
            lon_str = f"{d['lon']:.6f}"
            gps_str = f"{lat_str}, {lon_str}"
            
            alt_m = f"{d['alt']:.1f}m"
            spd_kmh = d['spd'] * 3.6  # m/s to km/h
            spd_str = f"{spd_kmh:.1f} kph"
            batt_str = f"{d['batt']:.1f}%"
            
            # Status colors
            state = d['state']
            if state == 'IDLE': st_color = "\033[90m" # dark grey
            elif state == 'FORMATION': st_color = "\033[94m" # blue
            elif state == 'CRUISE': st_color = "\033[96m" # cyan
            elif state == 'TERMINAL': st_color = "\033[93m" # yellow
            elif state == 'IMPACTED': st_color = "\033[91m" # red
            else: st_color = "\033[0m"
            
            # Battery color
            batt_color = "\033[92m" # green
            if d['batt'] < 20: batt_color = "\033[91m" # red
            elif d['batt'] < 50: batt_color = "\033[93m" # yellow
            
            tgt_dist = f"{d['dist_to_tgt']:.1f}m"
            if state in ('IDLE', 'IMPACTED'): tgt_dist = "---"

            row = (
                f" | \033[1m{name.upper():<8}\033[0m | "
                f"{st_color}{state:<11}\033[0m | "
                f"{gps_str:<24} | {alt_m:<5} | "
                f"{spd_str:<7} | {batt_color}{batt_str:<6}\033[0m | "
                f"{tgt_dist:<9} |"
            )
            print(row)
            
        print("\033[1;36m" + "═"*90 + "\033[0m")
        print(" \033[90minfo: press CTRL+C to disconnect from telemetry stream\033[0m")

def main(args=None):
    rclpy.init(args=args)
    node = ConsoleUI()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        # Ensure terminal styling is reset
        sys.stdout.write('\033[0m\n')
        sys.stdout.flush()

if __name__ == '__main__':
    main()
