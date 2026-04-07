#!/usr/bin/env python3
"""
Kamikaze Drone Swarm Controller — Multi-Target Edition
======================================================
Each drone is assigned its own target:
  drone0 → target_0  (convoy leader SUV)
  drone1 → target_1  (right-flank SUV)
  drone2 → target_2  (left-flank Pickup)
  drone3 → target_3  (rear-guard SUV)

Engineering features:
  • Finite State Machine   IDLE → FORMATION → CRUISE → TERMINAL → IMPACTED
  • Boids Flocking         Separation / Cohesion / Alignment
  • Aerodynamic Drag       F = ½ρ·Cd·A·|v|²
  • Dryden Wind            Constant mean + Gaussian gusts
  • Battery Model          P ∝ T^1.5  (actuator disc theory)
  • Acceleration Limiting  |Δv/Δt| ≤ MAX_ACCEL
  • PD Controller          u = Kp·e + Kd·ė
  • Lead Intercept         Aim at predicted future target position
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped, Twist, Pose
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Float32MultiArray

import numpy as np
from enum import Enum

# ── Physical constants ────────────────────────────────────────────────────────
RHO, CD, A_REF  = 1.225, 0.47, 0.09
DRONE_MASS       = 2.0        # kg  (X500)
MAX_ACCEL        = 20.0       # m/s²
MAX_SPEED_ABS    = 32.0       # m/s
BATT_CAPACITY    = 5000.0     # mAh
BATT_VOLTAGE     = 22.2       # V  (6S)
MOTOR_EFF        = 0.85
g                = 9.81

# ── Boids ─────────────────────────────────────────────────────────────────────
SEP_R, COH_R     = 8.0, 30.0
W_SEP, W_COH, W_ALN = 3.5, 0.25, 0.45

# ── PD gains ─────────────────────────────────────────────────────────────────
Kp, Kd           = 1.8, 0.35

# ── Drone→Target assignment ───────────────────────────────────────────────────
DRONE_TARGET_MAP = {
    'drone0': 'target_0',
    'drone1': 'target_1',
    'drone2': 'target_2',
    'drone3': 'target_3',
    'drone4': 'target_0',
    'drone5': 'target_1',
}

# Formation offset per drone (forward, right, up) in attack frame
# Used during FORMATION phase — each drone approaches 50 m behind its OWN target
FORM_OFFSETS = {
    'drone0': np.array([ 0.0,  0.0, 0.0]),
    'drone1': np.array([-6.0,  5.0, 0.0]),
    'drone2': np.array([-6.0, -5.0, 0.0]),
    'drone3': np.array([-12.0, 0.0, 3.0]),
    'drone4': np.array([-10.0, 8.0, 5.0]),
    'drone5': np.array([-10.0, -8.0, 5.0]),
}

SPEED_FORM, SPEED_CRUISE, SPEED_TERM = 10.0, 14.0, 30.0


# ── State machine ─────────────────────────────────────────────────────────────
class DroneState(Enum):
    IDLE      = 0
    FORMATION = 1
    CRUISE    = 2
    TERMINAL  = 3
    IMPACTED  = 4


class DroneAgent:
    def __init__(self, name: str):
        self.name        = name
        self.target_name = DRONE_TARGET_MAP[name]
        self.state       = DroneState.IDLE
        self.pose        = PoseStamped()
        self.velocity    = np.zeros(3)
        self.prev_pos    = None
        self.prev_time   = None
        self.last_cmd    = np.zeros(3)
        self.battery_mah = BATT_CAPACITY
        self.distance_m  = 0.0

    @property
    def pos(self):
        p = self.pose.pose.position
        return np.array([p.x, p.y, p.z])

    @property
    def ready(self):
        # stamp=0, which would permanently block the control loop.
        return self.prev_pos is not None


# ── Node ──────────────────────────────────────────────────────────────────────
class KamikazeSwarmNode(Node):

    def __init__(self):
        super().__init__('swarm_controller')

        # Parameters
        self.declare_parameter('cruise_speed',       SPEED_CRUISE)
        self.declare_parameter('terminal_speed',     SPEED_TERM)
        self.declare_parameter('formation_altitude', 15.0)
        self.declare_parameter('wind_speed',         2.5)
        self.declare_parameter('wind_direction',     0.7)
        self.declare_parameter('intercept_lead',     0.8)
        self.declare_parameter('enable_boids',       True)
        self.declare_parameter('enable_drag',        True)
        self.declare_parameter('enable_wind',        True)

        self.cruise_speed   = self.get_parameter('cruise_speed').value
        self.terminal_speed = self.get_parameter('terminal_speed').value
        self.form_alt       = self.get_parameter('formation_altitude').value
        self.wind_speed     = self.get_parameter('wind_speed').value
        self.wind_dir       = self.get_parameter('wind_direction').value
        self.lead_t         = self.get_parameter('intercept_lead').value
        self.en_boids       = self.get_parameter('enable_boids').value
        self.en_drag        = self.get_parameter('enable_drag').value
        self.en_wind        = self.get_parameter('enable_wind').value

        self.wind_vec = np.array([
            self.wind_speed * np.cos(self.wind_dir),
            self.wind_speed * np.sin(self.wind_dir),
            0.0])

        # QoS
        qos_be  = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)
        qos_rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)

        # Hardcoded static vehicle target locations in the world
        self.targets = {
            'target_0': {'pos': np.array([80.0, 0.0, 0.5]),  'vel': np.zeros(3), 'acquired': True},
            'target_1': {'pos': np.array([92.0, 18.0, 0.5]), 'vel': np.zeros(3), 'acquired': True},
            'target_2': {'pos': np.array([86.0, -20.0, 0.5]), 'vel': np.zeros(3), 'acquired': True},
            'target_3': {'pos': np.array([70.0, 12.0, 0.5]), 'vel': np.zeros(3), 'acquired': True}
        }
        # No need to subscribe to /model/target_X/pose because they don't move and bridge publishes 0,0,0 often

        # Dynamic target assignment sub
        self.create_subscription(String, '/swarm/assign_target', self._assign_cb, qos_rel)

        # Agents & publishers
        self.agents   = {n: DroneAgent(n) for n in DRONE_TARGET_MAP}
        self.vel_pubs = {}
        for name in self.agents:
            self.create_subscription(
                Odometry, f'/model/{name}/odometry',
                lambda msg, n=name: self._odom_cb(msg, n), qos_be)
            self.vel_pubs[name] = self.create_publisher(
                Twist, f'/model/{name}/cmd_vel', qos_rel)

        # Telemetry
        self.status_pub    = self.create_publisher(String,            '/swarm/mission_status', qos_rel)
        self.telemetry_pub = self.create_publisher(Float32MultiArray, '/swarm/telemetry',      qos_rel)

        self.mission_active   = False
        self.mission_start_ns = None
        self.impact_count     = 0

        self.create_timer(0.05, self._control_loop)
        self.create_timer(1.0,  self._status_loop)
        self._dbg_timer = self.create_timer(3.0, self._debug_loop)  # one-shot diagnostics

        self.get_logger().info("=" * 60)
        self.get_logger().info("  🚁  MULTI-TARGET Kamikaze Swarm Controller — ONLINE")
        self.get_logger().info(f"  drone0→{DRONE_TARGET_MAP['drone0']}  "
                               f"drone1→{DRONE_TARGET_MAP['drone1']}  "
                               f"drone2→{DRONE_TARGET_MAP['drone2']}  "
                               f"drone3→{DRONE_TARGET_MAP['drone3']}")
        self.get_logger().info(f"  Physics: drag={self.en_drag}  wind={self.en_wind}  "
                               f"boids={self.en_boids}  wind_v={self.wind_speed:.1f}m/s")
        self.get_logger().info("=" * 60)

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _assign_cb(self, msg: String):
        parts = msg.data.split(':')
        if len(parts) != 2: return
        drone_name, new_tgt = parts[0], parts[1]
        
        if drone_name in self.agents and new_tgt in self.targets:
            old_tgt = self.agents[drone_name].target_name
            self.agents[drone_name].target_name = new_tgt
            
            # Rethink state to allow attacking the new target
            if self.agents[drone_name].state in (DroneState.CRUISE, DroneState.TERMINAL, DroneState.FORMATION, DroneState.IMPACTED):
                self.agents[drone_name].state = DroneState.CRUISE
                # ready is a readonly property checking odometry, so we don't set it manually
            
            self.get_logger().info(f"🔄 RETARGETING: {drone_name} diverted from {old_tgt} ➔ {new_tgt} !")

    def _target_cb(self, msg: Pose, tgt_name: str):
        t      = self.targets[tgt_name]
        now_ns = self.get_clock().now().nanoseconds
        pos    = np.array([msg.position.x, msg.position.y, msg.position.z])

        if t['_pp'] is not None:
            dt = (now_ns - t['_pt']) * 1e-9
            if 0 < dt < 1.0:
                t['vel'] = 0.8 * t['vel'] + 0.2 * (pos - t['_pp']) / dt

        t['pos'], t['_pp'], t['_pt'] = pos, pos.copy(), now_ns

        if not t['acquired']:
            t['acquired'] = True
            self.get_logger().info(
                f"  🎯 {tgt_name} ACQUIRED @ ({pos[0]:.1f},{pos[1]:.1f},{pos[2]:.1f}) m")

        if not self.mission_active and all(v['acquired'] for v in self.targets.values()):
            self.mission_active   = True
            self.mission_start_ns = now_ns
            self.get_logger().info("  🚀 ALL TARGETS ACQUIRED — Mission START")

    def _odom_cb(self, msg: Odometry, name: str):
        agent   = self.agents[name]
        now_s   = self.get_clock().now().nanoseconds * 1e-9
        pos     = np.array([msg.pose.pose.position.x,
                            msg.pose.pose.position.y,
                            msg.pose.pose.position.z])

        if agent.prev_pos is not None and agent.prev_time is not None:
            dt = now_s - agent.prev_time
            if 0 < dt < 0.5:
                agent.velocity   = 0.7*agent.velocity + 0.3*(pos - agent.prev_pos)/dt
                agent.distance_m += np.linalg.norm(pos - agent.prev_pos)

        agent.prev_pos, agent.prev_time = pos.copy(), now_s
        ps = PoseStamped()
        ps.header, ps.pose = msg.header, msg.pose.pose
        agent.pose = ps

        # Transition out of IDLE on first valid odom (don't rely on stamp.sec
        # which is 0 under Ignition sim-time without a clock bridge).
        if agent.state == DroneState.IDLE and agent.ready:
            agent.state = DroneState.FORMATION
            self.get_logger().info(f"  ✅ {name} → FORMATION (target: {agent.target_name})")

    # ── Physics models ────────────────────────────────────────────────────────

    def _drag_accel(self, v):
        spd = np.linalg.norm(v)
        if spd < 0.01:
            return np.zeros(3)
        return -(0.5 * RHO * CD * A_REF * spd**2 / DRONE_MASS) * (v / spd)

    def _wind(self):
        g = np.random.normal(0, 0.25, 3)
        g[2] *= 0.15
        return self.wind_vec + g

    def _battery_drain(self, thrust_frac, dt):
        P = 0.018 * (max(thrust_frac, 0) * DRONE_MASS * 9.81)**1.5
        return P / (BATT_VOLTAGE * MOTOR_EFF) * (dt / 3.6)

    # ── Boids ─────────────────────────────────────────────────────────────────

    def _boids(self, name):
        agent  = self.agents[name]
        my_pos = agent.pos
        sep, coh, aln, n = np.zeros(3), np.zeros(3), np.zeros(3), 0

        for oname, other in self.agents.items():
            if oname == name or other.state == DroneState.IMPACTED:
                continue
            diff = my_pos - other.pos
            dist = np.linalg.norm(diff)
            if dist < SEP_R and dist > 0.01:
                sep += (diff / dist) * (SEP_R / (dist + 0.1))**2
            if dist < COH_R:
                coh += other.pos; aln += other.velocity; n += 1

        total = sep * W_SEP
        if n:
            total += (coh/n - my_pos)*W_COH + (aln/n)*W_ALN
        return total

    # ── Formation waypoint for each drone relative to ITS target ─────────────

    def _form_wp(self, name):
        agent   = self.agents[name]
        tgt_pos = self.targets[agent.target_name]['pos']
        origin  = np.zeros(3)

        fwd = tgt_pos - origin
        if np.linalg.norm(fwd[:2]) < 0.1:
            return tgt_pos
        fwd  /= np.linalg.norm(fwd)
        right = np.cross(fwd, np.array([0,0,1]))
        if np.linalg.norm(right) > 1e-6:
            right /= np.linalg.norm(right)

        staging    = tgt_pos - fwd * 50.0
        staging[2] = self.form_alt
        off        = FORM_OFFSETS.get(name, np.zeros(3))
        return staging + off[0]*fwd + off[1]*right + off[2]*np.array([0,0,1])

    # ── Control loop (20 Hz) ──────────────────────────────────────────────────

    def _control_loop(self):
        DT = 0.05

        for name, agent in self.agents.items():
            if agent.state in (DroneState.IDLE, DroneState.IMPACTED):
                continue
            if not agent.ready:
                continue

            t_data = self.targets[agent.target_name]
            if not t_data['acquired']:
                continue          # wait for this drone's specific target

            tgt_aim = t_data['pos'] + t_data['vel']*self.lead_t + np.array([0,0,1.5])
            dist    = np.linalg.norm(agent.pos - tgt_aim)

            # State transitions
            if agent.state == DroneState.FORMATION:
                goal    = self._form_wp(name)
                max_spd = SPEED_FORM
                if np.linalg.norm(agent.pos - goal) < 5.0:
                    agent.state = DroneState.CRUISE
                    self.get_logger().info(
                        f"  🚀 {name} FORMATION→CRUISE  (dist={dist:.0f}m to {agent.target_name})")

            elif agent.state == DroneState.CRUISE:
                goal    = tgt_aim
                max_spd = self.cruise_speed
                if dist < 20.0:
                    agent.state = DroneState.TERMINAL
                    self.get_logger().info(f"  ⚡ {name} CRUISE→TERMINAL!")

            elif agent.state == DroneState.TERMINAL:
                goal    = tgt_aim
                max_spd = self.terminal_speed
                if dist < 2.0:
                    agent.state = DroneState.IMPACTED
                    self.impact_count += 1
                    self.get_logger().info(
                        f"  💥 {name} IMPACTED {agent.target_name}! ({self.impact_count}/4)")
                    self.vel_pubs[name].publish(Twist())
                    continue
            else:
                continue

            # PD control
            err = goal - agent.pos
            pd  = Kp * err + Kd * (-agent.velocity)
            spd = np.linalg.norm(pd)
            if spd > max_spd:
                pd = pd / spd * max_spd

            # Boids
            bv = np.zeros(3)
            if self.en_boids:
                bv = self._boids(name)
                bm = np.linalg.norm(bv)
                if bm > 4.0:
                    bv = bv / bm * 4.0
                if agent.state == DroneState.TERMINAL:
                    bv *= 0.1

            # Physics corrections
            drag_dv = self._drag_accel(agent.velocity) * DT if self.en_drag else np.zeros(3)
            wind_dv = self._wind() * 0.04               if self.en_wind else np.zeros(3)

            desired = pd + bv + drag_dv + wind_dv

            # Acceleration limit
            delta = desired - agent.last_cmd
            dm    = np.linalg.norm(delta)
            if dm > MAX_ACCEL * DT:
                delta = delta / dm * MAX_ACCEL * DT
            cmd_v = agent.last_cmd + delta

            cs = np.linalg.norm(cmd_v)
            if cs > MAX_SPEED_ABS:
                cmd_v = cmd_v / cs * MAX_SPEED_ABS

            agent.last_cmd    = cmd_v.copy()
            agent.battery_mah = max(0.0, agent.battery_mah
                                    - self._battery_drain(cs/MAX_SPEED_ABS, DT))

            cmd          = Twist()
            cmd.linear.x = float(cmd_v[0])
            cmd.linear.y = float(cmd_v[1])
            cmd.linear.z = float(cmd_v[2])
            self.vel_pubs[name].publish(cmd)

    # ── Debug loop (fires every 3 s to diagnose startup issues) ──────────────

    def _debug_loop(self):
        any_issue = False
        for name, agent in self.agents.items():
            tgt = self.targets[agent.target_name]
            if not agent.ready:
                self.get_logger().warn(
                    f"  ⚠️  {name}: no odometry received yet — "
                    f"check topic /model/{name}/odometry and bridge config")
                any_issue = True
            if not tgt['acquired']:
                self.get_logger().warn(
                    f"  ⚠️  {agent.target_name}: not acquired — "
                    f"check topic /model/{agent.target_name}/pose and bridge config")
                any_issue = True
        if not any_issue:
            self.get_logger().info("  ✅  All agents ready & targets acquired — destroying debug timer")
            self._dbg_timer.cancel()

    # ── Status loop (1 Hz) ────────────────────────────────────────────────────

    def _status_loop(self):
        # Print a lightweight status even before mission is active
        if not self.mission_active:
            ready_count   = sum(1 for a in self.agents.values() if a.ready)
            acquired_count = sum(1 for t in self.targets.values() if t['acquired'])
            if ready_count == len(self.agents) and acquired_count == len(self.targets):
                self.mission_active = True
                self.mission_start_ns = self.get_clock().now().nanoseconds
                self.get_logger().info("  🚀 ALL DRONES READY & TARGETS ACQUIRED — Mission START")
            else:
                self.get_logger().info(
                    f"  ⏳ Waiting — drones ready: {ready_count}/{len(self.agents)}, "
                    f"targets acquired: {acquired_count}/{len(self.targets)}")
                return
        
        elapsed = ((self.get_clock().now().nanoseconds
                    - self.mission_start_ns) * 1e-9
                   if self.mission_start_ns else 0.0)

        batts, tel = [], []
        lines = [f"╔══ SWARM STATUS  T+{elapsed:.1f}s ══╗"]

        for name, agent in self.agents.items():
            t   = self.targets[agent.target_name]
            bp  = agent.battery_mah / BATT_CAPACITY * 100
            spd = np.linalg.norm(agent.velocity)
            d   = np.linalg.norm(agent.pos - t['pos']) if t['acquired'] else 0.0
            batts.append(bp)
            lines.append(f"  {name} →{agent.target_name} [{agent.state.name:<10}]"
                         f" dist={d:6.1f}m  spd={spd:5.1f}m/s  batt={bp:5.1f}%")
            tel.extend([float(agent.state.value), spd, bp, agent.distance_m, d])

        lines.append(f"  Impacts: {self.impact_count}/6   AvgBatt: {np.mean(batts):.1f}%")
        lines.append("╚" + "═"*40 + "╝")

        msg = String(); msg.data = "\n".join(lines)
        self.status_pub.publish(msg)
        self.get_logger().info(msg.data)

        t2 = Float32MultiArray(); t2.data = tel
        self.telemetry_pub.publish(t2)


def main(args=None):
    rclpy.init(args=args)
    node = KamikazeSwarmNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()