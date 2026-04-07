# Kamikaze Drone Swarm Controller — Multi-Target Edition

An autonomous, multi-target kamikaze drone swarm controller built with ROS 2 and Gazebo. It simulates a realistic drone intercept mechanism with custom aerodynamics, flocking behavior, hardware approximation, and dynamic retargeting.

## Overview

This project implements a system where a swarm of 6 drones (modeled as X500 drones) targets a moving convoy (multiple vehicles: SUVs, pickups). It features a finite state machine orchestrating drone states, realistic aerodynamic and environmental modeling, battery constraints, and a Boids-based flocking algorithm allowing decentralized trajectory negotiation. 

---

## Architecture & ROS 2 Nodes

The software consists of several key components working together in a distributed publisher-subscriber architecture over ROS 2:

*   **`swarm_node.py`**: The main control node implementing the Finite State Machine, Physics Models (Drag, Wind, Battery), Boids Flocking Algorithm, and PD Controller for tracking and intercepting targets.
*   **`target_commander.py`**: A CLI based interactive retargeting system to dynamically assign and reassign target vehicles to specific drones on-the-fly (`/swarm/assign_target`).
*   **`telemetry_node.py`**: Subscribes to odometry and swarm telemetry, writing continuous timestamped logs to CSV files (`~/drone_swarm_logs/`) and printing mission lifecycle reports.
*   **`console_ui.py` / `plot_mission.py`**: Utilities for visualization, monitoring, and debugging the swarm status.

---

## Methodology

### Finite State Machine (FSM)
Each drone follows a discrete lifecycle governed by a state machine, optimizing approach strategies based on relative distance and target acquisition states.
1.  **IDLE**: Awaiting initial odometry and valid target pose acquisition.
2.  **FORMATION**: Drones ascend to a staging altitude (15.0m) and maintain a specific spatial offset relative to their target's predicted trajectory to prepare the attack vector.
3.  **CRUISE**: Drones transition into an intercept vector aiming at the target's future path using a lead configuration.
4.  **TERMINAL**: At close range (<20.0m), drones override strict flocking rules to maximize speed and intercept accuracy before final impact.
5.  **IMPACTED**: Control signals are cut off upon collision (dist < 2.0m), confirming the target intercept.

### Intercept Prediction
A continuous rolling average estimator tracks the velocities of targets. Using **Proportional Navigation (Lead Intercept)**, drones do not chase where the target is, but rather where the target will be:
$$ Pos_{aim} = Pos_{target} + (Vel_{target} \cdot LeadTime) + Z_{offset} $$

---

## Physics and Mathematics

Because ROS 2 natively passes simple twist commands, custom layers of physics were applied before dispatching target velocities to simulate actual UAVs.

### 1. Boids Flocking Algorithm (Reynolds Rules)
Boids ensures drones don't collide in mid-air while cohesively approaching the target zone. The control vector applies three primary rules:
*   **Separation** (Avoid collision): 
    $$ \vec{S} = \sum \frac{(\vec{P}_{i} - \vec{P}_{other})}{|\vec{P}_{i} - \vec{P}_{other}|} \times \frac{R_{sep}}{|\vec{P}_{i} - \vec{P}_{other}| + \epsilon}^2 $$
*   **Cohesion** (Stay together): Move towards the center of mass of neighbors.
    $$ \vec{C} = \frac{1}{N} \sum \vec{P}_{other} - \vec{P}_i $$
*   **Alignment** (Match velocity):
    $$ \vec{A} = \frac{1}{N} \sum \vec{V}_{other} $$
These are summed as: $\vec{B}_{total} = W_{sep}\vec{S} + W_{coh}\vec{C} + W_{aln}\vec{A}$.

### 2. Aerodynamic Drag
Kinematic limits naturally apply to real drones facing air resistance. The aerodynamic drag force opposes the velocity vector:
$$ F_{drag} = -\frac{1}{2}\rho \cdot C_d \cdot A \cdot |v|^2 \cdot \hat{v} $$
Where:
*   Fluid Density ($\rho$) = $1.225 \, kg/m^3$ 
*   Drag Coefficient ($C_d$) = $0.47$
*   Reference Area ($A$) = $0.09 \, m^2$
*   Mass = $2.0 \, kg$

### 3. Dryden Wind Model
To mimic real-world turbulence, a stochastic atmospheric model adds Gaussian noise to a persistent wind vector:
$$ \vec{V}_{wind} = [ S \cos(\theta), S \sin(\theta), 0 ] + \mathcal{N}(0, \sigma^2) $$

### 4. Battery Discharge (Actuator Disc Theory)
Energy consumption is dynamically modeled. Power required to stay aloft or move is proportional to Thrust ($T$) raised to the 1.5 power:
$$ P \propto T^{1.5} \implies P = c \cdot (ThrustFrac \cdot m_{drone} \cdot g)^{1.5} $$
Battery depletion is continually updated based on instantaneous speed command fractions and motor efficiency mappings ($85\%$). Constant capacities are scaled at 6S (22.2V) 5000 mAh.

### 5. Kinematic PD Control
Control velocity is calculated via a Proportional-Derivative layout to reduce overshoot:
$$ u(t) = K_p \cdot e(t) + K_d \cdot \frac{de(t)}{dt} $$
Where $e(t) = Pos_{aim} - Pos_{current}$. 
The derivative component employs $-\vec{V}_{current}$ acting as a continuous damping coefficient.
Maximum acceleration bounding strictly limits control divergence:
$| \Delta \vec{v} / \Delta t | \le MAX\_ACCEL$ ($20 \, m/s^2$).

---

## Usage Guide

1. **Build the Workspace**:
```bash
colcon build --symlink-install
source install/setup.bash
```

2. **Launch the Simulation**:
Run the Gazebo/Ignition simulation containing the drones and targets.

3. **Start the Controller**:
```bash
ros2 run swarm_kamikaze swarm_node
```

4. **Launch Telemetry & UI**:
```bash
ros2 run swarm_kamikaze telemetry_node
```

5. **Dynamic Retargeting (Optional)**:
You can dynamically assign drones to different targets using the commander payload:
```bash
ros2 run swarm_kamikaze target_commander
```
Format: `1 3` to divert `drone1` to `target_3`.

---

## Dependencies
- ROS 2 (Humble / Iron / Rolling)
- Gazebo Ignition Bridge (for Odom & Twist translation)
- Python 3.10+
- NumPy
