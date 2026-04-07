#!/usr/bin/env python3
"""
CLI Commander Node for Drone Swarm
==================================
Allows the user to issue retargeting commands on the fly:
  ros2 run swarm_kamikaze target_commander

Provides an interactive console interface to pick a drone and a target,
then publishes a `std_msgs/String` containing `droneN:target_M` to `/swarm/assign_target`.
"""

import threading
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import String

class TargetCommander(Node):
    def __init__(self):
        super().__init__('target_commander')
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.cmd_pub = self.create_publisher(String, '/swarm/assign_target', qos)
        
        self.get_logger().info("========================================")
        self.get_logger().info("🎯 Swarm Commander Console / CLI Ready")
        self.get_logger().info("   Type commands in the terminal!")
        self.get_logger().info("========================================")

        # Start input thread
        self.cli_thread = threading.Thread(target=self.input_loop, daemon=True)
        self.cli_thread.start()

    def input_loop(self):
        import time
        time.sleep(1) # Wait for logs to settle
        print("\n=== DRONE SWARM RETARGETING SYSTEM ===")
        print("Drones available: drone0, drone1, drone2, drone3, drone4, drone5")
        print("Targets available: target_0, target_1, target_2, target_3")
        print("Format: <drone_id> <target_id>    (e.g., '1 3' -> drone1 to target_3)")
        print("Or type 'exit' to quit.")
        
        while rclpy.ok():
            try:
                cmd_str = input("\nCommander > ").strip()
                if not cmd_str:
                    continue
                if cmd_str.lower() in ['exit', 'quit', 'q']:
                    self.get_logger().info("Exiting commander.")
                    rclpy.shutdown()
                    break

                parts = cmd_str.split()
                if len(parts) != 2:
                    print("❌ Error: Please provide exactly two arguments: <drone_id> <target_id>")
                    continue

                d_idx, t_idx = parts[0], parts[1]
                
                # Expand shortcuts (e.g., '1' -> 'drone1')
                drone_name = f"drone{d_idx}" if d_idx.isdigit() else d_idx
                target_name = f"target_{t_idx}" if t_idx.isdigit() else t_idx
                
                msg = String()
                msg.data = f"{drone_name}:{target_name}"
                self.cmd_pub.publish(msg)
                
                self.get_logger().info(f"📡 Dispatched Retarget Command: {drone_name} ➔ {target_name}")

            except EOFError:
                break
            except Exception as e:
                print(f"Error reading input: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = TargetCommander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
