#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
import math
import sys
import os
# Add current package directory to path
sys.path.insert(0, os.path.dirname(__file__))
import ourFK

#version -2
class MirobotPurePursuit(Node):
    def __init__(self):
        super().__init__("mirobot_pure_pursuit")

        # 1. PARAMETERS (Z-Height and Speed)
        self.declare_parameter("z_height", 200.0)
        self.declare_parameter("speed", 1)
        self.add_on_set_parameters_callback(self.param_callback)

        self.z_height = self.get_parameter("z_height").value
        self.speed_val = self.get_parameter("speed").value

        # 2. COMMUNICATION (TODO: Complete this section)
        # READ mirobot_draw.py to find the correct Topic Names!

        # TODO: Create a Subscriber for the Path (Float64MultiArray)
        self.sub_path = self.create_subscription(Float64MultiArray, "/mirobot/target_path", self.path_callback, 10)

        # TODO: Create a Subscriber for Joint States (JointState)
        self.sub_joints = self.create_subscription(JointState, "/joint_states", self.joint_callback, 10)

        # TODO: Create a Publisher for Cartesian Commands (Float64MultiArray)
        self.pub_cartesian = self.create_publisher(Float64MultiArray, "/mirobot/command_cartesian", 10)

        # TODO: Create a Publisher for RViz Markers (Marker)
        self.pub_marker = self.create_publisher(Marker, "/visualization_marker", 10)

        # ADDED for testing with path_plotter feedback
        self.loc = self.create_subscription(Point, "/cur_position", self.loc_callback, 10)

        # 3. ROBOT MODEL (IKPy)
        # Not using ikpy instead using our own FK implementation in ourFK.py to do foward kinmatics
        self.current_pos = [0.2, 0.0, 0.2]

        # Path State
        self.path = []
        self.is_active = False
        self.is_approaching = False
        self.last_idx = 0
        self.tick_count = 0

        # Tuning
        self.lookahead = 0.03
        self.max_lag = 0.050
        self.goal_tolerance = 0.03
        self.waypoint_tolerance = 0.008
        self.max_segment_len = 0.005
        self.search_window = 10     #Added to limit search for closest point
                                    # otherwise can't do closed/intersecting 
                                    # loops because it might find closest point 
                                    # on other side of loop
        self.max_cmd_step = 0.004   # max XY command step per control tick [m]
        self.last_cmd_xy = None
        # Run loop at 20Hz (0.05s)
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info("Pursuit Node Started.")
    
    def param_callback(self, params):
        """Updates z_height and speed when changed via GUI."""
        for param in params:
            if param.name == "z_height":
                self.z_height = float(param.value)
                self.get_logger().info(f"Z-Height Updated: {self.z_height}")
            elif param.name == "speed":
                if param.type_ == Parameter.Type.INTEGER:
                    self.speed_val = int(param.value)
                    self.get_logger().info(f"Speed Updated: {self.speed_val}")
        return SetParametersResult(successful=True)

    def joint_callback(self, msg):
        """Updates self.current_pos using Forward Kinematics."""

        # CALCAULATE FORWARD KINEMATICS AND UPDATE self.current_pos
        joint_angles = msg.position[0:6]  
        FKMatrix = ourFK.forward_kinematics(joint_angles)
        self.current_pos = [FKMatrix[0, 3], FKMatrix[1, 3], FKMatrix[2, 3]]
        return
    
    # ADDED for testing  with path_plotter feedback
    def loc_callback(self, msg):
        self.current_pos = [msg.x, msg.y, msg.z]

    def path_callback(self, msg):
        """Receives the path from the GUI."""
        data = msg.data
        new_path = []
        # Convert flat list [x1, y1, x2, y2...] to [(x1,y1), (x2,y2)...]
        for i in range(0, len(data), 2):
            new_path.append((data[i], data[i + 1]))

        if len(new_path) >= 2:
            self.path = self._densify_path(new_path)
            self.is_active = True

            # Reset State
            self.is_approaching = True
            self.last_idx = 0
            self.tick_count = 0
            self.last_cmd_xy = None

            self.publish_path_marker()
            self.get_logger().info("Path Received. Approaching Start...")
            self.get_logger().info(f"Path Length: {len(self.path)} points.")

    def _densify_path(self, path):
        """Insert intermediate points so segment length stays bounded."""
        if len(path) < 2:
            return path

        dense = [path[0]]
        for i in range(len(path) - 1):
            p0 = path[i]
            p1 = path[i + 1]
            seg_len = self.dist(p0, p1)
            if seg_len < 1e-9:
                continue

            n_steps = max(1, int(math.ceil(seg_len / self.max_segment_len)))
            for k in range(1, n_steps + 1):
                t = k / n_steps
                x = p0[0] + t * (p1[0] - p0[0])
                y = p0[1] + t * (p1[1] - p0[1])
                dense.append((x, y))
        return dense
    def dist(self, p1, p2):
        return math.sqrt((p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2)

    def publish_path_marker(self):
        """Publishes the entire path as a YELLOW LINE in RViz."""
        marker = Marker()
        marker.header.frame_id = "base_link"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "path"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.003
        marker.color.a = 1.0
        marker.color.g = 1.0  # Yellow
        for p in self.path:
            pt = Point()
            pt.x, pt.y, pt.z = p[0], p[1], self.z_height / 1000.0
            marker.points.append(pt)
        self.pub_marker.publish(marker)

    def publish_target_marker(self, target):
        """Publishes the current target as a RED SPHERE in RViz."""
        marker = Marker()
        marker.header.frame_id = "base_link"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "target"
        marker.id = 1
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = target[0]
        marker.pose.position.y = target[1]
        marker.pose.position.z = self.z_height / 1000.0
        marker.scale.x = 0.015
        marker.scale.y = 0.015
        marker.scale.z = 0.015
        marker.color.a = 1.0
        marker.color.r = 1.0  # Red
        self.pub_marker.publish(marker)

    def _smooth_xy_target(self, raw_target):
        """Limit per-tick XY change to avoid command jumps."""
        if self.last_cmd_xy is None:
            self.last_cmd_xy = [raw_target[0], raw_target[1]]
            return (raw_target[0], raw_target[1])

        dx = raw_target[0] - self.last_cmd_xy[0]
        dy = raw_target[1] - self.last_cmd_xy[1]
        d = math.sqrt(dx * dx + dy * dy)

        if d <= self.max_cmd_step or d < 1e-9:
            self.last_cmd_xy = [raw_target[0], raw_target[1]]
            return (raw_target[0], raw_target[1])

        scale = self.max_cmd_step / d
        smoothed = (
            self.last_cmd_xy[0] + dx * scale,
            self.last_cmd_xy[1] + dy * scale,
        )
        self.last_cmd_xy = [smoothed[0], smoothed[1]]
        return smoothed

    def publish_cartesian_command(self, target_xy):
        """Publish smoothed XY command at current Z height."""
        cmd_xy = self._smooth_xy_target(target_xy)
        cartesian_msg = Float64MultiArray()
        cartesian_msg.data = [cmd_xy[0], cmd_xy[1], self.z_height / 1000.0, 0.0, 0.0, 0.0]
        self.pub_cartesian.publish(cartesian_msg)

    def control_loop(self):
        """Main Pure Pursuit Loop."""
        if not self.is_active or not self.path:
            return

        current_xy = (self.current_pos[0], self.current_pos[1])

        # ==========================================
        # PHASE 1: STRICT APPROACH (WAIT LOGIC)
        # ==========================================
        if self.is_approaching:
            # TODO: Get the start point (index 0)
            start_point = self.path[0]

            # TODO: Publish the target marker and Cartesian Command to move to start point 
            self.publish_target_marker(start_point)
            self.publish_cartesian_command(start_point)

            # TODO: Check Distance
            if self.dist(current_xy, start_point) < 0.02:
                self.is_approaching = False
                self.get_logger().info("Start Point Reached. Beginning Pursuit...")
            else:
                self.get_logger().info(f"Approaching Start: Current Pos=({current_xy[0]:.2f}, {current_xy[1]:.2f}), "
                                   f"Target=({start_point[0]:.2f}, {start_point[1]:.2f})")  

            return  # STOP HERE. Do not run Phase 2 yet.

        # ==========================================
        # PHASE 2: PATH FOLLOWING
        # ==========================================

        # 1. SPEED LOGIC
        # Keep publishing at each timer tick for smoother motion.
        self.tick_count += 1

        # 2. SEQUENTIAL WAYPOINT TRACKING
        # Do not skip ahead to nearest/lookahead points; this avoids curve shortcuts.
        target_idx = self.last_idx
        target = self.path[target_idx]
        dist_to_target = self.dist(current_xy, target)

        # Advance one waypoint only after getting close to current target.
        if dist_to_target < self.waypoint_tolerance and self.last_idx < len(self.path) - 1:
            self.last_idx += 1
            target_idx = self.last_idx
            target = self.path[target_idx]
            dist_to_target = self.dist(current_xy, target)

        self.get_logger().info(
            f"PP: pos=({current_xy[0]:.3f},{current_xy[1]:.3f}) "
            f"target={target_idx}/{len(self.path)-1} d={dist_to_target:.3f}"
        )

        # 5. PUBLISH COMMAND
        # Publish Marker
        self.publish_target_marker(target)
        # Publish Float64MultiArray to command_cartesian
        self.publish_cartesian_command(target)

        # 6. END CONDITION
        # If at end of list AND close to last point -> Stop
        if self.last_idx == len(self.path) - 1 and self.dist(current_xy, self.path[-1]) < self.goal_tolerance:
            self.is_approaching = False
            self.is_active = False
            self.path = []
            self.last_cmd_xy = None
            self.get_logger().info("Target Reached. Pursuit stopped.")
            return

def main(args=None):
    rclpy.init(args=args)
    node = MirobotPurePursuit()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
