from matplotlib import pyplot as plt
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
import sys
import os
# Add current package directory to path
sys.path.insert(0, os.path.dirname(__file__))
import ourFK

class PathPlotter(Node):
    def __init__(self):
        super().__init__("path_plotter")

        # Motion state
        self.current_x = 0.2
        self.current_y = 0.0
        self.target_x = None
        self.target_y = None
        self.speed_mps = 0.5
        self.control_hz = 200.0
        self.dt = 1.0 / self.control_hz

        self.path = []
        self.current_pos_pub = self.create_publisher(Point, "/cur_position", 10)
        self.pub_joint_state = self.create_publisher(JointState, "/joint_states", 10)
        self.sub_command_joints = self.create_subscription(Float64MultiArray, "/mirobot/command_joints", self.joint_callback, 10)
        self.sub_path = self.create_subscription(Float64MultiArray, "/mirobot/target_path", self.path_callback, 10)
        self.get_logger().info("Path Plotter Started.")

        self.cur_pos = np.array([0.2, 0.0, 0.2])

        # 200 Hz motion update timer
        #self.motion_timer = self.create_timer(self.dt, self._motion_step)

        # Optional persistent figure/axes handles (set in path_callback)
        self.fig = None
        self.ax = None
        self.gui_timer = self.create_timer(0.05, self._plot_pump)

        if "DISPLAY" not in os.environ:
            self.get_logger().warn("DISPLAY is not set. Matplotlib window cannot open without a GUI display.")

    def dist(self, p1, p2):
        return np.linalg.norm(np.array(p1) - np.array(p2))
 
    def joint_callback(self, msg):
        """Updates self.current_pos using Forward Kinematics."""

        # CALCAULATE FORWARD KINEMATICS AND UPDATE self.current_pos
        joint_angles = list(msg.data[0:6])
        if len(joint_angles) < 6:
            self.get_logger().warn("/mirobot/command_joints requires 6 values.")
            return
        FKMatrix = ourFK.forward_kinematics(joint_angles)
        self.current_pos = [FKMatrix[0, 3], FKMatrix[1, 3], FKMatrix[2, 3]]
        joint_msg = JointState()
        joint_msg.position = joint_angles
        self.pub_joint_state.publish(joint_msg)
        # Plot progress as '.'
        if self.ax is not None and self.fig is not None:
            self.ax.plot(self.current_pos[0], self.current_pos[1], ".", color="C3", markersize=4)
            # Keep axes stable
            self.ax.set_xlim(0, 0.4)
            self.ax.set_ylim(-0.25, 0.25)
            self.fig.canvas.draw()
            self.fig.canvas.flush_events()

        return

    
    '''
    def joint_callback(self, msg):
        """msg.data = [x, y, _, _, _, _]; first two values are target x,y."""
        data = list(msg.data)
        if len(data) < 2:
            self.get_logger().warn("Invalid cartesian target: need at least [x, y].")
            return

        self.target_x = float(data[0])
        self.target_y = float(data[1])
        self.get_logger().info(f"New target set: ({self.target_x:.4f}, {self.target_y:.4f})")
   
    def _motion_step(self):
        """Move toward target at 0.1 m/s, update at 200 Hz, publish + plot progress."""
        if self.target_x is None or self.target_y is None:
            return

        dx = self.target_x - self.current_x
        dy = self.target_y - self.current_y
        dist = math.hypot(dx, dy)

        max_step = self.speed_mps * self.dt  # meters per tick

        if dist <= max_step or dist < 1e-9:
            self.current_x = self.target_x
            self.current_y = self.target_y
        else:
            scale = max_step / dist
            self.current_x += dx * scale
            self.current_y += dy * scale

        # Publish current position as it changes
        out = Point()
        out.x = self.current_x
        out.y = self.current_y
        out.z = 0.2
        self.current_pos_pub.publish(out)

        # Plot progress as '.'
        if self.ax is not None and self.fig is not None:
            self.ax.plot(self.current_x, self.current_y, ".", color="C3", markersize=4)
            # Keep axes stable
            self.ax.set_xlim(0, 0.4)
            self.ax.set_ylim(-0.25, 0.25)
            self.fig.canvas.draw()
            self.fig.canvas.flush_events()
    '''
    def _plot_pump(self):
        if self.fig is not None:
            try:
                plt.pause(0.001)
            except Exception as exc:
                self.get_logger().warn(f"Matplotlib GUI update failed: {exc}")

    def path_callback(self, msg):
        """Plot path: first point filled, remaining points unfilled."""
        self.get_logger().info(f"Matplotlib backend: {plt.get_backend()}")
        self.cur_pos = np.array([0.2, 0.0, 0.2])
        self.current_x = float(self.cur_pos[0])
        self.current_y = float(self.cur_pos[1])
        waypoints = msg.data
        self.get_logger().info(f"Received Path with {len(waypoints)//2} waypoints: {waypoints}")
        data = list(waypoints)
        
        if len(data) < 2 or (len(data) % 2) != 0:
            self.get_logger().warn("Invalid path data. Expected flat [x1, y1, x2, y2, ...].")
            return

        # Convert flat list to point tuples
        points = [(data[i], data[i + 1]) for i in range(0, len(data), 2)]
        self.get_logger().info(f"Points to plot: {points}")
        
        # Enable interactive mode
        plt.ion()
        
        # Create or clear figure
        fig, ax = plt.subplots(num="Mirobot Path Plotter")
        ax.clear()

        # First point (filled circle)
        x0, y0 = points[0]
        ax.plot(x0, y0, "o", markersize=8, markerfacecolor="C0", markeredgecolor="C0", label="start")

        # Remaining points (unfilled circles)
        if len(points) > 1:
            xr = [p[0] for p in points[1:]]
            yr = [p[1] for p in points[1:]]
            ax.plot(xr, yr, "o", markersize=7, markerfacecolor="none", markeredgecolor="C1", label="path")

        # Set fixed axis limits
        ax.set_xlim(0, 0.4)
        ax.set_ylim(-0.25, 0.25)
        ax.set_aspect('equal', adjustable='box')

        ax.set_title("Received Path")
        ax.set_xlabel("X")
        ax.set_ylabel("Y")
        ax.grid(True)
        ax.legend(loc="best")

        # Keep handles so cartesian progress can be plotted on same graph
        self.fig = fig
        self.ax = ax

        fig.canvas.draw()
        fig.canvas.flush_events()
        plt.show(block=False)
        plt.pause(0.001)  # Allow event processing


def main(args=None):
    rclpy.init(args=args)
    node = PathPlotter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
