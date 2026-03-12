"""
plotz node
----------
Subscribes to:
  /joint_states          (sensor_msgs/JointState)       – actual robot joints
  /mirobot/command_joints (std_msgs/Float64MultiArray)  – commanded joints

For each message it calls ourFK.forward_kinematics() to compute the end-
effector pose (4×4 homogeneous matrix) and extracts the z-coordinate
(T[2, 3]).  Both z-series are plotted live in a matplotlib window versus
time, keeping only the most recent 1000 samples.

Blue  →  /joint_states   (actual)
Red   →  /mirobot/command_joints  (commanded)
"""

import threading
from collections import deque
import math
import signal

import numpy as np

import matplotlib
matplotlib.use("TkAgg")          # works headless-safe; change to "Qt5Agg" if preferred
import matplotlib.pyplot as plt
import matplotlib.animation as animation

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from mirobot_control import ourFK

MAX_POINTS = 1000


class PlotzNode(Node):

    def __init__(self):
        super().__init__("plotz")

        # Thread-safe deques (maxlen enforces the 1000-point window)
        self._lock = threading.Lock()
        self._t_actual:    deque[float] = deque(maxlen=MAX_POINTS)
        self._z_actual:    deque[float] = deque(maxlen=MAX_POINTS)
        self._t_command:   deque[float] = deque(maxlen=MAX_POINTS)
        self._z_command:   deque[float] = deque(maxlen=MAX_POINTS)
        self._t0: float | None = None   # wall-clock origin (seconds)
        self._logged_units_actual = False
        self._logged_units_command = False

        self.create_subscription(
            JointState,
            "/joint_states",
            self._joint_states_cb,
            10,
        )
        self.create_subscription(
            Float64MultiArray,
            "/mirobot/command_joints",
            self._command_joints_cb,
            10,
        )

        self.get_logger().info("plotz node started – waiting for messages...")

    # ------------------------------------------------------------------
    # helpers
    # ------------------------------------------------------------------

    def _now(self) -> float:
        """Return elapsed seconds since the first message arrived."""
        t = self.get_clock().now().nanoseconds * 1e-9
        if self._t0 is None:
            self._t0 = t
        return t - self._t0

    def _fk_z(self, angles) -> float | None:
        """Return the end-effector z from a joint-angle iterable, or None."""
        try:
            T = ourFK.forward_kinematics(angles)
            return float(T[2, 3])
        except Exception as exc:
            self.get_logger().warn(f"FK failed: {exc}")
            return None

    def _normalize_angles(self, raw_angles, source: str):
        """
        Normalize first 6 joint values to radians.
        Auto-detect degree input if any magnitude is clearly > 2π.
        """
        if len(raw_angles) < 6:
            return None

        angles = np.array(raw_angles[:6], dtype=float)
        looks_like_degrees = bool(np.max(np.abs(angles)) > (2.0 * math.pi + 0.5))

        if looks_like_degrees:
            angles = np.deg2rad(angles)

        angles = (angles + math.pi) % (2.0 * math.pi) - math.pi

        if source == "actual" and not self._logged_units_actual:
            unit = "degrees->radians" if looks_like_degrees else "radians"
            self.get_logger().info(
                f"/joint_states interpretation: {unit}. sample={angles.tolist()}"
            )
            self._logged_units_actual = True
        if source == "command" and not self._logged_units_command:
            unit = "degrees->radians" if looks_like_degrees else "radians"
            self.get_logger().info(
                f"/mirobot/command_joints interpretation: {unit}. sample={angles.tolist()}"
            )
            self._logged_units_command = True

        return angles

    # ------------------------------------------------------------------
    # callbacks
    # ------------------------------------------------------------------

    def _joint_states_cb(self, msg: JointState):
        angles = self._normalize_angles(list(msg.position), "actual")
        if angles is None:
            return
        z = self._fk_z(angles)
        self.get_logger().info(f"FK z from JOINT STATES: {z:.4f} m")
        if z is None:
            return
        with self._lock:
            self._t_actual.append(self._now())
            self._z_actual.append(z)

    def _command_joints_cb(self, msg: Float64MultiArray):
        angles = self._normalize_angles(list(msg.data), "command")
        if angles is None:
            return
        z = self._fk_z(angles)
        self.get_logger().info(f"FK z from COMMAND JOINTS: {z:.4f} m") 
        if z is None:
            return
        with self._lock:
            self._t_command.append(self._now())
            self._z_command.append(z)

    # ------------------------------------------------------------------
    # thread-safe snapshot for the animator
    # ------------------------------------------------------------------

    def get_data(self):
        with self._lock:
            return (
                list(self._t_actual),
                list(self._z_actual),
                list(self._t_command),
                list(self._z_command),
            )


def main(args=None):
    rclpy.init(args=args)
    node = PlotzNode()
    shutdown_once = threading.Event()

    def _request_shutdown():
        if shutdown_once.is_set():
            return
        shutdown_once.set()
        if rclpy.ok():
            rclpy.shutdown()

    # Spin the ROS2 node in a background thread so matplotlib can own the
    # main thread (required on most platforms).
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=False)
    spin_thread.start()

    # ---- matplotlib setup -----------------------------------------------
    fig, ax = plt.subplots()
    fig.suptitle("End-effector Z vs time")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Z (m)")
    ax.set_xlim(0.0, 10.0)
    ax.set_ylim(0.2155, 0.2165)  # zoom in around the expected range

    (line_actual,)  = ax.plot([], [], color="blue",  label="/joint_states (actual)")
    (line_command,) = ax.plot([], [], color="red",   label="/command_joints (cmd)")
    ax.legend(loc="upper right")

    def _update(_frame):
        t_a, z_a, t_c, z_c = node.get_data()

        line_actual.set_data(t_a, z_a)
        line_command.set_data(t_c, z_c)

        # Autoscale axes
        all_t = t_a + t_c
        if all_t:
            ax.set_xlim(min(all_t), max(all_t) + 1e-6)

        return line_actual, line_command

    ani = animation.FuncAnimation(
        fig, _update, interval=100, blit=False, cache_frame_data=False
    )

    def _on_close(_event):
        _request_shutdown()

    def _on_signal(_signum, _frame):
        _request_shutdown()
        plt.close(fig)

    fig.canvas.mpl_connect("close_event", _on_close)

    old_sigint = signal.getsignal(signal.SIGINT)
    old_sigterm = signal.getsignal(signal.SIGTERM)
    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    try:
        plt.show()          # blocks until window is closed
    finally:
        _request_shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        signal.signal(signal.SIGINT, old_sigint)
        signal.signal(signal.SIGTERM, old_sigterm)
        plt.close(fig)
