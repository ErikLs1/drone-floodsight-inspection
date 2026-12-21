"""Talks to PX4 through ROS 2: reads where the drone is and tells it where to go."""

import math
import threading

import numpy as np
import rclpy
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleAttitude,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from rotation import rotation_from_quaternion

SETPOINT_RATE = 10  # per second. PX4 leaves offboard mode when the targets stop for half a second.
OFFBOARD_MODE = 6  # PX4's number for "take orders from a computer"
REPEAT_TIME = 1.0  # s, how long to wait before sending a command again that PX4 has not carried out

# How PX4 sends its messages: the newest one only, and a lost one is not sent again
PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class PX4(Node):
    """The drone as PX4 flies it."""

    def __init__(self):
        """Connect to PX4's topics and handle its messages in the background."""
        super().__init__("floodsight")
        self.position = None  # m
        self.velocity = None  # m/s
        self.rotation = None  # body to world
        self.armed = False
        self.in_offboard_mode = False
        self.landing = False
        self.request = None  # what PX4 should do: "fly" or "land", repeated until it does
        self.last_request = 0.0  # s, when it was last sent
        self.target = None  # m, where the drone should go
        self.target_yaw = 0.0  # rad, 0 = north, positive = towards east

        self.mode_publisher = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", PX4_QOS)
        self.target_publisher = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", PX4_QOS)
        self.command_publisher = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", PX4_QOS)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1", self.on_position, PX4_QOS)
        self.create_subscription(VehicleAttitude, "/fmu/out/vehicle_attitude", self.on_attitude, PX4_QOS)
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v4", self.on_status, PX4_QOS)
        self.create_timer(1 / SETPOINT_RATE, self.tick)

        executor = SingleThreadedExecutor()
        executor.add_node(self)
        self.background = threading.Thread(target=executor.spin, daemon=True)
        self.background.start()

    def go_to(self, target, yaw=0.0):
        """Fly to a place and turn the nose.

        Args:
            target: Where to go, in m. z is negative in the air.
            yaw: Where the nose should point in rad, 0 = north, positive = towards east.
        """
        self.target = np.array(target, dtype=float)
        self.target_yaw = yaw

    def take_control(self):
        """Switch PX4 to offboard mode and start the motors. Call go_to first: PX4 wants a target before it switches."""
        self.request = "fly"

    def land(self):
        """Let PX4 land where the drone is. It stops the motors by itself once it is on the ground."""
        self.request = "land"

    def tick(self):
        """Send the target, and repeat a command PX4 has not carried out yet. Runs SETPOINT_RATE times per second."""
        if self.target is not None and self.request != "land":
            self.send_target()
        seconds = self.now() / 1e6
        if self.request is None or self.carried_out() or seconds - self.last_request < REPEAT_TIME:
            return
        self.last_request = seconds
        if self.request == "fly":
            self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, OFFBOARD_MODE)
            self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        else:
            self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def carried_out(self):
        """True if PX4's status shows that it does what was asked. Messages can get lost, so this is checked."""
        if self.request == "fly":
            return self.armed and self.in_offboard_mode
        return self.landing or not self.armed

    def send_target(self):
        """Tell PX4 that a computer is in charge, and where to go."""
        self.mode_publisher.publish(OffboardControlMode(timestamp=self.now(), position=True))
        target = TrajectorySetpoint(timestamp=self.now(), position=self.target.astype(np.float32))
        target.velocity = [math.nan] * 3  # nan = no wish, PX4 decides
        target.acceleration = [math.nan] * 3
        target.yaw = self.target_yaw
        self.target_publisher.publish(target)

    def send_command(self, command, first=0.0, second=0.0):
        """Send PX4 a command with its first two settings."""
        message = VehicleCommand(timestamp=self.now(), command=command, param1=float(first), param2=float(second))
        message.target_system = message.target_component = message.source_system = message.source_component = 1
        message.from_external = True
        self.command_publisher.publish(message)

    def on_position(self, message):
        """Remember where PX4 thinks the drone is, once its estimate can be trusted."""
        if message.xy_valid and message.z_valid:
            self.position = np.array([message.x, message.y, message.z])
            self.velocity = np.array([message.vx, message.vy, message.vz])

    def on_attitude(self, message):
        """Remember how the drone leans and where its nose points."""
        self.rotation = rotation_from_quaternion(message.q)

    def on_status(self, message):
        """Remember whether the motors run, and whether PX4 takes orders from us or lands."""
        self.armed = message.arming_state == VehicleStatus.ARMING_STATE_ARMED
        self.in_offboard_mode = message.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        self.landing = message.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND

    def stop(self):
        """Stop handling messages and leave ROS 2."""
        self.executor.shutdown()
        self.background.join()
        self.destroy_node()
        rclpy.shutdown()

    def now(self):
        """Time in microseconds, as PX4 wants it."""
        return self.get_clock().now().nanoseconds // 1000


def start():
    """Start ROS 2 and connect to PX4.

    Returns:
        The PX4 node.
    """
    rclpy.init()
    return PX4()
