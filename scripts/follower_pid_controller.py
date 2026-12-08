
#!/usr/bin/env python3

import time
import math

import rclpy
from rclpy.node import Node
from tf2_ros import (
    Buffer,
    ConnectivityException,
    ExtrapolationException,
    LookupException,
    TransformListener,
)

from pymavlink import mavutil


# ============================================================
# CONFIGURATION
# ============================================================

CONNECTION = 'tcp:127.0.0.1:5772'

# Desired distance behind the leader
FOLLOW_DISTANCE = 1.0

# Position controller
KP_POSITION = 0.5
KI_POSITION = 0.05
KD_POSITION = 0.05
MAX_POSITION_INTEGRAL = 1.0
#MAX_COMMAND = 0.35

# Heading controller
KP_YAW = 0.3
MAX_YAW_COMMAND = 0.35
MAX_YAW_COMMAND_RATE = 0.35
BEARING_DEADBAND = math.radians(6.0)

# Safety
STOP_DISTANCE = 0.25

# Standard AprilTag convention:
# Negative Z points out from the rear-facing tag
# towards the follower.
FOLLOW_OFFSET_SIGN = 1.0


# ============================================================
# GEOMETRY
# ============================================================

def rotate_vector_by_quaternion(vector, q):
    """
    Rotate a 3D vector using a ROS quaternion.

    Quaternion order: x, y, z, w.

    This method is only needed because we want to stay 1 meter away from the tag's center, 
    which is located on the back of the leader. The rotation of the tag is calculated by apriltag,
    but since we need some additional math to translate that rotation to a point that is 1 meter behind the tags center,
    in the right direction. This is what this method does. 
    """

    qx = q.x
    qy = q.y
    qz = q.z
    qw = q.w

    # Normalize quaternion
    norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)

    if norm < 1e-9:
        raise ValueError("Invalid zero-length quaternion")

    qx /= norm
    qy /= norm
    qz /= norm
    qw /= norm

    vx, vy, vz = vector

    # t = 2 * cross(q_vector, vector)
    tx = 2.0 * (qy*vz - qz*vy)
    ty = 2.0 * (qz*vx - qx*vz)
    tz = 2.0 * (qx*vy - qy*vx)

    # Rotated vector = vector + qw*t + cross(q_vector, t)
    rx = vx + qw*tx + (qy*tz - qz*ty)
    ry = vy + qw*ty + (qz*tx - qx*tz)
    rz = vz + qw*tz + (qx*ty - qy*tx)

    return rx, ry, rz


def calculate_desired_position(transform):
    """
    Calculate the desired camera position relative to the
    current camera origin.

    The desired position is FOLLOW_DISTANCE behind the tag,
    expressed in the tag's coordinate frame.
    """

    translation = transform.transform.translation
    rotation = transform.transform.rotation

    # Current tag position in camera coordinates
    tag_x = translation.x
    tag_y = translation.y
    tag_z = translation.z

    # Desired offset in tag coordinates
    offset = (
        0.0,
        0.0,
        FOLLOW_OFFSET_SIGN * FOLLOW_DISTANCE
    )

    # Rotate offset into camera coordinates
    offset_x, offset_y, offset_z = rotate_vector_by_quaternion(
        offset,
        rotation
    )

    # Desired camera position, expressed in current camera frame
    desired_x = tag_x + offset_x
    desired_y = tag_y + offset_y
    desired_z = tag_z + offset_z

    return desired_x, desired_y, desired_z


# def calculate_tag_normal_bearing(transform):
#     """Return the horizontal bearing of the tag's +Z axis in camera coordinates."""

#     normal_x, _, normal_z = rotate_vector_by_quaternion(
#         (0.0, 0.0, -1.0),
#         transform.transform.rotation
#     )

#     return math.atan2(normal_x, normal_z)


# ============================================================
# FOLLOWER CONTROLLER
# ============================================================

class FollowerController(Node):

    def __init__(self):
        super().__init__('follower_controller')

        # MAVLink connection
        self.mav = mavutil.mavlink_connection(CONNECTION)
        self.mav.wait_heartbeat()

        mode = self.mav.mode_mapping()

        if mode and 'MANUAL' in mode:
            self.mav.set_mode(mode['MANUAL'])

        self.mav.arducopter_arm()

        # TF2
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )
        self.last_yaw_command = 0.0
        self.last_control_time = time.monotonic()
        self.reset_position_controller()

        # Control timer: 20 Hz we could change this, since the aprli tag detection probably is not publishing that fast.
        self.timer = self.create_timer(
            0.05,
            self.control_loop
        )

        self.get_logger().info(
            f'Follower started. Target distance: '
            f'{FOLLOW_DISTANCE:.2f} m'
        )

    # --------------------------------------------------------
    # MAVLINK
    # --------------------------------------------------------

    def send_control(self, forward, lateral, vertical, yaw=0.0):

        forward = max(-1.0, min(1.0, forward))
        lateral = max(-1.0, min(1.0, lateral))
        vertical = max(-1.0, min(1.0, vertical))
        yaw = max(-1.0, min(1.0, yaw))

        self.mav.mav.manual_control_send(
            self.mav.target_system,
            int(forward * 1000),
            int(lateral * 1000),
            int(500 + vertical * 500),
            int(yaw * 1000),
            0,
        )

    def halt(self):
        self.send_control(0.0, 0.0, 0.0, 0.0)
        self.last_yaw_command = 0.0
        self.reset_position_controller()

    def reset_position_controller(self):
        self.position_integrals = {
            'forward': 0.0,
            'lateral': 0.0,
            'vertical': 0.0,
        }
        self.previous_position_errors = {
            'forward': None,
            'lateral': None,
            'vertical': None,
        }

    # --------------------------------------------------------
    # MAIN CONTROL LOOP
    # --------------------------------------------------------

    def control_loop(self):
        now = time.monotonic()
        dt = now - self.last_control_time
        self.last_control_time = now
        position_dt = dt
        if position_dt <= 0.0 or position_dt > 0.5:
            self.reset_position_controller()
            position_dt = 0.0

        # Get AprilTag pose relative to follower camera
        try:
            transform = self.tf_buffer.lookup_transform(
                'bluerov2_2/camera_left',
                'leader_tag_frame',
                rclpy.time.Time(),
            )

        except (
            LookupException,
            ConnectivityException,
            ExtrapolationException
        ):
            self.halt()
            return

        # Read tag position
        translation = transform.transform.translation

        tag_x = translation.x
        tag_y = translation.y
        tag_z = translation.z

        # Actual straight-line distance to tag
        tag_distance = math.sqrt(
            tag_x**2 + tag_y**2 + tag_z**2
        )

        # Stop if tag is extremely close
        if tag_distance < STOP_DISTANCE:
            self.halt()
            self.get_logger().warning(
                'Tag too close. Stopping.'
            )
            return

        # Calculate desired following position
        desired_x, desired_y, desired_z = (
            calculate_desired_position(transform)
        )

        # Position error relative to camera origin
        error_x = desired_x
        error_y = desired_y
        error_z = desired_z

        # ROS optical frame:
        # X = right, Y = down, Z = forward.
        position_errors = {
            'forward': error_z,
            'lateral': error_x,
            'vertical': -error_y,
        }
        position_commands = {}
        for axis, error in position_errors.items():
            integral = self.position_integrals[axis] + error * position_dt
            integral = max(
                -MAX_POSITION_INTEGRAL,
                min(MAX_POSITION_INTEGRAL, integral)
            )
            previous_error = self.previous_position_errors[axis]
            derivative = (
                0.0
                if previous_error is None or position_dt == 0.0
                else (error - previous_error) / position_dt
            )
            self.position_integrals[axis] = integral
            self.previous_position_errors[axis] = error
            position_commands[axis] = (
                KP_POSITION * error
                + KI_POSITION * integral
                + KD_POSITION * derivative
            )

        forward_command = position_commands['forward']
        lateral_command = position_commands['lateral']
        vertical_command = position_commands['vertical']

        # Limit movement commands
        # forward_command = max(
        #     -MAX_COMMAND,
        #     min(MAX_COMMAND, forward_command)
        # )

        # lateral_command = max(
        #     -MAX_COMMAND,
        #     min(MAX_COMMAND, lateral_command)
        # )

        # vertical_command = max(
        #     -MAX_COMMAND,
        #     min(MAX_COMMAND, vertical_command)
        # )

        # Track the tag center to keep it in view during leader turns.
        bearing = math.atan2(tag_x, tag_z)
        # Previous target: align the camera with the tag's normal.
        # bearing = calculate_tag_normal_bearing(transform)
        
        if abs(bearing) < BEARING_DEADBAND:
            bearing_error = 0.0
        else:
            bearing_error = (
                bearing
                - math.copysign(BEARING_DEADBAND, bearing)
            )

        yaw_command = KP_YAW * bearing_error

        yaw_command = max(
            -MAX_YAW_COMMAND,
            min(MAX_YAW_COMMAND, yaw_command)
        )

        yaw_delta = yaw_command - self.last_yaw_command
        max_yaw_delta = MAX_YAW_COMMAND_RATE * dt
        yaw_delta = max(
            -max_yaw_delta,
            min(max_yaw_delta, yaw_delta)
        )
        yaw_command = self.last_yaw_command + yaw_delta
        self.last_yaw_command = yaw_command

        # Send commands
        self.send_control(
            forward_command,
            lateral_command,
            vertical_command,
            yaw_command
        )

        # Diagnostic information
        self.get_logger().info(
            f'tag_distance={tag_distance:.2f} m | '
            f'tag_center_bearing={math.degrees(bearing):.1f} deg | '
            f'desired_position=('
            f'{desired_x:.2f}, '
            f'{desired_y:.2f}, '
            f'{desired_z:.2f}) | '
            f'commands=('
            f'{forward_command:.2f}, '
            f'{lateral_command:.2f}, '
            f'{vertical_command:.2f}, '
            f'{yaw_command:.2f})',
            throttle_duration_sec=0.5
        )

    # --------------------------------------------------------
    # SHUTDOWN
    # --------------------------------------------------------

    def stop(self):
        self.halt()
        self.mav.arducopter_disarm()


# ============================================================
# MAIN
# ============================================================

def main():

    rclpy.init()

    node = FollowerController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
