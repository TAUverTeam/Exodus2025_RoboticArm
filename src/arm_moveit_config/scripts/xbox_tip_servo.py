#!/usr/bin/env python3
"""Move the gripper tip with the Xbox controller, using inverse kinematics.

Every tick: take the commanded joints, find where the tip is (fk), move that
target a little according to the sticks, and solve the joints for it (ik).

Two frames decide what "forward" means:
  base     forward/up are the arm base's. Good for lifting and carrying.
  gripper  forward is where the gripper points. Good for inserting and pulling.

Start selects gripper, Back selects base, only while the deadman is released.
Deadman, link-loss stop and gripper buttons are inherited from XboxJointServo.
"""

import math

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_ik import fk, ik, wrap_angle
from xbox_joint_servo import XboxJointServo

HALF_PI = math.pi / 2


def urdf_to_ik(q):
    """URDF joint angles -> arm_ik angles (zeros and directions differ)."""
    return (-q[0], HALF_PI - q[1], q[2] - HALF_PI, -HALF_PI - q[3], q[4])


def ik_to_urdf(t):
    """arm_ik angles -> URDF joint angles."""
    return (-t[0], HALF_PI - t[1], t[2] + HALF_PI, -HALF_PI - t[3], t[4])


def move_target(x, y, z, phi, forward, left, up, gripper_frame):
    """Shift the tip target by a small step given in the chosen frame [m]."""
    if not gripper_frame:
        return x + forward, y + left, z + up

    # The step lies in the arm plane, along the gripper (forward) and
    # perpendicular to it (up). "left" is sideways out of the arm plane.
    dr = forward * math.cos(phi) - up * math.sin(phi)
    dz = forward * math.sin(phi) + up * math.cos(phi)
    yaw = math.atan2(y, x)
    return (x + dr * math.cos(yaw) - left * math.sin(yaw),
            y + dr * math.sin(yaw) + left * math.cos(yaw),
            z + dz)


class XboxTipServo(XboxJointServo):
    def __init__(self) -> None:
        super().__init__("xbox_tip_servo")

        self.declare_parameter("link_lengths", [0.400, 0.4528, 0.213])
        self.declare_parameter("linear_speed", 0.05)   # m/s at full deflection
        self.declare_parameter("angular_speed", 0.25)  # rad/s, pitch and roll
        self.declare_parameter("base_frame_button", 6)     # Back
        self.declare_parameter("gripper_frame_button", 7)  # Start

        l1, l2, l3 = self.get_parameter("link_lengths").value
        self.lengths = {"l1": l1, "l2": l2, "l3": l3}
        self.linear_speed = float(self.get_parameter("linear_speed").value)
        self.angular_speed = float(self.get_parameter("angular_speed").value)
        self.base_frame_button = int(
            self.get_parameter("base_frame_button").value)
        self.gripper_frame_button = int(
            self.get_parameter("gripper_frame_button").value)
        self.gripper_frame = False

        if len(self.joint_names) != 5:
            raise RuntimeError("xbox_tip_servo needs exactly 5 arm joints")

    def _log_ready(self) -> None:
        self.get_logger().info(
            f"xbox_tip_servo ready, base frame. Deadman=button "
            f"{self.deadman_button} (hold RB to move).")

    def _on_deadman_released(self, joy) -> None:
        def pressed(index):
            return index < len(joy.buttons) and joy.buttons[index]

        wanted = self.gripper_frame
        if pressed(self.gripper_frame_button):
            wanted = True
        elif pressed(self.base_frame_button):
            wanted = False
        if wanted != self.gripper_frame:
            self.gripper_frame = wanted
            self.get_logger().info(
                "Frame -> " + ("gripper" if wanted else "base"))

    def _command_motion(self, joy, now, dt, speed_mult) -> None:
        def stick(source):
            return self._apply_deadband(self._source_value(source, joy))

        linear = self.linear_speed * speed_mult * dt
        angular = self.angular_speed * speed_mult * dt
        step = (
            stick("axis:1") * linear,         # left stick up: forward
            stick("axis:0") * linear,         # left stick left: left
            stick("trigger:rt-lt") * linear,  # RT up, LT down
            stick("axis:4") * angular,        # right stick up: pitch up
            stick("axis:3") * angular,        # right stick left/right: roll
        )
        if not any(step):
            return

        q = [self.commanded_positions.get(n, self.current_positions[n])
             for n in self.joint_names]
        target = self._solve_step(q, step, speed_mult * dt)
        if target is None:
            self.get_logger().warn(
                "Tip step refused (reach, joint limit or singular pose). "
                "Holding position.", throttle_duration_sec=1.0)
            return

        for name, position in zip(self.joint_names, target):
            self.commanded_positions[name] = position

        traj = JointTrajectory()
        traj.header.stamp = now.to_msg()
        traj.joint_names = list(self.joint_names)
        point = JointTrajectoryPoint()
        point.positions = target
        point.time_from_start = Duration(
            seconds=self.command_duration).to_msg()
        traj.points = [point]
        self.arm_pub.publish(traj)

    def _solve_step(self, q, step, scaled_dt):
        """Joints after the step, slowed to the joint speed limits, or None."""
        for _ in range(4):
            target = self._solve(q, step)
            if target is None:
                return None
            # How many times too fast is the fastest joint?
            excess = max(
                abs(new - old) / (limit * scaled_dt) for new, old, limit in
                zip(target, q, self.joint_velocity_scales))
            if excess <= 1.0:
                return target
            step = tuple(s * 0.95 / excess for s in step)
        return None

    def _solve(self, q, step):
        forward, left, up, d_phi, d_roll = step
        angles = urdf_to_ik(q)
        x, y, z, phi, roll = fk(*angles, **self.lengths)
        x, y, z = move_target(
            x, y, z, phi, forward, left, up, self.gripper_frame)

        # Stay on the current elbow side; the other solution is a big jump.
        elbow_up = wrap_angle(angles[2]) <= 0.0
        result = ik(x, y, z, phi + d_phi, roll + d_roll, elbow_up,
                    **self.lengths)
        if not result.reachable:
            return None

        # Same angle, but on the turn closest to where the joint is now.
        target = [old + wrap_angle(new - old)
                  for new, old in zip(ik_to_urdf(result.angles), q)]
        for new, old, lo, hi in zip(
                target, q, self.joint_lower, self.joint_upper):
            # Outside a limit only moving back in is allowed.
            if (new > hi and new > old) or (new < lo and new < old):
                return None
        return target


def main(args=None) -> None:
    rclpy.init(args=args)
    node = XboxTipServo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
