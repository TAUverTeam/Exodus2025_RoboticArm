"""Inverse and forward kinematics for a 5-DOF rover arm.

Joints
------
J1  base yaw      (vertical axis)
J2  shoulder pitch \
J3  elbow pitch     > parallel axes: these three move in one vertical plane
J4  wrist pitch    /
J5  gripper roll

Conventions
-----------
* Target (x, y, z) is the grip point, relative to the shoulder (J2 axis).
  x = forward, y = left, z = up.
* phi  = gripper pitch relative to horizontal (0 = forward, -pi/2 = down).
* Each joint angle is relative to the previous link. All zeros = arm fully
  straight, pointing forward and horizontal.
* Positive pitch = link tip moves up.
* The solver assumes the target is in front of the base (it always turns J1
  to face the target; it never reaches "over the top" backwards).

All angles are in radians.
"""

import math
from dataclasses import dataclass
from typing import Optional, Tuple

# --- Geometry (from the current URDF; will change with the new frame) -------
L1 = 0.40  # J2 -> J3  [m]
L2 = 0.45  # J3 -> J4  [m]
L3 = 0.13  # J4 -> grip point  [m]

# --- Shoulder offsets relative to the J1 axis (0 = J2 sits on the J1 axis) --
SHOULDER_HEIGHT = 0.0          # J2 above the origin of the target frame [m]
SHOULDER_FORWARD_OFFSET = 0.0  # J2 ahead of the J1 axis, in the arm plane [m]
SHOULDER_SIDE_OFFSET = 0.0     # J2 sideways from the J1 axis [m]
# TODO(side offset): if SHOULDER_SIDE_OFFSET != 0 the arm plane no longer
# passes through the J1 axis. Then:
#   theta1 = atan2(y, x) - asin(SHOULDER_SIDE_OFFSET / sqrt(x^2 + y^2))
#   r      = sqrt(x^2 + y^2 - SHOULDER_SIDE_OFFSET^2)
# (sign depends on which side the shoulder sits). Not implemented yet.

REACH_TOLERANCE = 1e-9  # lets targets exactly on the reach boundary pass


@dataclass
class IKResult:
    """Result of ik(). Check `reachable` before using `angles`."""

    reachable: bool
    angles: Optional[Tuple[float, float, float, float, float]] = None
    reason: str = ""


def _clamp(value: float, low: float = -1.0, high: float = 1.0) -> float:
    """Keep acos inputs inside [-1, 1] (rounding can push them just outside)."""
    return max(low, min(high, value))


def wrap_angle(angle: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    wrapped = math.atan2(math.sin(angle), math.cos(angle))
    return wrapped


def ik(
    x: float,
    y: float,
    z: float,
    phi: float,
    roll: float = 0.0,
    elbow_up: bool = True,
    l1: float = L1,
    l2: float = L2,
    l3: float = L3,
) -> IKResult:
    """Target pose -> joint angles (theta1..theta5), or 'unreachable'."""
    if SHOULDER_SIDE_OFFSET != 0.0:
        return IKResult(False, None, "unreachable: side offset not implemented")

    # Step 1: base yaw. Turn J1 to face the target; the rest is a 2D problem
    # in the vertical plane (r = horizontal distance, z = height).
    theta1 = math.atan2(y, x)
    r = math.hypot(x, y) - SHOULDER_FORWARD_OFFSET
    z = z - SHOULDER_HEIGHT

    # Step 2: wrist (J4) position. Step back from the grip point along the
    # gripper direction by L3.
    r4 = r - l3 * math.cos(phi)
    z4 = z - l3 * math.sin(phi)

    # Step 3: distance shoulder -> wrist, and reach check.
    d = math.hypot(r4, z4)
    if d > l1 + l2 + REACH_TOLERANCE:
        return IKResult(False, None, "unreachable: target too far")
    if d < abs(l2 - l1) - REACH_TOLERANCE:
        return IKResult(False, None, "unreachable: target too close")
    if d < 1e-12:
        # Only possible when l1 == l2: wrist on the shoulder, theta2 undefined.
        return IKResult(False, None, "unreachable: wrist on shoulder axis")

    # Step 4: elbow. Triangle shoulder-elbow-wrist with sides l1, l2, d.
    # gamma is the inside angle at the elbow (law of cosines).
    gamma = math.acos(_clamp((l1**2 + l2**2 - d**2) / (2 * l1 * l2)))

    # Step 5: shoulder. alpha = direction to the wrist, beta = inside angle
    # at the shoulder between link 1 and the shoulder->wrist line.
    alpha = math.atan2(z4, r4)
    beta = math.acos(_clamp((l1**2 + d**2 - l2**2) / (2 * l1 * d)))

    if elbow_up:
        theta3 = -(math.pi - gamma)
        theta2 = alpha + beta
    else:
        theta3 = math.pi - gamma
        theta2 = alpha - beta

    # Step 6: wrist. The three pitch angles add up to the gripper pitch.
    theta4 = wrap_angle(phi - (theta2 + theta3))

    # Step 7: roll passes straight through.
    theta5 = roll

    return IKResult(True, (theta1, theta2, theta3, theta4, theta5), "ok")


def fk(
    theta1: float,
    theta2: float,
    theta3: float,
    theta4: float,
    theta5: float = 0.0,
    l1: float = L1,
    l2: float = L2,
    l3: float = L3,
) -> Tuple[float, float, float, float, float]:
    """Joint angles -> (x, y, z, phi, roll) of the grip point."""
    # Absolute pitch of each link = sum of the relative joint angles so far.
    a1 = theta2
    a2 = theta2 + theta3
    phi = theta2 + theta3 + theta4

    # Walk along the three links in the vertical plane.
    r = l1 * math.cos(a1) + l2 * math.cos(a2) + l3 * math.cos(phi)
    z = l1 * math.sin(a1) + l2 * math.sin(a2) + l3 * math.sin(phi)

    r += SHOULDER_FORWARD_OFFSET
    z += SHOULDER_HEIGHT

    # Rotate the plane around the vertical axis by theta1.
    x = r * math.cos(theta1)
    y = r * math.sin(theta1)
    return x, y, z, wrap_angle(phi), theta5


def joint_positions_rz(theta2, theta3, theta4, l1=L1, l2=L2, l3=L3):
    """Side-view (r, z) points: shoulder, elbow, wrist, grip. For plotting."""
    a1 = theta2
    a2 = theta2 + theta3
    a3 = theta2 + theta3 + theta4
    shoulder = (SHOULDER_FORWARD_OFFSET, SHOULDER_HEIGHT)
    elbow = (shoulder[0] + l1 * math.cos(a1), shoulder[1] + l1 * math.sin(a1))
    wrist = (elbow[0] + l2 * math.cos(a2), elbow[1] + l2 * math.sin(a2))
    grip = (wrist[0] + l3 * math.cos(a3), wrist[1] + l3 * math.sin(a3))
    return [shoulder, elbow, wrist, grip]
