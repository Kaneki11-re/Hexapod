"""Analytical 3-DOF leg kinematics (coxa yaw / femur pitch / tibia pitch).

Pure math, no ROS dependency -- keeps hex_ik_node.py a thin ROS wrapper around
this and lets the math be unit tested standalone.

Derivation assumes the standard hexapod leg layout confirmed present in
hex_description/urdf/mechanical_params.xacro + leg.xacro for this robot:
  - coxa_joint rotates about local Z (theta1), static origin xyz/yaw per leg.
  - femur_joint rotates about local Y (theta2), static origin xyz in the
    (rotating) coxa frame, zero static rpy.
  - tibia_joint rotates about local Y (theta3), static origin xyz in the
    (rotating) femur frame, PLUS a static yaw rotation (typically pi) baked
    into the tibia joint's <origin rpy>.
  - the foot/toe point is a fixed offset in the (rotating) tibia link frame.

All six derived scalar constants below (a, s_lat, c, l2, l3, beta3) are
computed FROM the parsed per-leg geometry (LegGeometry), not hardcoded --
if mechanical_params.xacro changes, re-parsing the URDF and rebuilding
LegGeometry picks up the change automatically. See hex_ik_node.py for the
URDF parsing step.

Frame convention (matches hex_description/urdf/robot.xacro): +X forward,
+Y left, +Z up, all in base_link.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


def _rot_z(a: float):
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _rot_y(a: float):
    c, s = math.cos(a), math.sin(a)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _matmul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _matvec(m, v):
    return tuple(sum(m[i][k] * v[k] for k in range(3)) for i in range(3))


def _add(u, v):
    return (u[0] + v[0], u[1] + v[1], u[2] + v[2])


def _sub(u, v):
    return (u[0] - v[0], u[1] - v[1], u[2] - v[2])


@dataclass
class JointLimits:
    lower: float
    upper: float

    def contains(self, angle: float, tol: float = 1e-6) -> bool:
        return (self.lower - tol) <= angle <= (self.upper + tol)


@dataclass
class LegGeometry:
    """Per-leg static geometry, parsed at runtime from robot_description.

    All fields are exactly the values that appear as <origin>/<axis> in
    leg.xacro (instantiated per-leg by mechanical_params.xacro), plus the
    foot-tip offset (which mechanical_params.xacro documents cannot be
    parsed from robot_description -- it comes from the tibia_foot_xyz
    override parameter, see hex_ik_node.py).
    """

    leg_id: int
    hip_xyz: tuple  # coxa_joint origin xyz, in base_link
    hip_yaw: float  # coxa_joint origin rpy.z (static mount yaw)
    j2_xyz: tuple  # femur_joint origin xyz, in coxa link frame
    j3_xyz: tuple  # tibia_joint origin xyz, in femur link frame
    j3_yaw: float  # tibia_joint origin rpy.z (static, e.g. pi)
    foot_xyz: tuple  # foot-tip offset, in tibia link frame
    coxa_limits: JointLimits
    femur_limits: JointLimits
    tibia_limits: JointLimits


class LegIK:
    """Analytical IK/FK for one leg. Construct once per leg from LegGeometry."""

    def __init__(self, geom: LegGeometry):
        self.geom = geom
        j2 = geom.j2_xyz
        j3 = geom.j3_xyz
        foot = geom.foot_xyz

        # Femur-pivot offset, decomposed into (radial, lateral, vertical)
        # relative to the hip, expressed in the coxa's own rotating frame
        # (theta1-invariant components):
        self.a = j2[0]      # radial offset of femur pivot from hip axis
        self.c = j2[2]      # vertical offset of femur pivot from hip

        # Total fixed lateral (out-of-plane) offset from hip to foot.
        # Rotations about the femur/tibia (Y) axis cannot change a vector's
        # component along that same axis's perpendicular-in-plane pair, so
        # every off-plane contribution along the coxa's local Y axis simply
        # sums (with sign) regardless of theta2/theta3. Verified numerically
        # against the full transform chain (see project offline validation).
        # tibia's local Y axis is flipped by the static j3_yaw rotation
        # (nominally pi -> -1), which flips the sign of foot's y-contribution.
        tibia_y_flip = -1.0 if math.cos(geom.j3_yaw) < 0 else 1.0
        self.s_lat = j2[1] + j3[1] + tibia_y_flip * foot[1]

        # Femur segment (pivot -> tibia pivot), projected into the leg's
        # vertical plane (radial, vertical); its own lateral component (j3[1])
        # already folded into s_lat above.
        self.l2 = math.hypot(j3[0], j3[2])

        # Tibia segment (tibia pivot -> foot), projected into-plane, plus the
        # fixed angular offset beta3 between the femur's zero-angle direction
        # and the tibia segment's zero-angle direction (from the static
        # j3_yaw flip + the foot offset's own angle in the tibia frame).
        self.l3 = math.hypot(foot[0], foot[2])
        # Closed form (validated numerically against the full transform
        # chain): for j3_yaw = pi (tibia_y_flip = -1), beta3 = atan2(foot.z,
        # -foot.x); for j3_yaw = 0 (no static flip) it is atan2(foot.z, foot.x).
        self.beta3 = math.atan2(foot[2], tibia_y_flip * foot[0])

    def forward(self, theta1: float, theta2: float, theta3: float):
        """Exact FK via the full transform chain. Used for IK-solution
        verification (never trust the closed form without checking it)."""
        g = self.geom
        r_hip = _matmul(_rot_z(g.hip_yaw), _rot_z(theta1))
        p2 = _add(g.hip_xyz, _matvec(r_hip, g.j2_xyz))
        r_femur = _matmul(r_hip, _rot_y(theta2))
        p3 = _add(p2, _matvec(r_femur, g.j3_xyz))
        r_tibia = _matmul(_matmul(r_femur, _rot_z(g.j3_yaw)), _rot_y(theta3))
        return _add(p3, _matvec(r_tibia, g.foot_xyz))

    def _within_limits(self, theta1, theta2, theta3) -> bool:
        g = self.geom
        return (
            g.coxa_limits.contains(theta1)
            and g.femur_limits.contains(theta2)
            and g.tibia_limits.contains(theta3)
        )

    def solve(self, target_xyz, fk_tol: float = 1e-4):
        """Solve IK for a foot target in base_link frame.

        Tries both coxa branches (leg pointing "at" vs "through" the hip)
        combined with both elbow branches, in that order, and returns the
        first candidate that (a) satisfies all three joint limits and
        (b) round-trips through forward() within fk_tol. Never returns a
        NaN/partial solution -- returns None if nothing valid is found so
        the caller can hold the last good command instead of publishing
        garbage.

        Returns (theta1, theta2, theta3) or None.
        """
        g = self.geom
        px, py, pz = target_xyz
        dx = px - g.hip_xyz[0]
        dy = py - g.hip_xyz[1]
        dz = pz - g.hip_xyz[2]

        radius = math.hypot(dx, dy)
        if radius < abs(self.s_lat):
            return None  # target inside the coxa's unreachable "dead cylinder"
        delta = math.atan2(dy, dx)
        base = math.asin(max(-1.0, min(1.0, self.s_lat / radius)))
        u_mag = math.sqrt(max(radius * radius - self.s_lat * self.s_lat, 0.0))

        candidates = []
        for coxa_branch, phi, u in (
            (0, delta - base, u_mag),
            (1, delta - (math.pi - base), -u_mag),
        ):
            theta1 = phi - g.hip_yaw
            # normalize to (-pi, pi] -- the two phi branches above are only
            # defined mod 2*pi, and the coxa's real travel is a small
            # sub-range of that, so an un-normalized angle can spuriously
            # look out-of-limits when a normalized one is not.
            theta1 = (theta1 + math.pi) % (2.0 * math.pi) - math.pi
            rho = u - self.a
            zeta = dz - self.c
            r2 = rho * rho + zeta * zeta
            denom = 2.0 * self.l2 * self.l3
            if denom <= 0.0:
                continue
            d = (r2 - self.l2 * self.l2 - self.l3 * self.l3) / denom
            if abs(d) > 1.0 + 1e-9:
                continue
            d = max(-1.0, min(1.0, d))
            big_theta = math.atan2(zeta, rho)
            for elbow_sign in (1.0, -1.0):
                elbow = elbow_sign * math.acos(d)
                psi = big_theta - math.atan2(
                    self.l3 * math.sin(elbow), self.l2 + self.l3 * math.cos(elbow)
                )
                theta2 = -psi
                theta3 = elbow - self.beta3
                candidates.append((coxa_branch, elbow_sign, theta1, theta2, theta3))

        for _coxa_branch, _elbow_sign, theta1, theta2, theta3 in candidates:
            if not self._within_limits(theta1, theta2, theta3):
                continue
            check = self.forward(theta1, theta2, theta3)
            err = math.dist(check, target_xyz)
            if err <= fk_tol:
                return (theta1, theta2, theta3)
        return None
