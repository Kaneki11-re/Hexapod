"""Gait math: /cmd_vel -> per-leg foot targets. No ROS dependency.

Kept independent of hex_ik on purpose (per project requirement): this module
only knows about nominal foot positions and body-frame velocities, never
about joint angles.

Adding a new periodic gait (ripple/wave/tetrapod) later should only require
adding a new GAIT_GROUP_PHASES entry mapping leg_id -> phase-offset-in-cycle
(tripod uses 2 groups at phase 0.0/0.5; wave uses 6 groups at 0, 1/6, 2/6...;
ripple/tetrapod use their own group counts) -- the swing/stance envelope,
velocity handling and state machine below are shared by all of them.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum, auto
from typing import Dict, Tuple

Vec3 = Tuple[float, float, float]

# Leg-id -> phase offset within one gait cycle (0.0 - 1.0), per pattern.
# Numbering/orientation must match the robot: legs 1,3,5 vs 2,4,6 as verified
# against hex_description/urdf/mechanical_params.xacro leg layout.
GAIT_GROUP_PHASES = {
    'TRIPOD': {1: 0.0, 3: 0.0, 5: 0.0, 2: 0.5, 4: 0.5, 6: 0.5},
    # 'WAVE':   {1: 0/6, 2: 1/6, 3: 2/6, 4: 3/6, 5: 4/6, 6: 5/6},   # future
    # 'RIPPLE': {...},   # future
    # 'TETRAPOD': {...}, # future
}


class GaitState(Enum):
    STAND = auto()  # explicit nominal pose, cmd_vel within deadband
    STOP = auto()  # safety hold at last commanded pose, cmd_vel stream stale
    TRIPOD = auto()  # continuous tripod walking


@dataclass
class GaitParams:
    step_height: float = 0.02
    step_length: float = 0.03  # a.k.a. max stride per full cycle
    period: float = 1.2  # seconds per full gait cycle
    stance_ratio: float = 0.5  # fraction of cycle spent in stance (0-1)
    max_linear_velocity: float = 0.15  # m/s, clamps cmd_vel.linear before use
    max_angular_velocity: float = 0.8  # rad/s, clamps cmd_vel.angular.z
    cmd_vel_deadband: float = 0.01  # below this speed -> treat as STAND
    cmd_vel_timeout_sec: float = 0.5  # no /cmd_vel this long -> STOP (freeze)


@dataclass
class LegNominal:
    leg_id: int
    position: Vec3  # nominal (stand-pose) foot position, base_link frame


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class GaitEngine:
    """Stateful per-tick gait evaluator. One instance drives all 6 legs."""

    def __init__(self, nominals: Dict[int, LegNominal], params: GaitParams,
                 pattern: str = 'TRIPOD'):
        self.nominals = nominals
        self.params = params
        if pattern not in GAIT_GROUP_PHASES:
            raise ValueError(f'unknown gait pattern {pattern!r}')
        self.pattern = pattern
        self.state = GaitState.STAND
        self._last_output: Dict[int, Vec3] = {
            leg_id: n.position for leg_id, n in nominals.items()
        }

    def set_pattern(self, pattern: str) -> None:
        if pattern not in GAIT_GROUP_PHASES:
            raise ValueError(f'unknown gait pattern {pattern!r}')
        self.pattern = pattern

    def update(self, t_sec: float, vx: float, vy: float, wz: float,
               cmd_vel_age_sec: float) -> Dict[int, Vec3]:
        """Compute this tick's per-leg foot targets.

        t_sec: monotonic clock, used as the free-running gait phase clock
               (NOT reset on state transitions, so re-entering TRIPOD from
               STAND never produces a foot-position jump: at near-zero
               stride the walking envelope already collapses onto the
               nominal pose, see _leg_target below).
        cmd_vel_age_sec: seconds since the last /cmd_vel was received.
        """
        p = self.params
        speed = math.hypot(vx, vy)
        stale = cmd_vel_age_sec > p.cmd_vel_timeout_sec

        if stale:
            self.state = GaitState.STOP
            return dict(self._last_output)

        if speed < p.cmd_vel_deadband and abs(wz) < p.cmd_vel_deadband:
            self.state = GaitState.STAND
            out = {leg_id: n.position for leg_id, n in self.nominals.items()}
            self._last_output = out
            return out

        self.state = GaitState.TRIPOD
        vx = _clamp(vx, p.max_linear_velocity)
        vy = _clamp(vy, p.max_linear_velocity)
        wz = _clamp(wz, p.max_angular_velocity)

        phase_offsets = GAIT_GROUP_PHASES[self.pattern]
        out: Dict[int, Vec3] = {}
        cycle_phase = (t_sec / p.period) % 1.0
        for leg_id, nominal in self.nominals.items():
            leg_phase = (cycle_phase + phase_offsets[leg_id]) % 1.0
            out[leg_id] = self._leg_target(nominal, leg_phase, vx, vy, wz)
        self._last_output = out
        return out

    def _leg_target(self, nominal: LegNominal, phase: float,
                     vx: float, vy: float, wz: float) -> Vec3:
        p = self.params
        nx, ny, nz = nominal.position

        # body-frame velocity of this foot: translation + rotation about
        # base_link's Z through the nominal foot position (v = omega x r).
        leg_vx = vx - wz * ny
        leg_vy = vy + wz * nx

        stride_x = leg_vx * p.period * p.stance_ratio
        stride_y = leg_vy * p.period * p.stance_ratio
        stride_mag = math.hypot(stride_x, stride_y)
        if stride_mag > p.step_length:
            scale = p.step_length / stride_mag
            stride_x *= scale
            stride_y *= scale

        if phase < p.stance_ratio:
            # stance: foot planted, sweeps from +half-stride to -half-stride
            # (the body moves forward under a foot fixed to the ground).
            s = phase / p.stance_ratio if p.stance_ratio > 0 else 0.0
            frac = 0.5 - s
            dz = 0.0
        else:
            # swing: lift, reposition from -half-stride to +half-stride, lower.
            swing_span = 1.0 - p.stance_ratio
            s = (phase - p.stance_ratio) / swing_span if swing_span > 0 else 0.0
            frac = -0.5 + s
            dz = p.step_height * math.sin(math.pi * s)

        return (nx + frac * stride_x, ny + frac * stride_y, nz + dz)
