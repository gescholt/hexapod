"""Foothold plan: where the next steps land, sent by the planner (Jetson) to the step executor
(the firmware's gait). Written as the message we would propose adding to the builder's
protocol, so keep it small, fixed-size and checkable.

Frame: the executor's odometry frame "odom". The executor integrates its own commanded body
motion (x, y, yaw; z = ground at the start) and publishes that pose with a timestamp; the
planner aligns its map to it and expresses footholds there. Odometry drift is then the
planner's problem (it sees both its map and the executor's pose), not the firmware's.

Matching: each foothold names the leg's swing number (the executor counts lift-offs per
leg and publishes the next number). A foothold for any other swing is ignored, so a late
plan can't land a foot where the previous step was meant to go. The executor reads the
foothold at lift-off and accepts updates until the swing is RETARGET_UNTIL done.

Safety: a plan expires `ttl` after its stamp; the executor then uses its default footholds.
The executor still clamps every target to reach and joint limits and owns timing and landing.
"""
from __future__ import annotations

from dataclasses import dataclass, field

RETARGET_UNTIL = 0.5      # fraction of a swing after which a foothold is no longer changed
DEFAULT_TTL = 0.6         # s


@dataclass(frozen=True)
class Foothold:
    leg: int
    swing: int                # the leg's swing number this target is for
    x: float                  # odom frame, m
    y: float
    z: float                  # expected ground height, m
    apex: float | None = None  # highest foot height during the swing (odom z, m); None = executor default


@dataclass
class FootholdPlan:
    stamp: float              # planner time the plan refers to, s (same clock as the executor)
    footholds: dict[int, Foothold] = field(default_factory=dict)
    ttl: float = DEFAULT_TTL

    def valid(self, now: float) -> bool:
        return now - self.stamp <= self.ttl

    def for_swing(self, leg: int, swing: int, now: float) -> Foothold | None:
        f = self.footholds.get(leg)
        if f is None or f.swing != swing or not self.valid(now):
            return None
        return f


@dataclass(frozen=True)
class LegPlanState:
    """What the executor publishes per leg so a planner can plan the next touchdown."""
    leg: int
    swinging: bool
    next_swing: int           # swing number the next (or current) foothold is for
    t_liftoff: float          # when that swing starts (past if swinging), s
    t_touchdown: float        # when it is due to land, s
    liftoff: tuple            # (x, y, z) odom: where the swing starts (now, if still planted)
    nominal: tuple            # (x, y, z) odom: default touchdown point
    retargetable: bool        # a foothold sent now can still change this swing
