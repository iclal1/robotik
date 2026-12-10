#!/usr/bin/env python3
"""Pure geometry for conservative, non-holonomic rear-of-cube recovery.

No ROS dependencies.  ALL candidates are geometrical suggestions only; a ROS
controller must still preflight them against obstacles and pass every command
through its real-time collision guard.  Axes are arena/map-aligned metres.
"""
from dataclasses import dataclass
import math

CUBE_CONTACT_M = 0.3275
MIN_BLADE_CLEARANCE_M = 0.17
MIN_REAR_LEAD_M = CUBE_CONTACT_M + MIN_BLADE_CLEARANCE_M
MAX_CAMERA_STANDOFF_M = 1.065


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class RearLeg:
    x: float
    y: float
    facing: float
    travel_yaw: float
    direction: int
    length: float
    turn: float
    lead: float
    mode: str


def geometry(cube, goal, pose):
    dx, dy = goal[0]-cube[0], goal[1]-cube[1]
    if math.hypot(dx, dy) < .09:
        raise ValueError('Destination coincides with cube position')
    h = math.atan2(dy, dx)
    ux, uy = math.cos(h), math.sin(h)
    rx, ry = pose[0]-cube[0], pose[1]-cube[1]
    side = -rx*uy+ry*ux
    behind = -rx*ux-ry*uy
    blade = -(cube[0]-pose[0])*math.sin(pose[2]) + (cube[1]-pose[1])*math.cos(pose[2])
    yaw = wrap(h-pose[2])
    return h, side, behind, blade, yaw


def sample_leg(cube, goal, pose):
    """Return diverse reverse-first, forward-second potential standoffs.

    A reverse diagonal moves AWAY from a cube when the robot is already near
    its rear. This is the missing option in the V15/V16 forward-arc recovery.
    No physical collision approval is implied.
    """
    h, side, behind, _, _ = geometry(cube, goal, pose)
    ux, uy = math.cos(h), math.sin(h)
    leads = [
        max(.70, behind+.12), max(.78, behind+.20),
        max(.86, behind+.28), .79, .88, .98, 1.055,
        max(MIN_REAR_LEAD_M+.04, behind-.12),
        max(MIN_REAR_LEAD_M+.04, behind-.20),
    ]
    legs, seen = [], set()
    for lead in leads:
        if not MIN_REAR_LEAD_M <= lead <= MAX_CAMERA_STANDOFF_M:
            continue
        # Keep away from the corners with room for the entire robot envelope.
        x, y = cube[0]-lead*ux, cube[1]-lead*uy
        if not (-2.73 <= x <= 2.73 and -1.72 <= y <= 1.72):
            continue
        if round(lead, 3) in seen:
            continue
        seen.add(round(lead, 3))
        dx, dy = x-pose[0], y-pose[1]
        d = math.hypot(dx, dy)
        if d < .045 or d > .55:
            continue
        bearing = math.atan2(dy, dx)
        direction = 1 if math.cos(wrap(bearing-pose[2])) >= 0 else -1
        arrival = wrap(bearing+(math.pi if direction == -1 else 0))
        turn = abs(wrap(arrival-pose[2]))
        # A turn up to ~70 degrees may be fine at a distant standoff.  It
        # MUST pass the swept-footprint check in the ROS caller.
        if turn > 1.24:
            continue
        # Ensure all points on the short straight leg remain separated from
        # the cube, including the chassis during low-speed steering.
        if min(math.dist(cube, (pose[0]+t*dx, pose[1]+t*dy))
               for t in (0., .25, .5, .75, 1.)) < MIN_REAR_LEAD_M:
            continue
        legs.append(RearLeg(x, y, h, arrival, direction, d, turn, lead,
                            'reverse' if direction == -1 else 'forward'))
    # A smaller in-place turn and a SHORT REVERSE correction are preferable
    # to a sharp forward approach toward the cube and a long backtrack.
    legs.sort(key=lambda leg: (leg.direction != -1,
                              leg.turn + .45*leg.length,
                              -leg.lead))
    return legs
