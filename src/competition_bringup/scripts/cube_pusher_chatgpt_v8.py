#!/usr/bin/env python3
"""ChatGPT V8: V6 GREEN + navigation unchanged; guard-aware RED/BLUE staging.

V6 delivered GREEN and navigated to RED in 55.58 simulated seconds, but stopped
because its RED staging turn was too close to the north wall. This subclass
retains V6's successful GREEN and transit logic. For RED/BLUE, it checks the
robot's full footprint along candidate staging maneuvers. When the current
pose is too close to a wall for a rotation, a short *reverse-only*, monitored
escape is attempted before planning a reverse-arrival alignment.

No collision monitor, emergency stop, or motor velocity guard is bypassed.
If there is no positively validated safe maneuver, the mission stops safely.
The pre-screen uses the existing map, while the live guard is authoritative.
Full 3/3 performance must be validated in Gazebo on the user's machine.
"""
import math
from dataclasses import dataclass

import numpy as np
import rclpy

from cube_pusher_competition_final_v3 import (
    CONTACT, CUBE_RADIUS, FRONT, MissionStop, arena_xy, wrap,
)
from cube_pusher_competition_final_v6 import CubePusher as V6Pusher

ARA_LEAD = .50                      # blade lead for the corner segments (V4 used .60)
MIN_LEAD, MAX_LEAD = .44, .66       # lead .44 leaves 11 cm between blade and cube
LEAD_OFFSETS = (0., -.02, .02, -.04, .04, -.06, .06)
TURN_CAPS = (1.0, .60, .45)         # rad/s ceilings tried for the staging turn
SLACK_OK = .03                      # desired EXTRA clearance beyond modeled guard margin
MIN_SAFE_SLACK = .012               # hard lower bound, NEVER accept negative clearance
BACKOFF_M = .24                     # distance for first RED/BLUE corner escape
BACKOFF_SPEED = .10                  # controlled reverse speed, guard still authoritative
GUARD_AGE = .10                     # assumed LiDAR age when predicting the guard margin
STAGE_ATTEMPTS = 3
RECOVERABLE = ('Persistent motion hold', 'Short move did not reach staging point',
               'Turn did not reach heading', 'Staging turn did not reach heading')
FRACTIONS = np.linspace(0., 1., 10)[:, None]
RECTS = ((-.20, .20, .15), (-.10, 0., .1675), (.20, FRONT, .12))  # chassis, wheels, blade


def base_at(axle, heading):
    """Chassis pose for a given drive-axle position (the axle is 5 cm aft of base)."""
    return axle[0]+.05*math.cos(heading), axle[1]+.05*math.sin(heading), heading


def sweep_slack(base, v, w, obstacles, twist=(0., 0.), age=GUARD_AGE):
    """Replica of V4.blocking_obstacle for static obstacles. Negative means hold."""
    ox, oy, radius = obstacles
    if not len(ox):
        return math.inf
    margin = .018+age*(max(abs(v), abs(twist[0]))+.32*max(abs(w), abs(twist[1])))
    c, s = math.cos(base[2]), math.sin(base[2])
    dx, dy = ox-base[0], oy-base[1]
    lx, ly = c*dx+s*dy, -s*dx+c*dy
    motions = [(v, w)]
    if abs(v-twist[0]) > .02 or abs(w-twist[1]) > .06:
        motions.append(twist)
    worst = math.inf
    for lv, av in motions:
        travel = FRACTIONS*lv*(.32+abs(lv)/2.)
        angle = FRACTIONS*av*(.32+abs(av)/4.)
        ca, sa = np.cos(angle), np.sin(angle)
        px = travel*np.cos(angle/2)+.05*(ca-1.)
        py = travel*np.sin(angle/2)+.05*sa
        ddx, ddy = lx-px, ly-py
        x, y = ca*ddx+sa*ddy, -sa*ddx+ca*ddy
        for rear, front, width in RECTS:
            ex = np.maximum(np.maximum(rear-x, x-front), 0.)
            ey = np.maximum(np.abs(y)-width, 0.)
            worst = min(worst, float(np.min(np.hypot(ex, ey)-radius-margin)))
    return worst


def turn_slack(axle, h0, h1, obstacles, cap):
    """Slack along an in-place turn about the axle, using the mission's turn law."""
    err0 = wrap(h1-h0)
    steps = max(1, int(abs(err0)/.05))
    worst = math.inf
    for k in range(steps+1):
        heading = wrap(h0+err0*k/steps)
        err = wrap(h1-heading)
        w = math.copysign(max(.10, min(cap, 1.9*abs(err))), err) if abs(err) > .025 else 0.
        worst = min(worst, sweep_slack(base_at(axle, heading), 0., w, obstacles,
                                       twist=(0., w)))
    return worst


@dataclass(frozen=True)
class Plan:
    lead: float
    arrival: str        # 'fwd' nose-first, 'rev' backing into the pivot point
    axle: tuple
    heading: float
    cap: float
    score: float
    parts: str

    @property
    def key(self):
        return self.lead, self.arrival


class CubePusher(V6Pusher):
    def __init__(self):
        super().__init__()
        self.get_logger().info('ChatGPT V8 active: V6 GREEN unchanged; guarded RED/BLUE escape')
        self.seg_mode = None
        self.seg_index = 0

    # ------------------------------------------------------------------ plumbing
    def segment(self, index, P, Q, dapp, waypoints, mode, last):
        self.seg_mode, self.seg_index = mode, index
        return super().segment(index, P, Q, dapp, waypoints, mode, last)

    def stage_turn(self, heading, tol=.025, cap=1.0):
        """V3's turn law with an explicit rate ceiling, every command still guarded."""
        self.phase = 'turn'
        start = self.sim
        while self.sim-start < 18.:
            p = self.cycle()
            error = wrap(heading-p[2])
            if abs(error) < tol:
                self.stop()
                return
            w = math.copysign(max(.10, min(cap, 1.9*abs(error))), error)
            self.command(p, 0., w)
        raise MissionStop('Staging turn did not reach heading')

    # ------------------------------------------------------------------ planning
    def planning_obstacles(self, around, reach):
        mx, my, cell = self.map_obstacles
        near = (np.abs(mx-around[0]) <= reach) & (np.abs(my-around[1]) <= reach)
        xs, ys, rs = [mx[near]], [my[near]], [np.full(int(near.sum()), cell)]
        for color, c in self.centers.items():
            # The guard treats every stored cube, including the selected one, as
            # an obstacle until the blade is authorized to touch it.
            xs.append(np.array([c[0]]))
            ys.append(np.array([c[1]]))
            # Previously delivered entries may be booleans or status objects.
            # Do not reinterpret them as metric uncertainty (V7 did).
            rs.append(np.array([float(CUBE_RADIUS) + .025]))
        return np.concatenate(xs), np.concatenate(ys), np.concatenate(rs)

    def stage_candidate(self, start, center, h, lead, arrival, via, obstacles):
        ux, uy = math.cos(h), math.sin(h)
        axle = (center[0]-(lead+.05)*ux, center[1]-(lead+.05)*uy)
        legs = [arena_xy(start, (-.05, 0.)), *[tuple(point) for point in via], axle]
        heading = start[2]
        pivot = path = math.inf
        for i in range(len(legs)-1):
            a, b = legs[i], legs[i+1]
            length = math.hypot(b[0]-a[0], b[1]-a[1])
            if length < .03:
                continue
            leg_heading = math.atan2(b[1]-a[1], b[0]-a[0])
            if arrival == 'rev' and i == len(legs)-2:
                leg_heading = wrap(leg_heading+math.pi)
            pivot = min(pivot, turn_slack(a, heading, leg_heading, obstacles, 1.0))
            n = max(1, int(length/.12))
            for k in range(n+1):
                point = (a[0]+(b[0]-a[0])*k/n, a[1]+(b[1]-a[1])*k/n)
                path = min(path, sweep_slack(base_at(point, leg_heading), 0., 0., obstacles))
            heading = leg_heading
        creep = sweep_slack(base_at(axle, heading), -.10 if arrival == 'rev' else .10, 0.,
                            obstacles)
        final = sweep_slack(base_at(axle, h), 0., 0., obstacles)
        fixed = min(pivot, path, creep, final)
        best = None
        for cap in TURN_CAPS:
            turn = turn_slack(axle, heading, h, obstacles, cap)
            score = min(fixed, turn)
            if best is None or score > best[0]:
                best = (score, cap, f'pivot {pivot:+.3f} path {path:+.3f} arrive {creep:+.3f} '
                               f'turn {turn:+.3f} final {final:+.3f} turn-cap {cap:.2f}')
            if score >= SLACK_OK:
                break
        return Plan(lead, arrival, axle, h, best[1], best[0], best[2])

    def plan_staging(self, start, center, h, nominal, via, failed):
        ux, uy = math.cos(h), math.sin(h)
        far = (center[0]-(nominal+.05)*ux, center[1]-(nominal+.05)*uy)
        here = arena_xy(start, (-.05, 0.))
        mid = ((here[0]+far[0])/2, (here[1]+far[1])/2)
        reach = .9+math.hypot(here[0]-far[0], here[1]-far[1])/2
        for point in via:
            reach = max(reach, .9+math.hypot(point[0]-mid[0], point[1]-mid[1]))
        obstacles = self.planning_obstacles(mid, reach)
        leads = []
        for offset in LEAD_OFFSETS:
            lead = round(nominal+offset, 3)
            if MIN_LEAD <= lead <= MAX_LEAD and lead not in leads:
                leads.append(lead)
        arrivals = ('fwd',) if via else ('rev', 'fwd')
        options = [self.stage_candidate(start, center, h, lead, arrival, via, obstacles)
                   for lead in leads for arrival in arrivals if (lead, arrival) not in failed]
        if not options:
            raise MissionStop(f'No staging candidates remain for {self.color}')

        # IMPORTANT V7 BUGFIX: Never select the "least bad" NEGATIVE clearance.
        # The actual live velocity guard still rechecks every command.
        acceptable = [o for o in options if math.isfinite(o.score) and o.score >= MIN_SAFE_SLACK]
        if not acceptable:
            best = max(options, key=lambda o: o.score)
            raise MissionStop(f'No safe staging candidate for {self.color}: '
                              f'best predicted slack {best.score:+.3f} m ({best.parts})')
        preferred = [o for o in acceptable if o.score >= SLACK_OK]
        chosen = max(preferred or acceptable, key=lambda o: o.score)
        self.announce(f'{self.color} segment {self.seg_index} staging: lead {chosen.lead:.2f}m, '
                      f'{chosen.arrival}, clearance {chosen.score:+.3f}m ({chosen.parts})')
        return chosen

    def safe_corner_escape(self, center, heading, distance=BACKOFF_M):
        """Short, guarded reverse away from a nearby wall; never suppress a hold.

        Only called when the current heading points toward the nearby north/
        south wall and a turn in place is too tight. All movement goes through
        V6.command -> existing safety supervisor/guard, at <=0.10m/s.
        """
        start = self.cycle()
        x0, y0, yaw = start
        outward = (y0 > 1.0 and math.sin(yaw) > .25) or (y0 < -1.0 and math.sin(yaw) < -.25)
        if not outward:
            raise MissionStop('Unsafe to reverse: robot not facing the nearby outer wall')
        mx, my, _ = self.map_obstacles
        mid = (x0-.5*distance*math.cos(yaw), y0-.5*distance*math.sin(yaw))
        obs = self.planning_obstacles(mid, 1.15)
        for frac in np.linspace(0., distance, 12):
            pose = (x0-frac*math.cos(yaw), y0-frac*math.sin(yaw), yaw)
            if sweep_slack(pose, -BACKOFF_SPEED, 0., obs) < MIN_SAFE_SLACK:
                raise MissionStop('No collision-checked reverse escape corridor')

        self.announce(f'{self.color} corner: reverse {distance:.2f}m before alignment '
                      f'(yaw={math.degrees(yaw):.1f}deg)')
        self.phase = 'safe corner escape'
        t0 = self.sim
        try:
            while self.sim-t0 < 6.0:
                pose = self.cycle()
                dx, dy = pose[0]-x0, pose[1]-y0
                backward = -dx*math.cos(yaw)-dy*math.sin(yaw)
                lateral = abs(-dx*math.sin(yaw)+dy*math.cos(yaw))
                if lateral > .055 or abs(wrap(pose[2]-yaw)) > .13:
                    raise MissionStop('Reverse escape drifted off its verified line')
                remaining = distance-backward
                if remaining < .015:
                    return
                speed = min(BACKOFF_SPEED, max(.04, 0.9*remaining))
                self.command(pose, -speed, 0.)
            raise MissionStop('Reverse escape timed out before safe pivot')
        finally:
            self.stop()

    def needs_corner_escape(self, p, center, heading):
        if not ((p[1] > 1.0 and math.sin(p[2]) > .25) or
                (p[1] < -1.0 and math.sin(p[2]) < -.25)):
            return False
        if abs(wrap(heading-p[2])) < .15:
            return False
        obs = self.planning_obstacles((p[0], p[1]), 1.2)
        axle = arena_xy(p, (-.05, 0.))
        slack = turn_slack(axle, p[2], heading, obs, .45)
        self.announce(f'{self.color} pre-alignment rotation slack {slack:+.3f}m')
        return slack < SLACK_OK

    # ------------------------------------------------------------------ execution
    def execute_staging(self, plan, start, via):
        tx, ty = plan.axle
        if plan.arrival == 'rev':
            # Pivot in the open space where staging began so go_to backs into the
            # point. The rear corners (0.21 m from the axle) face the corner.
            ax, ay = arena_xy(start, (-.05, 0.))
            self.stage_turn(wrap(math.atan2(ty-ay, tx-ax)+math.pi), tol=.06, cap=1.0)
        self.go_to(tx, ty, axle=True, via=via)
        self.stage_turn(plan.heading, tol=.025, cap=plan.cap)

    def retreat_to(self, rest):
        self.stop()
        # Never directly clear the supervisor/guard hold latch.
        self.go_to(rest[0], rest[1], tol=.07)

    def align_push(self, center, goal, lead, via=()):
        if self.color == 'green':
            # Green's tested V6 behavior remains precisely inherited.
            return super().align_push(center, goal, lead, via)

        h = math.atan2(goal[1]-center[1], goal[0]-center[0])
        ux, uy = math.cos(h), math.sin(h)
        nominal = ARA_LEAD if self.seg_mode == 'ara' else lead
        done_escape = False
        p = self.cycle()
        if self.needs_corner_escape(p, center, h):
            self.safe_corner_escape(center, h)
            done_escape = True

        rest = self.cycle()
        failed = set()
        aligned = False
        for attempt in range(STAGE_ATTEMPTS):
            p = self.cycle()
            use_via = via if attempt == 0 else ()
            ax, ay = arena_xy(p, (-.05, 0.))
            dx, dy = ax-center[0], ay-center[1]
            side, behind = -dx*uy+dy*ux, -dx*ux-dy*uy-.05
            plan = None
            try:
                if use_via or not (abs(side) < .025 and CONTACT+.07 < behind < .92):
                    self.phase = 'staging'
                    plan = self.plan_staging(p, center, h, nominal, use_via, failed)
                    self.execute_staging(plan, p, use_via)
                elif abs(wrap(h-p[2])) > .025:
                    # The existing pose is near the push line. Turn only if
                    # its swept clearance is independently pre-screened.
                    obs = self.planning_obstacles((p[0],p[1]), 1.2)
                    axle = arena_xy(p, (-.05, 0.))
                    if turn_slack(axle, p[2], h, obs, 1.0) < MIN_SAFE_SLACK:
                        raise MissionStop('No safe in-place turn near cube')
                    self.stage_turn(h)
            except MissionStop as exc:
                message = str(exc)
                if ('No safe staging candidate' in message or
                        'No safe in-place turn' in message) and not done_escape:
                    self.announce(f'{self.color}: {message}; trying one guarded escape')
                    self.safe_corner_escape(center, h)
                    done_escape = True
                    rest = self.cycle()
                    continue
                if not message.startswith(RECOVERABLE) or attempt == STAGE_ATTEMPTS-1:
                    raise
                if plan is not None:
                    failed.add(plan.key)
                self.announce(f'{self.color} staging held: {message}; returning to safe staging area')
                self.retreat_to(rest)
                continue

            p = self.cycle()
            dx, dy = p[0]-center[0], p[1]-center[1]
            side, behind = -dx*uy+dy*ux, -dx*ux-dy*uy
            if (abs(side) <= .050 and CONTACT+.025 < behind < 1.0 and
                    abs(wrap(h-p[2])) <= .06):
                aligned = True
                break
            self.announce(f'{self.color} alignment: side {side:+.3f}m, '
                          f'behind {behind:.3f}m, yaw {math.degrees(wrap(h-p[2])):+.1f}deg')
        if not aligned:
            raise MissionStop('Blade failed to align behind selected cube')
        self.moving_cube = True
        return self.push_line(center, h,
                              (goal[0]-CONTACT*ux, goal[1]-CONTACT*uy))


def main():
    rclpy.init()
    node = CubePusher()
    try:
        node.run()
    except MissionStop as exc:
        node.stop()
        node.announce('Mission stopped: '+str(exc))
        return 1
    except KeyboardInterrupt:
        pass
    finally:
        node.nav_active = False
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())