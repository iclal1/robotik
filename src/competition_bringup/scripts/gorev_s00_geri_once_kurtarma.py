#!/usr/bin/env python3
"""gorev_s00_geri_once_kurtarma: V16/V6 successful GREEN + measured, reverse-first cube recovery.

Root cause observed in V16: a successful RED initial push/withdrawal and three
visual-servo adjustments left the robot side=+0.074m, behind=0.604m. V16
rejected a -38.7 degree heading to the *forward* rear-axis point, although it
never checked whether turning IN PLACE farther from the cube, or backing to
an on-axis point, could be safe. It ended at 1/3 delivery, ~125 simulated s.

This version changes ONLY partial RED/BLUE recovery. It attempts a short,
checked REVERSE diagonal to a distant measured on-axis standoff, then rotates
towards the cube with the real sweep/map/LiDAR/RGB guards active. It can use
a screened forward leg or a separate Nav2 approach when reverse space is
unavailable. It never retries a known-bad original whole-arena waypoint route.

The inherited V16 push uses conservative camera evidence and bounded dead-
reckoning; the LiDAR at 0.25 m physically cannot confirm 0.18 m cube contact.
We therefore do not claim that LiDAR can 'see' or authenticate a cube. The
scene and sensor/estop/guard logic of existing versions are NOT modified.

Original teammate routes, RGB containment checks and successful GREEN method
are inherited unchanged. Needs a real Gazebo test before any 3/3 claim.
"""
import math
import rclpy

from kup_itici_t03_temel_gorev import CONTACT, MissionStop, wrap
from kup_itici_t08_kose_yerlesme import sweep_slack, turn_slack
from kup_itici_t14_arkadan_yaklasma import ROTATION_LIMIT_RAD_S
from kup_itici_t15_arka_poz_iyilestirme import alignment_ok, MAX_REFINABLE_RGB_SIGMA_M
from kup_itici_t16_surekli_itme import CubePusher as V16Pusher
from gorev_planlayici import geometry, sample_leg

# Additional clearance ABOVE the existing physical footprint, dynamic margin,
# unknown-map and all-cube obstacles. Never overrides the live command guard.
EXTRA_SAFETY_M = .012
ALIGNMENT_TRIES = 9
TOTAL_REJOIN_SIM_S = 75.0
TRANSLATION_MPS = .13
STEERING_CAP_RAD_S = .30
TURN_CAP_RAD_S = .30
MIN_PROGRESS_PER_LEG_M = .035
MAX_CUBE_SHIFT_BETWEEN_STILLS_M = .30
MAX_MISSION_SIM_S = 478.5  # competition absolute limit 480 s
BENCHMARK_SIM_S = 263.0


def axle(pose):
    return (pose[0]-.05*math.cos(pose[2]),
            pose[1]-.05*math.sin(pose[2]))


class CubePusher(V16Pusher):
    def __init__(self):
        super().__init__()
        self._iclal_start = None
        self._iclal_benchmark_logged = False
        self.get_logger().info(
            'gorev_s00_geri_once_kurtarma: original seven legs + V6 GREEN; '
            'reverse-first measured RED/BLUE rejoin, all guards enforced')

    def wait_ready(self):
        # Registration, Nav2 startup and pre-race localization are not part of
        # the timed autonomous task. No change to the inherited readiness gate.
        super().wait_ready()
        self._iclal_start = self.sim
        self.announce('IC timed task begins; 480s maximum, 263s stretch goal')

    def cycle(self):
        pose = super().cycle()
        begin = getattr(self, '_iclal_start', None)
        if begin is None:
            return pose
        elapsed = self.sim - begin
        if elapsed < -.10:
            self.stop()
            raise MissionStop('IC /clock reset during the mission')
        if elapsed >= MAX_MISSION_SIM_S:
            self.stop()
            raise MissionStop(f'IC timed task expired after {elapsed:.1f} simulated seconds')
        if elapsed >= BENCHMARK_SIM_S and not self._iclal_benchmark_logged:
            self._iclal_benchmark_logged = True
            self.announce('IC 263s benchmark passed; continue safely toward 3/3 '
                          'within the official 480s limit')
        return pose

    def _screen_leg(self, start, leg, obstacles):
        """Preflight initial pivot, the travel envelope and final pivot.

        The preflight can only VETO a manoeuvre. It never authorizes bypassing
        live scans/vision or proceeding through unresolved map cells.
        """
        pivot = turn_slack(axle(start), start[2], leg.travel_yaw,
                           obstacles, TURN_CAP_RAD_S)
        if not math.isfinite(pivot) or pivot < EXTRA_SAFETY_M:
            return None
        d = leg.length
        n = max(5, math.ceil(d/.035))
        path = math.inf
        for i in range(n+1):
            t = i/n
            x = start[0]+(leg.x-start[0])*t
            y = start[1]+(leg.y-start[1])*t
            # During a gently curved short segment heading may lag; sample
            # both the expected travel bearing and a 0.12 rad steering error.
            pose = (x, y, leg.travel_yaw)
            path = min(path, sweep_slack(pose, leg.direction*TRANSLATION_MPS,
                                         STEERING_CAP_RAD_S, obstacles),
                       sweep_slack((x,y,wrap(leg.travel_yaw+.10)),
                                   leg.direction*TRANSLATION_MPS,
                                   STEERING_CAP_RAD_S,obstacles),
                       sweep_slack((x,y,wrap(leg.travel_yaw-.10)),
                                   leg.direction*TRANSLATION_MPS,
                                   -STEERING_CAP_RAD_S,obstacles))
            if path < EXTRA_SAFETY_M:
                return None
        dest = (leg.x, leg.y, leg.travel_yaw)
        final = turn_slack(axle(dest), leg.travel_yaw, leg.facing,
                           obstacles, TURN_CAP_RAD_S)
        if not math.isfinite(final) or final < EXTRA_SAFETY_M:
            return None
        return min(path, pivot, final)

    def _choose_leg(self, cube, goal, pose):
        options = sample_leg(cube, goal, pose)
        if not options:
            return None
        scene = self._v10_scene(pose, cube)
        safe = []
        for plan in options:
            clearance = self._screen_leg(pose, plan, scene)
            if clearance is None:
                continue
            # Minimize turning and distance, while preferring more clearance.
            cost = (.85*plan.turn + .65*plan.length
                    + (.20 if plan.direction == 1 else 0.)
                    - .5*min(clearance, .10))
            safe.append((cost, -clearance, plan))
        if not safe:
            return None
        safe.sort(key=lambda p: p[:2])
        cost, inverse_clearance, plan = safe[0]
        self.announce(f'{self.color}/{self.seg_index} IC rear-leg '
                      f'{plan.mode} to ({plan.x:.3f},{plan.y:.3f}) '
                      f'lead={plan.lead:.3f}m, travel={plan.length:.3f}m '
                      f'turn={math.degrees(plan.turn):.1f}deg, '
                      f'preflight_clearance={-inverse_clearance:+.3f}m')
        return plan

    def _guarded_short_leg(self, target):
        """Differential-drive leg with bounded yaw, sim time and real guard.

        No holonomic side-slip. A backward leg has the chassis facing away
        from the movement, so the cube stays in front and further away.
        """
        initial = self.cycle()
        if target.length > .55:
            raise MissionStop('IC planned translation exceeds bounded recovery leg')
        if abs(wrap(target.travel_yaw-initial[2])) > .025:
            self.stage_turn(target.travel_yaw, tol=.025, cap=TURN_CAP_RAD_S)
        t0 = self.sim
        previous_distance = math.dist(initial[:2], (target.x,target.y))
        last_improved = self.sim
        while self.sim-t0 < 12.:
            pose = self.cycle()
            dx, dy = target.x-pose[0], target.y-pose[1]
            distance = math.hypot(dx,dy)
            if distance <= .034:
                self.stop()
                break
            travel_heading = math.atan2(target.direction*dy,
                                        target.direction*dx)
            yaw_error = wrap(travel_heading-pose[2])
            if abs(yaw_error) > .68:
                self.stop()
                raise MissionStop('IC recovery drive heading diverged; stopping')
            if distance < previous_distance-.008:
                previous_distance, last_improved = distance,self.sim
            if self.sim-last_improved > 3.0:
                self.stop()
                raise MissionStop('IC recovery leg made no forward/reverse progress')
            speed = min(TRANSLATION_MPS,.67*distance+.04)*max(.35,math.cos(yaw_error))
            omega = max(-STEERING_CAP_RAD_S,
                        min(STEERING_CAP_RAD_S, 1.7*yaw_error))
            # 'contact' intentionally omitted: selected cube protected.
            self.command(pose,target.direction*speed,omega)
        else:
            self.stop()
            raise MissionStop('IC short recovery leg exceeded 12 simulated seconds')
        self.stop()
        final = self.cycle()
        if math.dist(initial[:2],final[:2]) < MIN_PROGRESS_PER_LEG_M:
            raise MissionStop('IC recovery leg had negligible measured translation')
        return final

    def _guarded_pivot_to_push_heading(self, cube, goal):
        pose = self.cycle()
        h = math.atan2(goal[1]-cube[1],goal[0]-cube[0])
        if abs(wrap(h-pose[2])) <= .03:
            return
        scan_scene = self._v10_scene(pose,cube)
        slack = turn_slack(axle(pose),pose[2],h,scan_scene,TURN_CAP_RAD_S)
        if not math.isfinite(slack) or slack < EXTRA_SAFETY_M:
            raise MissionStop(f'IC destination heading pivot blocked, slack {slack:+.3f}m')
        self.stage_turn(h,tol=.025,cap=TURN_CAP_RAD_S)
        self.stop()

    def _local_nav_restage(self, cube, goal):
        """One bounded fallback with Nav2's original protected cube obstacles.

        Nav2 is allowed to fail, but a failure is NOT retried as the original
        corner route; a fresh stationary measurement remains mandatory.
        """
        pose = self.cycle()
        h,side,behind,_,_ = geometry(cube,goal,pose)
        scene = self._v10_scene(pose,cube)
        candidates=[]
        for lead in (.80,.88,.96,1.045):
            x=cube[0]-lead*math.cos(h)
            y=cube[1]-lead*math.sin(h)
            if not (-2.73 <= x <= 2.73 and -1.72 <= y <= 1.72):
                continue
            # A checked pose is necessary; Nav2 additionally plans the path.
            if sweep_slack((x,y,h),0.,TURN_CAP_RAD_S,scene) < .028:
                continue
            candidates.append((abs(lead-behind),x,y,h))
        if not candidates:
            raise MissionStop('IC no camera-visible Nav2 fallback standoff')
        _,x,y,h=min(candidates)
        self.announce(f'{self.color}/{self.seg_index} IC local Nav2 fallback '
                      f'({x:.3f},{y:.3f}), not original arena-wide route')
        self.nav2_go([(x,y,h)])
        self.stop()

    def _v14_guarded_rejoin(self, center, goal):
        """V16 partial-push recovery replacement, NEVER called for GREEN.

        Invariants: stationary RGB must authenticate the selected cube after
        each adjustment, cube remains a protected obstacle during all moves,
        every twist passes command(), no positive result without new RGB.
        """
        if self.color == 'green':
            return super()._v14_guarded_rejoin(center,goal)
        self.moving_cube = False
        self.stop()
        deadline = self.sim+TOTAL_REJOIN_SIM_S
        last_center = center
        nav_fallback_used = False
        repeated_pose = 0
        previous = None
        for attempt in range(ALIGNMENT_TRIES):
            if self.sim >= deadline:
                raise MissionStop(f'{self.color} IC measured rejoin time budget exhausted')
            measured,sigma = self._v15_stationary_recheck(last_center)
            if (not math.isfinite(sigma) or sigma > MAX_REFINABLE_RGB_SIGMA_M
                    or math.dist(measured,last_center) > MAX_CUBE_SHIFT_BETWEEN_STILLS_M):
                raise MissionStop(f'{self.color} IC ambiguous/stale stationary cube position')
            self.centers[self.color]=measured
            pose=self.cycle()
            h,side,behind,blade,yaw=geometry(measured,goal,pose)
            self.announce(f'{self.color}/{self.seg_index} IC rear measurement '
                          f'{attempt+1}/{ALIGNMENT_TRIES}: side={side:+.3f} '
                          f'behind={behind:.3f} blade={blade:+.3f} '
                          f'yaw={math.degrees(yaw):+.1f}deg sigma={sigma:.3f}m')
            if alignment_ok(side,behind,blade,yaw):
                self.moving_cube=True
                self.announce(f'{self.color}/{self.seg_index} IC rear position '
                              'confirmed; guarded push continuation')
                return self.push_line(measured,h,
                                      (goal[0]-CONTACT*math.cos(h),
                                       goal[1]-CONTACT*math.sin(h)))
            # Bounded reverse withdrawal if the newly observed cube remains
            # close enough to intersect the swept blade during a turning pivot.
            if behind < .56 or abs(side) > .35 or abs(yaw) > .45:
                if behind < .17 or abs(side) > .45:
                    raise MissionStop('IC recovery geometry invalid: cannot safely back out')
                back=min(.22,max(.10,.70-max(behind,0.)))
                self.announce(f'{self.color} IC straight back-out {back:.2f}m '
                              'before changing heading')
                self.back_off(back)
                self.stop()
                last_center=measured
                continue
            if previous is not None and math.dist(previous[:2],pose[:2]) < .025:
                repeated_pose+=1
            else:
                repeated_pose=0
            previous=pose
            if repeated_pose >= 2:
                raise MissionStop('IC measured rejoin not moving; no infinite recovery loop')
            leg=self._choose_leg(measured,goal,pose)
            if leg is not None:
                self._guarded_short_leg(leg)
                self._guarded_pivot_to_push_heading(measured,goal)
            elif not nav_fallback_used:
                nav_fallback_used=True
                self._local_nav_restage(measured,goal)
            else:
                raise MissionStop('IC no checked rejoin path after local Nav2 fallback')
            last_center=measured
        raise MissionStop('IC bounded rear recovery exhausted without camera-aligned push')


def main():
    rclpy.init()
    node=CubePusher()
    try:
        node.run()
    except MissionStop as exc:
        node.stop()
        node.announce('Mission stopped: '+str(exc))
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.nav_active=False
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__=='__main__':
    raise SystemExit(main())
