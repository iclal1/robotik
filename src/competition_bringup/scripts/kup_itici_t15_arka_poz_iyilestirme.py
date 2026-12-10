#!/usr/bin/env python3
"""V15: retain V12/V13 GREEN and first RED push, refine the displaced cube's rear pose.

Observed V14: first RED push and a guarded reverse completed; the robot then
reached a 0.94 m nominal rear waypoint. A *new* stationary RGB measurement
showed side=-0.100 m, blade=+0.045 m, behind=0.900 m, yaw=-3.5 deg,
sigma=0.066 m. V14 aborted immediately even though the cube was far enough
away to try a guarded, measured, shallow forward-diagonal correction.

This only changes the RED/BLUE in-segment rejoin after a partial first push.
It does NOT loosen the V4/V6 live obstacle sweep, emergency stop, RGB identity,
delivery verification, route corridor, or official velocity limits. No test in
Gazebo has yet proved delivery; never deploy on hardware.
"""
import math

import rclpy

from kup_itici_t03_temel_gorev import CONTACT, MissionStop, wrap
from kup_itici_t08_kose_yerlesme import sweep_slack, turn_slack
from kup_itici_t10_kose_ilk_temas import RGB_MAX_SIGMA, MAX_MEASURED_SHIFT, push_geometry
from kup_itici_t14_arkadan_yaklasma import (
    CubePusher as V14Pusher,
    ROTATION_LIMIT_RAD_S,
    BACK_AWAY_DISTANCE_M,
    MIN_REAR_STATIC_EXTRA_CLEARANCE_M,
    rear_pose,
)

MAX_REAR_REFINEMENTS = 3
# At a roughly 0.9 m standoff, the first candidate moves ~0.16 m forward and
# corrects lateral error simultaneously. A pure lateral drive is not possible
# with our differential-drive controller; it can stall at |bearing| > 0.95 rad.
FORWARD_STANDOFF_STEPS_M = (0.16, 0.20, 0.12, 0.24)
MIN_REAR_DISTANCE_M = 0.70
MAX_REAR_DISTANCE_M = 1.10
MAX_REFINABLE_SIDE_M = 0.22
MAX_REFINABLE_YAW_RAD = 0.19
MAX_REFINABLE_RGB_SIGMA_M = RGB_MAX_SIGMA
# V14 tolerated +/-0.049 m side. Allow *no wider* acceptance: refine instead.
MAX_SIDE_M = 0.049
MAX_BLADE_M = 0.050
MAX_YAW_RAD = 0.075
MIN_PLAN_SLACK_M = MIN_REAR_STATIC_EXTRA_CLEARANCE_M


def alignment_ok(side, behind, blade, yaw):
    return (abs(side) <= MAX_SIDE_M and abs(blade) <= MAX_BLADE_M
            and CONTACT + 0.045 < behind <= 1.06 and abs(yaw) <= MAX_YAW_RAD)


def candidate_rear_targets(cube, goal, base):
    """Pure geometry. Favor diagonal *forward* re-centering from rear standoff.

    The current pose is expressed in the arena frame. A reverse maneuver
    near the west/north wall is not assumed safe just because the target exists.
    """
    h, side, behind, blade, yaw = push_geometry(cube, goal, base)
    if not (MIN_REAR_DISTANCE_M <= behind <= MAX_REAR_DISTANCE_M
            and abs(side) <= MAX_REFINABLE_SIDE_M
            and abs(yaw) <= MAX_REFINABLE_YAW_RAD):
        return []
    options = []
    for step in FORWARD_STANDOFF_STEPS_M:
        lead = behind - step
        if lead < MIN_REAR_DISTANCE_M:
            continue
        wp = rear_pose(cube, goal, lead)
        travel_dx, travel_dy = wp[0]-base[0], wp[1]-base[1]
        dist = math.hypot(travel_dx, travel_dy)
        if dist < .06 or dist > .34:
            continue
        bearing = math.atan2(travel_dy, travel_dx)
        error = abs(wrap(bearing-base[2]))
        # The V4 go_to drive law zeros forward speed for |error|>=0.95 rad.
        # Require margin. All these candidates should be forward motion.
        if error >= .78 or math.cos(wrap(bearing-base[2])) <= 0.:
            continue
        if not (-2.18 <= wp[0] <= 3.38 and -1.78 <= wp[1] <= 1.78):
            continue
        options.append((wp, error, dist))
    return options


class CubePusher(V14Pusher):
    def __init__(self):
        super().__init__()
        self.get_logger().info(
            'V15: GREEN unchanged; RED/BLUE measured rear-offset refinement '
            'after partial push (live LiDAR/RGB/map safety unchanged)')

    def _v15_choose_correction(self, pose, measured, goal):
        """Prescreen small diagonal legs and the final in-place heading change.

        The prescreen can veto a path but NEVER grant permission to ignore the
        command()-level LiDAR/map/cube obstacle checks. Check the same live
        obstacle snapshot as V14. The target is never within 70 cm of the cube.
        """
        candidates = candidate_rear_targets(measured, goal, pose)
        if not candidates:
            raise MissionStop(
                f'{self.color} V15 cannot compute a forward-diagonal rear '
                'correction within geometric and arena limits')
        obstacles = self._v10_scene(pose, measured)
        scores = []
        for wp, bearing_error, distance in candidates:
            h = wp[2]
            n = max(5, math.ceil(distance/.03))
            path_slack = math.inf
            # The short-drive go_to controller gradually steers toward the leg;
            # sample start/end headings and the approximate steering envelope.
            travel_heading = math.atan2(wp[1]-pose[1], wp[0]-pose[0])
            rotation = wrap(travel_heading-pose[2])
            for i in range(n+1):
                t = i/n
                xx = pose[0]+t*(wp[0]-pose[0])
                yy = pose[1]+t*(wp[1]-pose[1])
                angle = wrap(pose[2]+t*rotation)
                # Approximate a guarded short motion, including steering yaw.
                path_slack = min(path_slack,
                                 sweep_slack((xx, yy, angle), .15,
                                             math.copysign(.5, rotation) if abs(rotation) > .05 else 0.,
                                             obstacles))
            axle = (wp[0]-.05*math.cos(travel_heading),
                    wp[1]-.05*math.sin(travel_heading))
            pivot_slack = turn_slack(axle, travel_heading, h,
                                    obstacles, ROTATION_LIMIT_RAD_S)
            final_slack = sweep_slack(wp, 0., 0., obstacles)
            clearance = min(path_slack, pivot_slack, final_slack)
            if not math.isfinite(clearance) or clearance < MIN_PLAN_SLACK_M:
                continue
            # Among safe routes, favor ~16 cm of forward motion and a shallow
            # correction rather than a dangerously tight sideways pivot.
            preference = (-abs((pose[0]-wp[0])**2+(pose[1]-wp[1])**2-.032)
                          - .05*bearing_error + .25*min(.05, clearance))
            scores.append((preference, wp, clearance, bearing_error))
        if not scores:
            raise MissionStop(f'{self.color} V15 no collision-prescreened '
                              'diagonal correction available; retaining safety stop')
        _, wp, clearance, error = max(scores, key=lambda item:item[0])
        self.announce(f'{self.color}/{self.seg_index} V15 small rear correction '
                      f'target=({wp[0]:.3f},{wp[1]:.3f}), '
                      f'clearance=+{clearance:.3f}m, bearing={math.degrees(error):.1f}deg')
        return wp

    def _v15_stationary_recheck(self, expected):
        measured, sigma = self._v10_stationary_rgb(expected)
        if (not math.isfinite(sigma) or sigma > MAX_REFINABLE_RGB_SIGMA_M
                or not all(math.isfinite(value) for value in measured)
                or math.dist(measured, expected) > MAX_MEASURED_SHIFT):
            raise MissionStop(f'{self.color} V15 stationary cube location '
                              f'unreliable/changed after correction (sigma {sigma:.3f}m)')
        return measured, sigma

    def _v14_guarded_rejoin(self, center, goal):
        """V14's successful rear-first escape, then bounded RGB re-centering.

        The first GREEN delivery and initial RED/BLUE pushing never enter here.
        """
        self.moving_cube = False
        self.stop()
        p = self.cycle()
        h, side, behind, blade, yaw = push_geometry(center, goal, p)
        self.announce(f'{self.color}/{self.seg_index} V15 rear-first recovery: '
                      f'side={side:+.3f}m behind={behind:.3f}m yaw={math.degrees(yaw):+.1f}deg')
        # Preserve the previously successful V14 first straight withdrawal.
        if (math.dist(p[:2], center) < 1.02 and
                (abs(side) > .045 or abs(blade) > .065 or abs(yaw) > .09)):
            self.phase = 'V15 guarded reverse clearance'
            self.back_off(BACK_AWAY_DISTANCE_M)
            self.stop()
            p = self.cycle()

        obstacles = self._v10_scene(p, center)
        pivot = (p[0]-.05*math.cos(p[2]), p[1]-.05*math.sin(p[2]))
        slack = turn_slack(pivot, p[2], h, obstacles, ROTATION_LIMIT_RAD_S)
        if not math.isfinite(slack) or slack < MIN_PLAN_SLACK_M:
            raise MissionStop(f'{self.color} V15 rear turn prescreen blocked '
                              f'(clearance {slack:+.3f}m)')
        if abs(wrap(h-p[2])) > .035:
            self.stage_turn(h, tol=.03, cap=ROTATION_LIMIT_RAD_S)
        self.stop()

        # V14's large, guarded restaging step worked in the latest trial.
        p = self.cycle()
        wp = self._v14_pick_restaging(p, center, goal)
        self.announce(f'{self.color} V15 initial guarded rear staging '
                      f'({wp[0]:.3f},{wp[1]:.3f}), lead={math.dist(wp[:2],center):.2f}m')
        if math.dist(p[:2], wp[:2]) > .035:
            self.go_to(wp[0], wp[1], tol=.032)
        self.stop()
        p = self.cycle()
        if abs(wrap(wp[2]-p[2])) > .03:
            self.stage_turn(wp[2], tol=.025, cap=ROTATION_LIMIT_RAD_S)
        self.stop()

        # Crucial V15 change: avoid V14's immediate abort when RGB updates the
        # cube's center by ~10 cm after the first rear waypoint.
        measured, sigma = self._v15_stationary_recheck(center)
        # The live guard must track the most recently verified physical cube
        # location, not the stale pre-push coordinate. The cube remains a
        # collision obstacle because moving_cube stays False until push starts.
        self.centers[self.color] = measured
        for attempt in range(MAX_REAR_REFINEMENTS+1):
            p = self.cycle()
            h, side, behind, blade, yaw = push_geometry(measured, goal, p)
            self.announce(f'{self.color}/{self.seg_index} V15 rear alignment '
                          f'{attempt}/{MAX_REAR_REFINEMENTS}: '
                          f'side={side:+.3f}m blade={blade:+.3f}m '
                          f'behind={behind:.3f}m yaw={math.degrees(yaw):+.1f}deg '
                          f'RGB_sigma={sigma:.3f}m')
            if alignment_ok(side, behind, blade, yaw):
                self.centers[self.color] = measured
                self.moving_cube = True
                return self.push_line(measured, h,
                                      (goal[0]-CONTACT*math.cos(h),
                                       goal[1]-CONTACT*math.sin(h)))
            if attempt >= MAX_REAR_REFINEMENTS:
                break
            if (not (MIN_REAR_DISTANCE_M <= behind <= MAX_REAR_DISTANCE_M)
                    or abs(side) > MAX_REFINABLE_SIDE_M
                    or abs(yaw) > MAX_REFINABLE_YAW_RAD):
                raise MissionStop(f'{self.color} V15 rear geometry unsafe to '
                                  'refine; no blind motion allowed')
            wp = self._v15_choose_correction(p, measured, goal)
            self.phase = 'V15 rear lateral correction'
            self.go_to(wp[0], wp[1], tol=.025)
            self.stop()
            p = self.cycle()
            # The robot arrives facing the short diagonal travel leg. Perform
            # an independently prescreened small turn to the pushing heading.
            current_h = math.atan2(goal[1]-measured[1], goal[0]-measured[0])
            if abs(wrap(current_h-p[2])) > .035:
                obstacles = self._v10_scene(p, measured)
                axle = (p[0]-.05*math.cos(p[2]), p[1]-.05*math.sin(p[2]))
                turn_clearance = turn_slack(axle, p[2], current_h,
                                            obstacles, ROTATION_LIMIT_RAD_S)
                if not math.isfinite(turn_clearance) or turn_clearance < MIN_PLAN_SLACK_M:
                    raise MissionStop(f'{self.color} V15 rear correction turn '
                                      f'not clear ({turn_clearance:+.3f}m)')
                self.stage_turn(current_h, tol=.025, cap=ROTATION_LIMIT_RAD_S)
            self.stop()
            measured, sigma = self._v15_stationary_recheck(measured)
            self.centers[self.color] = measured

        raise MissionStop(f'{self.color} V15 repeated fresh-camera rear '
                          'alignment did not converge; refusing unsafe push')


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
