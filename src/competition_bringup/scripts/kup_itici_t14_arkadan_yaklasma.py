#!/usr/bin/env python3
"""V14: preserve V13/V12 GREEN; rear-first continuation for displaced RED/BLUE.

Observed V13 failure: after an independently RGB-measured partial RED push,
robot started at an off-axis pose (side +0.119 m; blade -0.220 m; 0.86 m
behind). V13's fallback entered V10's short diagonal *forward* staging
maneuver; the live guard correctly stopped a RED cube beside the blade at
base (0.50,0.20). Repeating this trajectory cannot safely recover.

Only RED/BLUE *later attempts* are changed: take a guarded straight reverse
when the relocated cube is close, turn slowly while farther away, approach a
measured on-axis standoff from the rear with the existing collision-checked
go_to controller, confirm a new RGB center while stationary, and then push.
Never return to the starting arena-wide route. Never ignore a cube/scan/map
collision, fake contact or accept an unconfirmed endpoint.

NOT verified in Gazebo. Competition performance and deliveries are unknown.
"""
import math

import rclpy
from kup_itici_t03_temel_gorev import CONTACT, MissionStop, wrap
from kup_itici_t08_kose_yerlesme import sweep_slack, turn_slack, base_at
from kup_itici_t10_kose_ilk_temas import RGB_MAX_SIGMA, MAX_MEASURED_SHIFT, push_geometry
from kup_itici_t13_olculen_kupe_devam import CubePusher as V13Pusher


REAR_APPROACH_LEADS_M = (0.82, 0.88, 0.94, 1.00)
MIN_REAR_STATIC_EXTRA_CLEARANCE_M = 0.012
ROTATION_LIMIT_RAD_S = 0.28
BACK_AWAY_DISTANCE_M = 0.17


def rear_pose(cube, goal, lead):
    h = math.atan2(goal[1]-cube[1], goal[0]-cube[0])
    return cube[0]-lead*math.cos(h), cube[1]-lead*math.sin(h), h


class CubePusher(V13Pusher):
    def __init__(self):
        super().__init__()
        self.get_logger().info('V14: V12/V13 GREEN unchanged; RED/BLUE rear-first '
                               'measured-cube rejoin; real guards unchanged')

    def _v14_pick_restaging(self, pose, center, goal):
        """Prescreen standoff itself AND the last (near-straight) approach.

        Prescreen does not authorize motion; V4's live guard remains the sole
        authority for every velocity request. Prefer clearance over shortness.
        """
        obstacles = self._v10_scene(pose, center)
        candidates = []
        for lead in REAR_APPROACH_LEADS_M:
            wp = rear_pose(center, goal, lead)
            x, y, h = wp
            # No rejoin target may move us back closer to the displaced cube.
            # V13 failed because its close-in diagonal staging did exactly that.
            if lead + .01 < math.dist(pose[:2], center):
                continue
            # Same conservative arena centre limits as V13.
            if not (-2.18 <= x <= 3.38 and -1.78 <= y <= 1.78):
                continue
            # At a true rear standoff the robot must have room to straighten.
            final = sweep_slack(wp, 0., ROTATION_LIMIT_RAD_S, obstacles)
            steps = max(4, int(math.dist(pose[:2], wp[:2])/.06))
            line = math.inf
            for i in range(steps+1):
                fraction = i/steps
                xx = pose[0]+(x-pose[0])*fraction
                yy = pose[1]+(y-pose[1])*fraction
                # During the precision move the actual controller may steer;
                # evaluate both the current and goal yaw without excluding
                # any candidate that would need a real-time safety check.
                a = wrap(h-pose[2])
                sample_h = wrap(pose[2]+fraction*a)
                line = min(line, sweep_slack((xx, yy, sample_h), -.08, .10,
                                             obstacles))
            score = min(final, line)
            if math.isfinite(score) and score >= MIN_REAR_STATIC_EXTRA_CLEARANCE_M:
                candidates.append((score, -math.dist(pose[:2], wp[:2]), wp))
        if not candidates:
            raise MissionStop(
                f'{self.color}/{self.seg_index} V14 no guarded rear standoff '
                'for moved cube; refusing diagonal approach')
        return max(candidates)[2]

    def _v14_guarded_rejoin(self, center, goal):
        """Restage from BEHIND the now-moved cube, not diagonally toward it."""
        self.moving_cube = False
        self.stop()
        p = self.cycle()
        h, side, behind, blade, yaw = push_geometry(center, goal, p)
        self.announce(
            f'{self.color}/{self.seg_index} V14 rear-first recovery: '
            f'side={side:+.3f}m blade={blade:+.3f}m behind={behind:.3f}m '
            f'yaw={math.degrees(yaw):+.1f}deg')

        # Cube must have been newly RGB-measured by V13's post-push acquire.
        # First get it farther from the chassis while preserving direction;
        # in V13 the robot at .86m behind was still too close for a diagonal
        # attempt into the side of the moving RED cube.
        if (math.dist(p[:2], center) < 1.02 and
                (abs(side) > .045 or abs(blade) > .065 or abs(yaw) > .09)):
            self.phase = 'V14 guarded reverse clearance'
            self.announce(f'{self.color} V14 backing {BACK_AWAY_DISTANCE_M:.2f}m '
                          'STRAIGHT before any restaging turn')
            self.back_off(BACK_AWAY_DISTANCE_M)
            self.stop()
            p = self.cycle()

        # Unlike the V10 forward corner move, yaw changes here take place
        # with the load BEHIND and separated. Check the swept axle/face, too.
        obstacles = self._v10_scene(p, center)
        pivot = (p[0]-.05*math.cos(p[2]), p[1]-.05*math.sin(p[2]))
        slack = turn_slack(pivot, p[2], h, obstacles, ROTATION_LIMIT_RAD_S)
        if not math.isfinite(slack) or slack < MIN_REAR_STATIC_EXTRA_CLEARANCE_M:
            raise MissionStop(
                f'{self.color} V14 rear turn prescreen failed: '
                f'extra clearance {slack:+.3f}m')
        if abs(wrap(h-p[2])) > .035:
            self.stage_turn(h, tol=.03, cap=ROTATION_LIMIT_RAD_S)
        self.stop()

        # A geometry-prescreened rear pose, no V10 close-forward diagonal
        # staging and no Nav2 re-run through the old RED corner waypoints.
        p = self.cycle()
        wp = self._v14_pick_restaging(p, center, goal)
        self.announce(f'{self.color} V14 guarded rear staging '
                      f'({wp[0]:.3f},{wp[1]:.3f}), lead '
                      f'{math.dist(wp[:2], center):.2f}m')
        if math.dist(p[:2], wp[:2]) > .035:
            self.go_to(wp[0], wp[1], tol=.032)
        self.stop()
        p = self.cycle()
        if abs(wrap(wp[2]-p[2])) > .03:
            self.stage_turn(wp[2], tol=.025, cap=ROTATION_LIMIT_RAD_S)
        self.stop()

        # The actual cube location after reorientation MUST come from fresh,
        # independent stationary RGB evidence. No pose-only delivery claims.
        measured, sigma = self._v10_stationary_rgb(center)
        if (sigma > RGB_MAX_SIGMA or
                math.dist(measured, center) > MAX_MEASURED_SHIFT):
            raise MissionStop(f'{self.color} V14 RGB observation changed/uncertain '
                              f'after rear staging (sigma {sigma:.3f}m)')
        p = self.cycle()
        h, side, behind, blade, yaw = push_geometry(measured, goal, p)
        self.announce(f'{self.color} V14 post-stage RGB alignment: '
                      f'side={side:+.3f} blade={blade:+.3f}m '
                      f'behind={behind:.3f}m yaw={math.degrees(yaw):+.1f}deg '
                      f'sigma={sigma:.3f}m')
        if not (abs(side) <= .049 and abs(blade) <= .050
                and CONTACT+.045 < behind <= 1.06
                and abs(yaw) <= .075):
            raise MissionStop(f'{self.color} V14 rear pose remains off-axis; '
                              'not attempting unsafe close-in lateral correction')
        self.centers[self.color] = measured
        self.moving_cube = True
        return self.push_line(measured, h,
                              (goal[0]-CONTACT*math.cos(h),
                               goal[1]-CONTACT*math.sin(h)))

    def align_push(self, center, goal, lead, via=()):
        # The *first* GREEN, RED and BLUE pushes remain exactly V13/V12.
        # Only a partial RED/BLUE push that V13 has already RGB-observed
        # enters the new behind-the-cube correction.
        if (self.color == 'green' or not self._v13_segment_active
                or self._v13_attempt == 0):
            return super().align_push(center, goal, lead, via)
        return self._v14_guarded_rejoin(center, goal)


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
