#!/usr/bin/env python3
"""kup_itici_t10: V6 GREEN intact; revised corner-cube first-contact alignment.

Observed V9 failure: GREEN completed, RED Nav2 completed, then repeated staging
turns at y=1.57..1.63 were vetoed by real LiDAR at (0.21, 0.17).

For RED/BLUE *segment 1* only: stage the robot *on the measured cube's push
line* at a shorter, geometrically checked standoff.  Move there with V4's
existing guarded short travel, perform ONE limited-rate final heading change,
and require new independent RGB measurements of the cube before authorising
contact.  Do not use V8's repeated reverse/forward turn candidate loop for this
specific problematic corner.  Every command still goes through V4's unmodified
swept-footprint safety check and cmd_vel_guard.  If no safe maneuver exists,
stop; there is no obstacle suppression or fake delivery success.

V9's bounded recovery from a *partially performed push* is retained, along with
V6's successfully tested GREEN alignment and transit.  This version needs the
existing V9/V8/V6/V3 files; it was NOT verified in Gazebo.
"""
import math

import numpy as np
import rclpy
from rclpy.time import Time

from kup_itici_t03_temel_gorev import (
    CONTACT, CUBE_RADIUS, FRONT, ROUTES, MissionStop, ContactLost, arena_xy, wrap,
)
from kup_itici_t08_kose_yerlesme import sweep_slack, turn_slack, base_at
from kup_itici_t09_yarim_itmeye_devam import CubePusher as V9Pusher

# 42-47 cm behind the cube center keeps the blade ~9-14 cm away at staging.
# Smaller standoff reduces how far behind the target the robot must pivot;
# this is critical next to the upper/lower side walls.
LEADS = (0.465, 0.450, 0.435, 0.480, 0.495)
MIN_CLEARANCE = 0.020      # beyond the modeled lidar/map swept margin (meters)
ROTATION_CAP = 0.30       # <= instructor's 1.5 rad/s
RGB_MAX_SIGMA = 0.11      # stationary pixel/range estimate uncertainty (meters)
MAX_MEASURED_SHIFT = 0.13
MAX_YAW_CORRECTION = 0.14
MAX_ALIGNMENT_SIDE = 0.038
MAX_BLADE_SIDE = 0.044
MAX_FINAL_YAW = 0.06


def push_geometry(cube, goal, base):
    """Return true perpendicular and longitudinal alignment to measured cube."""
    h = math.atan2(goal[1]-cube[1], goal[0]-cube[0])
    ux, uy = math.cos(h), math.sin(h)
    dx, dy = base[0]-cube[0], base[1]-cube[1]
    side = -dx*uy+dy*ux
    behind = -dx*ux-dy*uy
    blade_lateral = -math.sin(base[2])*(cube[0]-base[0]) + math.cos(base[2])*(cube[1]-base[1])
    return h, side, behind, blade_lateral, wrap(h-base[2])


def stand_off_point(cube, goal, lead):
    h = math.atan2(goal[1]-cube[1], goal[0]-cube[0])
    return (cube[0]-lead*math.cos(h), cube[1]-lead*math.sin(h))


class CubePusher(V9Pusher):
    def __init__(self):
        super().__init__()
        self.get_logger().info('kup_itici_t10: V6 GREEN unchanged; direct guarded RED/BLUE staging')

    def _v10_scene(self, current, center):
        """Build a conservative world-frame obstacle snapshot from map + real LiDAR.

        This precheck is NOT the actual collision authority; V4.blocking_obstacle
        still rechecks live scan/camera/motion on each velocity request.
        """
        mid = ((current[0]+center[0])*0.5, (current[1]+center[1])*0.5)
        reach = max(1.3, math.dist(current[:2], center) + .65)
        ox, oy, radii = self.planning_obstacles(mid, reach)
        measured = self.scan
        if measured is None:
            raise MissionStop('V10 cannot stage without a recent LiDAR scan')
        at, sx, sy = measured
        if not 0. <= self.sim-at <= .25:
            raise MissionStop('V10 cannot stage with stale LiDAR')
        lidar_pose = self.pose(Time(nanoseconds=round(at*1e9)))
        if lidar_pose is None:
            raise MissionStop('V10 missing timestamped LiDAR pose')
        c, s = math.cos(lidar_pose[2]), math.sin(lidar_pose[2])
        xs = lidar_pose[0]+c*sx-s*sy
        ys = lidar_pose[1]+s*sx+c*sy
        near = ((np.abs(xs-mid[0]) < reach) & (np.abs(ys-mid[1]) < reach))
        return (np.r_[ox,xs[near]], np.r_[oy,ys[near]],
                np.r_[radii,np.zeros(int(np.count_nonzero(near)))])

    def _v10_choose(self, pose, cube, goal):
        """Select a single precontact pose where the entire final turn is clear.

        Unlike V8's generic stage planner, the commanded move finishes directly
        at a *base* point on the cube's push centerline.  The final move needs
        no axle/pose coordinate conversion and no additional restaging turn.
        """
        h = math.atan2(goal[1]-cube[1], goal[0]-cube[0])
        obstacles = self._v10_scene(pose, cube)
        options = []
        for lead in LEADS:
            target = stand_off_point(cube, goal, lead)
            bearing = math.atan2(target[1]-pose[1], target[0]-pose[0])
            d = math.dist(pose[:2], target)
            # go_to may take a reverse approach if the target is behind.
            travel_dir = (1. if math.cos(wrap(bearing-pose[2])) >= 0. else -1.)
            arrival_yaw = bearing if travel_dir > 0 else wrap(bearing+math.pi)
            # Leave room for the actual short move, the change of heading,
            # and the selected cube's physical+uncertainty radius.
            final_pose = (target[0], target[1], h)
            approach_pose = (target[0], target[1], arrival_yaw)
            final = sweep_slack(final_pose, 0., 0., obstacles)
            turn = turn_slack((target[0]-.05*math.cos(arrival_yaw),
                              target[1]-.05*math.sin(arrival_yaw)),
                             arrival_yaw, h, obstacles, ROTATION_CAP)
            # Turn computation above uses the true axle at the moment of turn;
            # when turning, the axle stays fixed and the base traces its arc.
            # Do not evaluate off the wrong (fixed-base) pivot!
            path = math.inf
            n = max(4, int(d/.055))
            for i in range(1,n+1):
                x = pose[0]+(target[0]-pose[0])*i/n
                y = pose[1]+(target[1]-pose[1])*i/n
                path = min(path, sweep_slack((x,y,arrival_yaw), .07*travel_dir,0., obstacles))
            # At the starting point go_to steers gradually, not instantly to
            # arrival_yaw: only use path preview as a conservative heuristic.
            score = min(final, turn, path)
            options.append((score, lead, target, final, turn, path))
        good = [o for o in options if all(math.isfinite(z) for z in (o[0],o[3],o[4],o[5]))
                and o[0] >= MIN_CLEARANCE]
        if not good:
            best = max(options, key=lambda o:o[0])
            raise MissionStop(f'No safe corner staging for {self.color}: '
                              f'best predicted clearance {best[0]:+.3f}m')
        # Favor the shortest reverse distance (less close to outer side wall).
        # A tiny advantage in clearance should not force a large unnecessary
        # motion or place the axle against the outer side wall.
        good.sort(key=lambda o:(o[1], -min(o[0], .06)))
        choice = good[0]
        self.announce(f'{self.color} V10 corner staging: lead={choice[1]:.3f}m, '
                      f'predicted slack={choice[0]:+.3f}m, '
                      f'turn={choice[4]:+.3f}m, path={choice[5]:+.3f}m')
        return choice[2], h

    def _v10_stationary_rgb(self, expected):
        """Check independent images at rest; don't reuse the pre-navigation frame."""
        self.stop()
        self.phase = 'RGB verification'
        self.band_enabled = True
        try:
            return self.stationary_measurement(expected, 2.0)
        except ContactLost as exc:
            raise MissionStop(f'{self.color} V10 fresh RGB position unavailable: {exc}') from exc
        finally:
            self.band_enabled = False
            self.band = None

    def align_push(self, center, goal, lead, via=()):
        if self.color == 'green' or self.seg_index != 1:
            # GREEN is exactly the proven V6 controller.  Other intermediate
            # segments retain the V8+V9 code until their own trial evidence.
            return super().align_push(center, goal, lead, via)
        if self.color not in ('red','blue') or self.seg_mode != 'ara':
            return super().align_push(center, goal, lead, via)
        self.phase = 'corner alignment'
        p = self.cycle()
        h, side, behind, blade, yaw_error = push_geometry(center, goal, p)
        # If an interrupted partial push is already aligned, avoid a new turn.
        if not (abs(side) <= .025 and CONTACT+.07 < behind < .63
                and abs(yaw_error) <= .04 and abs(blade) <= .04):
            target, h = self._v10_choose(p, center, goal)
            self.go_to(*target, tol=.022)
            # Before the turn, the physical blade and selected cube are still
            # obstacles.  The live V4 guard stops a genuinely unsafe rotation.
            self.stage_turn(h, tol=.025, cap=ROTATION_CAP)
        self.stop()
        measured, sigma = self._v10_stationary_rgb(center)
        if sigma > RGB_MAX_SIGMA or math.dist(measured, center) > MAX_MEASURED_SHIFT:
            raise MissionStop(f'{self.color} V10 fresh RGB inconsistent with cube pose: '
                              f'sigma={sigma:.3f}m, displacement={math.dist(measured,center):.3f}m')
        p = self.cycle()
        h, side, behind, blade, yaw_error = push_geometry(measured, goal, p)
        self.announce(f'{self.color} V10 pre-push check: side={side:+.3f}m, '
                      f'blade={blade:+.3f}m, behind={behind:.3f}m, '
                      f'yaw={math.degrees(yaw_error):+.2f}deg, RGB_sigma={sigma:.3f}m')
        if not (abs(side) <= MAX_ALIGNMENT_SIDE and abs(blade) <= MAX_BLADE_SIDE
                and CONTACT+.035 < behind < .62 and abs(yaw_error) <= MAX_FINAL_YAW):
            raise MissionStop(f'{self.color} V10 cube not centered at pre-contact; '
                              'motion stopped before touching cube')
        # Camera verified a fresh cube center at a guard-cleared pose.  Continue
        # with the V4/V6 controlled push controller, not a forced blind motion.
        self.centers[self.color] = measured
        self.moving_cube = True
        return self.push_line(measured, h,
                              (goal[0]-CONTACT*math.cos(h),
                               goal[1]-CONTACT*math.sin(h)))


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
