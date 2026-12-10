#!/usr/bin/env python3
"""V16: preserve V15/V6 GREEN and routes; change RED/BLUE push continuity.

The teammate's snapshot (iclal1/robotik commit e2e91ac) uses a continuous
odometry cross-track push; it does NOT stop on close-range camera occlusion.
The guarded V3-V15 chain added a camera-contact stop, repeatedly cutting the
first RED push after ~0.7 m. Unlike the unguarded reference, V16 requires
fresh sight or bounded camera-plus-LiDAR evidence; it never bypasses command(),
map/LiDAR sweeps, RGB cube identity, stop, or final delivery containment.

During a loaded push, V16 adds a small measured lateral correction to the
teammate's cross-track/yaw steering so the cube is less likely to slide off
the blade. It also replaces V15's repeated exact waypoint corrections after
partial contact with guarded 0.1-m camera-servo steps from a distant rear pose.
The working GREEN pipeline, the return path to RED, initial RED staging and
original seven push legs are all inherited unchanged.

Untested in Gazebo: never assume 3/3 delivery or <263 seconds without trial.
"""
import math

import rclpy

from kup_itici_t03_temel_gorev import (
    CONTACT, ContactLost, MissionStop, ROUTES, arena_xy, clip, wrap,
)
from kup_itici_t08_kose_yerlesme import sweep_slack, turn_slack
from kup_itici_t10_kose_ilk_temas import push_geometry
from kup_itici_t14_arkadan_yaklasma import (
    BACK_AWAY_DISTANCE_M, ROTATION_LIMIT_RAD_S,
    MIN_REAR_STATIC_EXTRA_CLEARANCE_M,
)
from kup_itici_t15_arka_poz_iyilestirme import (
    CubePusher as V15Pusher, alignment_ok,
    MAX_REFINABLE_RGB_SIGMA_M, MAX_REFINABLE_SIDE_M,
    MAX_REFINABLE_YAW_RAD,
)

# The real V13 command() clamps loaded RED/BLUE motion to 0.18 m/s.
# These are more conservative and do NOT alter official 0.8/1.5 limits.
LOADED_CRUISE_MPS = 0.17
LOADED_CONTACT_MPS = 0.105
LOADED_BLIND_MPS = 0.105
MAX_STEER_RAD_S = 0.40
MAX_RGB_STEER_RAD_S = 0.18
VALID_RGB_AGE_S = 0.20
MAX_LOST_TIME_S = 1.7
MAX_LOST_ODOMETRY_M = 0.22
MAX_LIDAR_BRIDGE_TIME_S = 2.35
MAX_LIDAR_BRIDGE_METERS = 0.36
NEAR_LIDAR_X_M = (0.28, 0.56)
NEAR_LIDAR_ABS_Y_M = 0.105
MAX_SEGMENT_SIM_S = 65.0

# Partial-contact recovery: always observe again before touching the cube.
REAR_CORRECTION_ROUNDS = 5
MAX_REAR_ARC_DISTANCE_M = 0.11
REAR_ARC_MPS = 0.095
MAX_REAR_STEER_RAD_S = 0.30
MAX_REAR_ARC_SIM_S = 3.5
MIN_CLEARANCE_M = MIN_REAR_STATIC_EXTRA_CLEARANCE_M


def rgb_cube_for_contact(candidates):
    """Select ONE valid camera-range candidate; never infer a missing cube."""
    if len(candidates) != 1:
        return None
    item = candidates[0]
    pos = item.get('center_position_base_m')
    if not pos or len(pos) < 2:
        return None
    x, y = float(pos[0]), float(pos[1])
    sigma = float(item.get('position_uncertainty_m', 1.0))
    if not all(map(math.isfinite, (x, y, sigma))):
        return None
    if (.25 <= x <= .62 and abs(y) <= .13 and sigma <= .105
            and float(item.get('confidence', 0.0)) >= .65):
        return x, y
    return None


def steering_correction(camera_lateral_m):
    """A small angular correction towards a sideways drifting observed cube."""
    return clip(2.25 * camera_lateral_m, MAX_RGB_STEER_RAD_S)


def lidar_contact_hint(scan, now):
    """Independent, recent forward return, not proof of identity by itself."""
    if scan is None:
        return False
    when, xs, ys = scan
    if not (0 <= now-when <= .18):
        return False
    return any(NEAR_LIDAR_X_M[0] <= float(x) <= NEAR_LIDAR_X_M[1]
               and abs(float(y)) <= NEAR_LIDAR_ABS_Y_M
               for x, y in zip(xs, ys))


def rejoin_rear_waypoint(center, goal, current):
    """A shallow forward arc onto the cube's rear axis (not a diagonal turn)."""
    heading, side, behind, _, _ = push_geometry(center, goal, current)
    lead = max(CONTACT + .19, behind - .22)
    ux, uy = math.cos(heading), math.sin(heading)
    return (center[0] - lead*ux, center[1] - lead*uy, heading,
            side, behind)


class CubePusher(V15Pusher):
    def __init__(self):
        super().__init__()
        self.announce('V16: GREEN unchanged; continuous, RGB-steered guarded '
                      'RED/BLUE push and bounded rear visual-servo rejoin')

    def push_line(self, center, heading, end):
        if self.color == 'green' or not getattr(self, '_v13_segment_active', False):
            # The successful GREEN controller stays EXACTLY as V15/V6.
            return super().push_line(center, heading, end)

        # Preserve the original teammate's heading/cross-track law and endpoint,
        # but prevent unsafe blind pushing or a physically off-axis blade.
        self.phase = 'V16 guarded continuous push'
        self.band_enabled = True
        ux, uy = math.cos(heading), math.sin(heading)
        started = last_progress = self.sim
        best_remaining = float('inf')
        last_contact_time = None
        last_contact_along = None
        last_rgb_y = 0.0
        last_rgb_stamp = -float('inf')
        seen_positive_contact = False
        try:
            while True:
                p = self.cycle()  # Fails closed on stale sensors / emergency stop.
                px, py, yaw = p
                along = (px-center[0])*ux+(py-center[1])*uy
                cross = -(px-center[0])*uy+(py-center[1])*ux
                remaining = (end[0]-px)*ux+(end[1]-py)*uy
                yaw_error = wrap(heading-yaw)
                if abs(cross) > .082 or abs(yaw_error) > .26:
                    self.stop()
                    raise ContactLost('V16 chassis left original continuous push corridor')
                if remaining <= .025:
                    self.stop()
                    self.announce(f'{self.color} V16 original push endpoint reached; '
                                  'stationary RGB confirmation still required')
                    return
                if remaining < best_remaining-.015:
                    best_remaining = remaining
                    last_progress = self.sim
                elapsed = self.sim-started
                if elapsed >= MAX_SEGMENT_SIM_S:
                    self.stop()
                    raise ContactLost(f'V16 push time limit ({elapsed:.1f}s), '
                                      f'{remaining:.2f}m remaining')
                if remaining <= .13 and self.sim-last_progress >= 3.:
                    self.stop()
                    raise ContactLost('V16 stalled near segment endpoint')

                # One recent and unambiguous *metric* detection can steer the
                # blade towards the cube. The V4 horizontal silhouette only
                # establishes CENTERED CONTACT PRESENCE, never fake depth.
                rgb = rgb_cube_for_contact(self.observations(self.color))
                band = getattr(self, 'band', None)
                centered_strip = bool(
                    band and -.05 <= self.sim-band[0] <= .25 and
                    band[1] < .42 and band[2] > .58 and
                    band[2]-band[1] > .46)
                cube_near_blade = along >= -CONTACT-.02
                if rgb is not None and cube_near_blade:
                    last_rgb_y = .65*last_rgb_y + .35*rgb[1] if last_rgb_stamp > 0 else rgb[1]
                    last_rgb_stamp = self.sim
                    seen_positive_contact = True
                    last_contact_time = self.sim
                    last_contact_along = along
                    if abs(rgb[1]) > .115:
                        self.stop()
                        raise ContactLost('V16 visible cube moving beyond blade centerline')
                elif centered_strip and cube_near_blade:
                    seen_positive_contact = True
                    last_contact_time = self.sim
                    last_contact_along = along
                if cube_near_blade and last_contact_time is None:
                    # Do not invent initial contact before the first valid
                    # close-range observation. This is V3's bounded bridge.
                    last_contact_time, last_contact_along = self.sim, along

                camera_recent = (rgb is not None or centered_strip)
                if cube_near_blade and not camera_recent:
                    blackout_t = self.sim-last_contact_time
                    blackout_d = along-last_contact_along
                    lidar_support = seen_positive_contact and lidar_contact_hint(self.scan, self.sim)
                    max_t = MAX_LIDAR_BRIDGE_TIME_S if lidar_support else MAX_LOST_TIME_S
                    max_d = MAX_LIDAR_BRIDGE_METERS if lidar_support else MAX_LOST_ODOMETRY_M
                    if blackout_t > max_t or blackout_d > max_d:
                        self.stop()
                        raise ContactLost('V16 lost cube contact evidence; '
                                          f'camera {blackout_t:.2f}s / {blackout_d:.2f}m, '
                                          f'LiDAR front hint={lidar_support}')

                # The direct ORIGINAL used w=2*yaw_error-3*cross. Add only a
                # small and fresh relative-camera steering term: this is the
                # substantive fix intended to reduce RED lateral cube slip.
                w = 2.0*yaw_error - 3.0*cross
                if cube_near_blade and self.sim-last_rgb_stamp <= VALID_RGB_AGE_S:
                    w += steering_correction(last_rgb_y)
                w = clip(w, MAX_STEER_RAD_S)
                if along < -CONTACT+.08:
                    v = LOADED_CONTACT_MPS
                elif camera_recent:
                    v = LOADED_CRUISE_MPS
                else:
                    v = LOADED_BLIND_MPS
                v = min(v, .75*remaining+.06)
                # No bypass here: inherited command performs real LiDAR/map,
                # all-colour camera-obstacle and wheel/guard checks on EVERY step.
                self.command(p, v, w, contact='push')
        finally:
            self.band_enabled = False
            self.band = None
            self.stop()

    def _v14_guarded_rejoin(self, center, goal):
        """After a *measured* partial push: rear-first, then closed-loop arc.

        Unlike V15, do not alternate high-amplitude in-place turns and a
        single guessed offset waypoint. Correct lateral error in <11 cm arcs,
        stop to get fresh RGB at every step; the live V4 guard can veto any
        command. The original 7 segment route is never restarted.
        """
        self.moving_cube = False
        self.stop()
        p = self.cycle()
        heading, side, behind, blade, yaw = push_geometry(center, goal, p)
        self.announce(f'{self.color}/{self.seg_index} V16 post-push rear recovery: '
                      f'side={side:+.3f}, behind={behind:.3f}, '
                      f'yaw={math.degrees(yaw):+.1f}deg')
        if math.dist(p[:2], center) < 1.02 and (
                abs(side) > .045 or abs(blade) > .065 or abs(yaw) > .09):
            self.back_off(BACK_AWAY_DISTANCE_M)
            self.stop()
            p = self.cycle()

        # V14's farther rear restaging succeeded in the user's V14 trial; keep it.
        obstacles = self._v10_scene(p, center)
        axle = (p[0]-.05*math.cos(p[2]), p[1]-.05*math.sin(p[2]))
        turn_clearance = turn_slack(axle, p[2], heading, obstacles, ROTATION_LIMIT_RAD_S)
        if not math.isfinite(turn_clearance) or turn_clearance < MIN_CLEARANCE_M:
            raise MissionStop(f'{self.color} V16 cannot safely turn far behind cube '
                              f'({turn_clearance:+.3f}m)')
        if abs(wrap(heading-p[2])) > .035:
            self.stage_turn(heading, tol=.03, cap=ROTATION_LIMIT_RAD_S)
        self.stop()
        p = self.cycle()
        wp = self._v14_pick_restaging(p, center, goal)
        self.announce(f'{self.color}/{self.seg_index} V16 distant rear staging '
                      f'({wp[0]:.3f}, {wp[1]:.3f})')
        if math.dist(p[:2], wp[:2]) > .035:
            self.go_to(wp[0], wp[1], tol=.032)
        self.stop()
        if abs(wrap(wp[2]-self.cycle()[2])) > .03:
            self.stage_turn(wp[2], tol=.025, cap=ROTATION_LIMIT_RAD_S)
        self.stop()
        measured, sigma = self._v15_stationary_recheck(center)
        self.centers[self.color] = measured

        for attempt in range(REAR_CORRECTION_ROUNDS+1):
            p = self.cycle()
            heading, side, behind, blade, yaw = push_geometry(measured, goal, p)
            self.announce(f'{self.color}/{self.seg_index} V16 camera-servo '
                          f'{attempt}/{REAR_CORRECTION_ROUNDS}: '
                          f'side={side:+.3f} behind={behind:.3f} '
                          f'blade={blade:+.3f} yaw={math.degrees(yaw):+.1f} '
                          f'sigma={sigma:.3f}')
            if alignment_ok(side, behind, blade, yaw):
                self.moving_cube = True
                return self.push_line(measured, heading,
                                      (goal[0]-CONTACT*math.cos(heading),
                                       goal[1]-CONTACT*math.sin(heading)))
            if attempt >= REAR_CORRECTION_ROUNDS:
                break
            if not (math.isfinite(sigma) and sigma <= MAX_REFINABLE_RGB_SIGMA_M
                    and CONTACT+.15 < behind < 1.13
                    and abs(side) <= MAX_REFINABLE_SIDE_M
                    and abs(yaw) <= MAX_REFINABLE_YAW_RAD):
                raise MissionStop(f'{self.color} V16 rear geometry/uncertainty '
                                  'outside visual-servo safety envelope')
            target_x, target_y, _, _, _ = rejoin_rear_waypoint(measured, goal, p)
            dx, dy = target_x-p[0], target_y-p[1]
            distance = math.hypot(dx,dy)
            if distance <= .025:
                raise MissionStop(f'{self.color} V16 rear correction has no forward room')
            bearing = wrap(math.atan2(dy,dx)-p[2])
            if abs(bearing) > .66:
                raise MissionStop(f'{self.color} V16 cannot turn sharply toward '
                                  f'cube behind-line (bearing {math.degrees(bearing):.1f}deg)')
            t0 = self.sim
            first = p
            self.phase = 'V16 guarded rear visual servo'
            # Plan-check one short controlled arc; ongoing obstacles are checked
            # on every drive command by the original live V4 safety guard.
            planned_obs = self._v10_scene(p, measured)
            # MAX 11 cm per arc. No pure sideways motion or close-in sharp spin.
            while True:
                p = self.cycle()
                moved = math.dist(first[:2], p[:2])
                if moved >= min(MAX_REAR_ARC_DISTANCE_M, distance) or self.sim-t0 >= MAX_REAR_ARC_SIM_S:
                    break
                vx, vy = target_x-p[0], target_y-p[1]
                aim = wrap(math.atan2(vy,vx)-p[2])
                if abs(aim) >= .78:
                    self.stop()
                    raise MissionStop(f'{self.color} V16 rear arc would require '
                                      'sharp unguarded heading change')
                v = REAR_ARC_MPS*max(.35,math.cos(aim))
                w = clip(1.5*aim, MAX_REAR_STEER_RAD_S)
                # Prescreen is a veto ONLY; it never grants permission to move.
                if sweep_slack(p, v, w, planned_obs) < MIN_CLEARANCE_M:
                    self.stop()
                    raise MissionStop(f'{self.color} V16 rear arc blocked in prescreen')
                self.command(p, v, w)  # Selected cube remains a protected obstacle.
            self.stop()
            if math.dist(first[:2], self.cycle()[:2]) < .03:
                raise MissionStop(f'{self.color} V16 rear arc made no odometry progress')
            measured, sigma = self._v15_stationary_recheck(measured)
            self.centers[self.color] = measured
            # The short arc can leave a small yaw error. A distant, checked
            # pivot is allowed only if there is adequate swept clearance.
            p = self.cycle()
            heading = math.atan2(goal[1]-measured[1], goal[0]-measured[0])
            if abs(wrap(heading-p[2])) > .045:
                obstacles = self._v10_scene(p, measured)
                axle = (p[0]-.05*math.cos(p[2]),p[1]-.05*math.sin(p[2]))
                if turn_slack(axle,p[2],heading,obstacles,ROTATION_LIMIT_RAD_S) < MIN_CLEARANCE_M:
                    raise MissionStop(f'{self.color} V16 rear yaw correction blocked')
                self.stage_turn(heading,tol=.03,cap=ROTATION_LIMIT_RAD_S)
                self.stop()
                measured, sigma = self._v15_stationary_recheck(measured)
                self.centers[self.color] = measured
        raise MissionStop(f'{self.color} V16 bounded rear visual servo did not '
                          'converge: no unsafe blind correction attempted')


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
