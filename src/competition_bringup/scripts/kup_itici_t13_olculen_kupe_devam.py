#!/usr/bin/env python3
"""V13: V12 GREEN unchanged; RED/BLUE measured-cube continuation.

Based on V12 trial: RED reached its first corner, obtained a good fresh RGB
pre-push alignment, pushed 4.87 s, then lost blade view. After a guarded reverse,
stationary RGB placed RED at (-1.23633, 0.49200), 0.7626 m along its first
1.733 m route, but 0.2280 m to the side of the *old* straight centerline.
V4 stopped because its hard 0.13 m original-line corridor rejects this pose.
The observed angle to the SAME intermediate endpoint differs by only 13.22
 degrees from the original, however. This is a partially completed push, not
an arrival. Restarting the full approach route caused previous collision holds.

This revision changes RED/BLUE only:
- Lower the commanded loaded forward velocity to 0.18 m/s (instructor speed
  maxima unchanged, original successful GREEN commands untouched).
- Re-observe after a larger *guarded straight withdrawal* from a partial push.
- Permit a bounded, measured off-axis replan toward the same original endpoint,
  preserving heading envelope and requiring real positive RGB progress.
- If a pushed cube is now alongside the robot, try Nav2 to a *local* camera
  observation standoff behind the new measured position. Never replay initial
  corner waypoints or turn into a cube standing alongside the blade.
- Maintain original independent endpoint + final containment checks and the
  original live LiDAR/map/RGB/cmd_vel/emergency-stop guard. Never claim success
  merely because odometry reached a requested endpoint.

NOT TESTED in Gazebo; no claim of 3/3 completion or sub-263-second run.
"""
import math

import rclpy

from kup_itici_t03_temel_gorev import (
    CONTACT, MissionStop, ContactLost, ROUTES, arena_xy, wrap,
)
from kup_itici_t08_kose_yerlesme import sweep_slack
from kup_itici_t10_kose_ilk_temas import (
    RGB_MAX_SIGMA, MAX_MEASURED_SHIFT, push_geometry,
)
from kup_itici_t12_kose_pay_esigi import CubePusher as V12Pusher


LOADED_RED_BLUE_SPEED_MPS = 0.18
MAX_IN_SEGMENT_ATTEMPTS = 4
MAX_ORIGINAL_ROUTE_CROSS_M = 0.30
MAX_ORIGINAL_ROUTE_YAW_RAD = 0.28   # inherited from V4
MIN_MEASURED_PROGRESS_M = 0.06
PARTIAL_PUSH_WITHDRAW_M = 0.50
STANDOFF_CHOICES_M = (0.72, 0.80, 0.88, 0.96)
MIN_EXTRA_STANDOFF_SLACK_M = 0.012


def route_progress(p, q, center):
    """Along, cross, remaining and direction of the fixed ORIGINAL segment."""
    dx, dy = q[0]-p[0], q[1]-p[1]
    length = math.hypot(dx, dy)
    if length < 0.10:
        raise MissionStop('Invalid original push segment')
    ux, uy = dx/length, dy/length
    mx, my = center[0]-p[0], center[1]-p[1]
    along, cross = mx*ux+my*uy, -mx*uy+my*ux
    return along, cross, length-along, ux, uy


class CubePusher(V12Pusher):
    def __init__(self):
        super().__init__()
        self._v13_segment_active = False
        self._v13_attempt = 0
        self._v13_partial = False
        self.get_logger().info(
            'V13: V12 GREEN untouched; RED/BLUE slow loaded push + '
            'bounded measured-cube route continuation; live guards unchanged')

    def command(self, pose, v, w, contact=None):
        # Only loaded, authorized RED/BLUE pushing is slowed. Navigation, turns,
        # withdrawals, and every GREEN command retain the V12 code path.
        if (self._v13_segment_active and self.color in ('red', 'blue')
                and contact == 'push' and v > LOADED_RED_BLUE_SPEED_MPS):
            v = LOADED_RED_BLUE_SPEED_MPS
        return super().command(pose, v, w, contact=contact)

    def back_off(self, distance=.25, departure=False):
        # When the selected cube has slipped, a short withdrawal can leave it
        # immediately beside the wheel and block all subsequent pivots. Retreat
        # STRAIGHT, via the ORIGINAL live guarded 'withdraw' commands. This is
        # deliberately not applied to GREEN or normal departures.
        if (self._v13_segment_active and self.color in ('red', 'blue')
                and self._v13_partial and not departure
                and abs(distance-.25) < .001):
            distance = PARTIAL_PUSH_WITHDRAW_M
            self.announce(
                f'{self.color}/{self.seg_index} V13 partial-contact straight '
                f'guarded withdrawal {distance:.2f}m')
        return super().back_off(distance, departure)

    def _v13_local_observation(self, center, target):
        """Nav2 to a locally selected *safe* view pose behind the moved cube.

        This is NOT the original RED full-arena route. Nav2 handles the route
        around the relocated cube with the original live collision guard.
        """
        pose = self.cycle()
        heading = math.atan2(target[1]-center[1], target[0]-center[0])
        ux, uy = math.cos(heading), math.sin(heading)
        obstacles = self._v10_scene(pose, center)
        candidates = []
        for lead in STANDOFF_CHOICES_M:
            x, y = center[0]-lead*ux, center[1]-lead*uy
            # Arena 6 x 4 metres in competition (arena frame, V3 START).
            if not (-2.18 <= x <= 3.38 and -1.78 <= y <= 1.78):
                continue
            slack = sweep_slack((x, y, heading), 0., 0., obstacles)
            if not math.isfinite(slack) or slack < MIN_EXTRA_STANDOFF_SLACK_M:
                continue
            candidates.append((slack, -math.dist(pose[:2], (x, y)), (x, y, heading)))
        if not candidates:
            raise MissionStop(
                f'{self.color} V13 cannot find clear local RGB observation '
                'standoff for moved cube (not bypassing guard)')
        _, _, wp = max(candidates)
        self.announce(f'{self.color}/{self.seg_index} V13 local measured-cube '
                      f'Nav2 restage at ({wp[0]:.3f},{wp[1]:.3f}); '
                      'original arena-wide approach NOT replayed')
        self.moving_cube = False
        self.nav2_go([wp])
        self.stop()
        # A new independent stationary view must confirm that the cube did not
        # move during the Nav2 detour. A different, missing or shifted cube is
        # NOT silently accepted as the original target.
        observed, sigma = self._v10_stationary_rgb(center)
        if sigma > RGB_MAX_SIGMA or math.dist(observed, center) > MAX_MEASURED_SHIFT:
            raise MissionStop(
                f'{self.color} V13 post-restage RGB inconsistent: '
                f'sigma={sigma:.3f}m; delta={math.dist(observed,center):.3f}m')
        self.centers[self.color] = observed
        return observed

    def align_push(self, center, goal, lead, via=()):
        if (not self._v13_segment_active or self.color == 'green'
                or self._v13_attempt == 0):
            return super().align_push(center, goal, lead, via)

        # After a partial push, the cube can be to the robot's SIDE. Never
        # assume that an RGB check from this pose sees it in front of the blade.
        p = self.cycle()
        heading, side, behind, blade, yaw = push_geometry(center, goal, p)
        local_x = math.cos(p[2])*(center[0]-p[0])+math.sin(p[2])*(center[1]-p[1])
        local_y = -math.sin(p[2])*(center[0]-p[0])+math.cos(p[2])*(center[1]-p[1])
        aligned = (abs(side) <= .032 and abs(blade) <= .042
                   and CONTACT+.045 < behind <= .94 and abs(yaw) <= .055)
        if not aligned:
            self.announce(
                f'{self.color}/{self.seg_index} V13 recovering moved cube: '
                f'local=({local_x:+.3f},{local_y:+.3f})m, '
                f'line={side:+.3f}m, yaw={math.degrees(yaw):+.1f}deg')
            center = self._v13_local_observation(center, goal)

        # Preserve the V11 pre-push measured alignment logic if now in-line.
        # V10 also checks the cube's position again immediately before contact.
        return super().align_push(center, goal, lead, ())

    def segment(self, index, P, Q, dapp, waypoints, mode, last):
        if self.color == 'green':
            # V12/V6 GREEN controller and navigation unchanged byte-for-byte.
            return super().segment(index, P, Q, dapp, waypoints, mode, last)
        if self.color not in ('red', 'blue'):
            raise MissionStop('Unexpected selected colour in V13')

        # Mirror V4's proven initial staging and camera validation, but keep
        # its retries inside this segment and use the *new* observed cube
        # position after slipping sideways. V9's old full-route restart is not
        # invoked. All V4 collision, delivery and camera methods are inherited.
        self.seg_index, self.seg_mode = index, mode
        self._v11_push_count = 0
        self._v11_segment_active = True
        self._v13_segment_active = True
        self._v13_partial = False
        self._v13_attempt = 0
        try:
            h = math.atan2(Q[1]-P[1], Q[0]-P[0])
            expected = self.centers[self.color]
            A = (expected[0]-dapp*math.cos(h), expected[1]-dapp*math.sin(h))
            lead = min(dapp, .60)
            self.announce(f'{self.color} segment {index}: {P} -> {Q}')
            pts = [(x, y, math.radians(deg)) for x, y, deg in waypoints]
            via = mode if isinstance(mode, list) else ()
            if mode == 'ara':
                self.face_opening()
                x, y, _ = pts[-1]
                pts[-1] = (x, y, math.atan2(expected[1]-y, expected[0]-x))
                self.nav2_go([(.90, -.40, math.pi), (-.35, -.13, math.pi), *pts])
                lead = .60
            elif not mode:
                self.nav2_go(pts+[(*A, h)])
            if mode and mode != 'ara':
                center, _ = self.current_stationary_fix(expected)
            else:
                p = self.cycle()
                view_heading = (math.atan2(expected[1]-p[1], expected[0]-p[0])
                                if mode == 'ara' else h)
                if abs(wrap(view_heading-p[2])) > .07:
                    self.turn(view_heading, tol=.045)
                center, _ = self.acquire(expected)

            previous_center = center
            for attempt in range(MAX_IN_SEGMENT_ATTEMPTS):
                self._v13_attempt = attempt
                self._v13_partial = False
                self.centers[self.color] = center
                actual_h = math.atan2(Q[1]-center[1], Q[0]-center[0])
                if abs(wrap(actual_h-h)) > MAX_ORIGINAL_ROUTE_YAW_RAD:
                    raise MissionStop(
                        f'{self.color}/{index} V13 route heading left original corridor: '
                        f'{math.degrees(wrap(actual_h-h)):+.1f}deg')
                try:
                    self.align_push(center, Q, lead, via=via if attempt == 0 else ())
                    predicted = Q
                except ContactLost as exc:
                    self.stop()
                    p = self.cycle()
                    predicted = arena_xy(p, (CONTACT, 0.))
                    self._v13_partial = True
                    self.announce(f'{self.color} segment {index}: {exc}; '
                                  'stopping and reacquiring actual cube position')
                # A normal push may be short as well; the independent RGB
                # observation below is still mandatory before any success.
                self.back_off()
                center, uncertainty = self.acquire(predicted)
                self.centers[self.color] = center
                self.moving_cube = False
                if last:
                    zone = ROUTES[self.color][1]
                    if math.dist(center, zone) <= .36:
                        self.finish_delivery(center, uncertainty)
                        return
                elif math.dist(center, Q) <= .13:
                    return

                along, cross, remaining, ux, uy = route_progress(P, Q, center)
                recent = ((center[0]-previous_center[0])*ux
                          + (center[1]-previous_center[1])*uy)
                heading_change = wrap(math.atan2(Q[1]-center[1], Q[0]-center[0])-h)
                if (not all(math.isfinite(v) for v in
                            (along, cross, remaining, recent, heading_change, uncertainty))
                        or abs(cross) > MAX_ORIGINAL_ROUTE_CROSS_M
                        or abs(heading_change) > MAX_ORIGINAL_ROUTE_YAW_RAD
                        or recent < MIN_MEASURED_PROGRESS_M
                        or remaining <= .04 or attempt+1 >= MAX_IN_SEGMENT_ATTEMPTS):
                    raise MissionStop(
                        f'{self.color} segment {index} endpoint unconfirmed: '
                        f'{center}; along={along:.3f}m, cross={cross:+.3f}m, '
                        f'recent={recent:.3f}m, remaining={remaining:.3f}m, '
                        f'angle={math.degrees(heading_change):+.1f}deg')

                self.announce(
                    f'{self.color}/{index} V13 verified partial progress: '
                    f'along={along:.3f}m, lateral={cross:+.3f}m, '
                    f'{remaining:.3f}m remaining; '
                    f'REJOIN attempt {attempt+2}/{MAX_IN_SEGMENT_ATTEMPTS}')
                previous_center = center
        finally:
            self._v13_segment_active = False
            self._v11_segment_active = False
            self._v13_partial = False
            self.moving_cube = False
            self.stop()


def main():
    rclpy.init()
    node = CubePusher()
    try:
        node.run()
    except MissionStop as exc:
        node.stop()
        node.announce('Mission stopped: ' + str(exc))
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
