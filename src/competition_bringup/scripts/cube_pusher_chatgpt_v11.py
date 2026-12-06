#!/usr/bin/env python3
"""V11: V10's proven GREEN and first-contact controller, without restart-to-start.

V10 evidence: GREEN verified; RED first push physically progressed, then V9's
outer endpoint recovery replayed RED's original Nav2 waypoints even though
RED had moved. The robot became trapped beside the updated RED obstacle at
base (0.05,-0.32). Simply relaxing the collision monitor is not acceptable.

For RED/BLUE: use V4's *existing* bounded same-segment retry instead of V9's
outer retry (which repeats the original navigation). After each partially
completed controlled push, extend the original, guarded straight withdrawal
by 10 cm. If aligned with the freshly observed cube after withdrawal, continue
on the same heading from that position; do not stage or turn unnecessarily.

The original seven ROUTES, ALL RGB endpoint/containment checks, LiDAR and map
footprint guard, /emergency_stop and drive arbitration remain authoritative.
The robot will stop on a genuine obstacle or missing camera evidence.
Unverified in Gazebo: do not run on hardware.
"""
import math

import rclpy

from cube_pusher_competition_final_v3 import (
    CONTACT, MissionStop, arena_xy, wrap,
)
from cube_pusher_competition_final_v4 import CubePusher as V4Pusher
from cube_pusher_chatgpt_v10 import (
    CubePusher as V10Pusher, push_geometry,
    RGB_MAX_SIGMA, MAX_MEASURED_SHIFT,
)


# Only the first RED/BLUE corner segment gets the longer post-push retreat.
# It uses the *existing* guarded withdraw command; no bypasses or resets.
CORNER_RETREAT_M = 0.35
MAX_REJOIN_BEHIND_M = 0.94
REJOIN_MAX_LINE_M = 0.034
REJOIN_MAX_BLADE_M = 0.044
REJOIN_MAX_YAW_RAD = 0.055


class CubePusher(V10Pusher):
    def __init__(self):
        super().__init__()
        self._v11_segment_active = False
        self._v11_push_count = 0
        self.get_logger().info(
            'V11: V6 GREEN unchanged; original bounded push segments, '
            'no V9 restart of RED/BLUE Nav2 after a partial push')

    def segment(self, index, P, Q, dapp, waypoints, mode, last):
        if self.color == 'green':
            # Exactly the same GREEN class chain and route as V10.
            return super().segment(index, P, Q, dapp, waypoints, mode, last)

        if self.color not in ('red', 'blue'):
            raise MissionStop('Unexpected color in V11 mission')

        # This is the critical fix. V9.segment() catches V4's final endpoint
        # error and restarts the original Nav2 'ara' waypoints, which can drive
        # toward a cube that has already been pushed to a NEW location.
        # Instead V4.segment() already has up to THREE guarded re-observation,
        # re-alignment and forward-push attempts *inside one segment*.
        self.seg_index, self.seg_mode = index, mode
        self._v11_push_count = 0
        self._v11_segment_active = True
        self.announce(f'{self.color}/{index} V11: guarded in-place segment retries; '
                      'original full-route restart disabled')
        try:
            return V4Pusher.segment(self, index, P, Q, dapp, waypoints, mode, last)
        finally:
            self._v11_segment_active = False
            self.stop()

    def push_line(self, center, heading, end):
        # V4 push_line remains unchanged. Count attempts only to decide whether
        # a new push must reacquire fresh RGB and can skip a hazardous turn.
        if self._v11_segment_active and self.color in ('red', 'blue'):
            self._v11_push_count += 1
            self.announce(f'{self.color}/{self.seg_index} V11 push '
                          f'attempt {self._v11_push_count}/3')
        return super().push_line(center, heading, end)

    def back_off(self, distance=.25, departure=False):
        if (self._v11_segment_active and self.seg_index == 1
                and self.color in ('red', 'blue')
                and self.moving_cube and not departure
                and abs(distance-.25) < .001):
            # Withdraw on the existing V3/V4 guarded straight path BEFORE any
            # new turn. Physical cube, LiDAR, map and odometry still veto motion
            # wherever the original safety controller requires a stop.
            distance = CORNER_RETREAT_M
            self.announce(f'{self.color} V11: straight guarded post-push withdrawal '
                          f'{distance:.2f}m before re-observation')
        return super().back_off(distance, departure)

    def align_push(self, center, goal, lead, via=()):
        # Preserve the complete GREEN/V6 controller and all original first
        # RED/BLUE staging performed by V10. Only partially completed pushes
        # take the fast *already-aligned* rejoining branch below.
        if (not self._v11_segment_active or self.color == 'green'
                or self._v11_push_count == 0):
            return super().align_push(center, goal, lead, via)

        # Re-observe the moving cube at rest: never drive toward a stale /nominal/
        # center or assume that a predicted cube position is a measurement.
        self.stop()
        measured, uncertainty = self._v10_stationary_rgb(center)
        if (uncertainty > RGB_MAX_SIGMA
                or math.dist(measured, center) > MAX_MEASURED_SHIFT):
            raise MissionStop(
                f'{self.color} V11 rejoin RGB uncertain or inconsistent: '
                f'sigma={uncertainty:.3f}m, '
                f'shift={math.dist(measured,center):.3f}m')
        pose = self.cycle()
        heading, side, behind, blade, yaw = push_geometry(measured, goal, pose)
        self.announce(f'{self.color} V11 rejoin: side {side:+.3f}m, '
                      f'blade {blade:+.3f}m, behind {behind:.3f}m, '
                      f'yaw {math.degrees(yaw):+.1f}deg; RGB {uncertainty:.3f}m')
        if (abs(side) <= REJOIN_MAX_LINE_M and abs(blade) <= REJOIN_MAX_BLADE_M
                and CONTACT+.035 < behind <= MAX_REJOIN_BEHIND_M
                and abs(yaw) <= REJOIN_MAX_YAW_RAD):
            # The robot was just pushing on this line and has backed away
            # STRAIGHT. A needless staging turn risks pushing into the nearby
            # side wall. With new RGB confirmation, resume V4's guarded push.
            self.centers[self.color] = measured
            self.moving_cube = True
            end = (goal[0]-CONTACT*math.cos(heading),
                   goal[1]-CONTACT*math.sin(heading))
            self.announce(f'{self.color} V11: direct continued push on '
                          'verified line, no new Nav2 or in-place turn')
            return self.push_line(measured, heading, end)

        # If off-axis, do not push blindly; V10's geometric planner checks
        # actual turning and travel clearance and uses the untouched live guard.
        self.announce(f'{self.color} V11: rejoin not centered; using V10 guarded staging')
        return super().align_push(measured, goal, lead, via)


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
