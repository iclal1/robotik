#!/usr/bin/env python3
"""V4 mission with a wider, RGB-checked alignment pivot for the first GREEN push."""
import math

import rclpy

from cube_pusher_competition_final_v3 import (
    CONTACT, CUBE_RADIUS, FRONT, ROUTES, MissionStop, arena_xy, wrap,
)
from cube_pusher_competition_final_v4 import CubePusher as V4Pusher


class CubePusher(V4Pusher):
    def __init__(self):
        super().__init__()
        self.green_push_started = False

    def align_push(self, center, goal, lead, via=()):
        start, endpoint, _, _, _ = ROUTES['green'][2][0]
        if self.color != 'green' or self.green_push_started or goal != endpoint:
            return super().align_push(center, goal, lead, via)

        # The blade corner is farther from the drive axle than the chassis or
        # wheel corners. Reserve the detector's largest valid center error,
        # V4's rotation margin at 1 rad/s and maximum accepted scan age, and
        # go_to's endpoint tolerance. This sizes the waypoint only. Every
        # approach and turn command still sweeps ALL obstacles, including GREEN.
        pivot_radius = math.hypot(FRONT + .05, .12)
        rotation_margin = .018 + .35 * .32
        pivot_distance = pivot_radius + CUBE_RADIUS + .30 + rotation_margin + .022
        route_heading = math.atan2(goal[1]-start[1], goal[0]-start[0])

        for _ in range(2):
            h = math.atan2(goal[1]-center[1], goal[0]-center[0])
            ux, uy = math.cos(h), math.sin(h)
            p = self.cycle()
            ax, ay = arena_xy(p, (-.05, 0.))
            dx, dy = ax-center[0], ay-center[1]
            side, behind = -dx*uy+dy*ux, -dx*ux-dy*uy
            needs_turn = abs(wrap(h-p[2])) > .025
            if (abs(side) > .025 or behind <= CONTACT+.10 or behind >= 1.0
                    or (needs_turn and behind < pivot_distance-.022)):
                self.go_to(center[0]-pivot_distance*ux, center[1]-pivot_distance*uy, axle=True)
            self.turn(h)

            # Reobserve from the final viewpoint before granting blade contact.
            # A changed center can require one more placement on the measured line.
            center, _error = self.current_stationary_fix(center)
            self.centers['green'] = center
            h = math.atan2(goal[1]-center[1], goal[0]-center[0])
            if abs(wrap(h-route_heading)) > .28:
                raise MissionStop('GREEN measurement outside the planned push corridor')
            ux, uy = math.cos(h), math.sin(h)
            p = self.cycle()
            dx, dy = p[0]-center[0], p[1]-center[1]
            side, behind = -dx*uy+dy*ux, -dx*ux-dy*uy
            blade_side = dx*math.sin(p[2])-dy*math.cos(p[2])
            if (abs(side) <= .035 and CONTACT+.025 < behind < 1.
                    and abs(blade_side) <= .05 and abs(wrap(h-p[2])) <= .06):
                self.green_push_started = True
                self.moving_cube = True
                return self.push_line(center, h, (goal[0]-CONTACT*ux, goal[1]-CONTACT*uy))
        raise MissionStop('GREEN blade alignment unconfirmed after fresh RGB measurement')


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
