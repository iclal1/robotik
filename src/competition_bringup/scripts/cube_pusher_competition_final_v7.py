#!/usr/bin/env python3
"""V6 mission with a wall-aware local approach to RED's first push."""
import math

import numpy as np
import rclpy
from rclpy.time import Time

from cube_pusher_competition_final_v3 import (
    CONTACT, ROUTES, MissionStop, arena_xy, clip, wrap,
)
from cube_pusher_competition_final_v6 import CubePusher as V6Pusher


class CubePusher(V6Pusher):
    def __init__(self):
        super().__init__()
        self.red_push_started = False

    def north_wall(self):
        # The west RED staging area has open sight lines to the north wall.
        # Transform near-north rays at scan exposure; a closer return limits
        # the maneuver as well. The map's nominal inside face is y=1.95.
        start = self.sim
        while self.sim-start < .6:
            self.cycle()
            t, sx, sy = self.scan
            p = self.pose(Time(nanoseconds=round(t*1e9)))
            if p is None:
                continue
            c, s = math.cos(p[2]), math.sin(p[2])
            east, north = c*sx-s*sy, s*sx+c*sy
            rays = north[(north > 0.) & (np.abs(east) < .20*north)]
            if len(rays) >= 3:
                return min(1.95, p[1]+float(np.min(rays)))
        raise MissionStop('No fresh north-wall range for RED staging')

    def red_turn(self, heading):
        start = self.sim
        while self.sim-start < 9.:
            p = self.cycle()
            error = wrap(heading-p[2])
            if abs(error) <= .025:
                self.stop()
                return
            self.command(p, 0., clip(2.*error, .55))
        raise MissionStop('RED staging turn did not converge')

    def stage_red(self, center, heading, lead):
        ux, uy = math.cos(heading), math.sin(heading)
        wall = self.north_wall()
        # With the blade pointing south, the northmost part can be the
        # rear chassis corner, 0.15 m aft of the axle and 0.15 m sideways.
        # Include the front blade width, wheels, V4 scan-age margin and
        # positioning tolerance. The ordinary 360-degree sweep still runs.
        north_extent = max(math.hypot(.15, .15), math.hypot(.05, .1675), .12)
        margin = .018 + .35*max(.12+.32*.24, .32*.55) + .018
        distance = min(lead+.05, (wall-north_extent-margin-center[1])/(-uy))
        if distance < CONTACT+.05+.09:
            raise MissionStop('Insufficient wall clearance for a RED alignment pivot')
        tx, ty = center[0]-distance*ux, center[1]-distance*uy
        self.announce(f'RED staging: north return y={wall:.3f}, axle target '
                      f'({tx:.3f},{ty:.3f}), wall clearance={wall-ty:.3f}m')

        # Travel toward the wall in reverse. Along the nominal approach the
        # blade faces southwest, then pivots through south to face the cube.
        # Use a fixed translation direction to avoid swinging the nose toward
        # the wall to chase a small residual at the end of the maneuver.
        for _ in range(2):
            p = self.cycle()
            ax, ay = arena_xy(p, (-.05, 0.))
            dx, dy = tx-ax, ty-ay
            if math.hypot(dx, dy) <= .018:
                break
            course = math.atan2(dy, dx)
            sign = -1. if dy >= 0. else 1.
            # atan2 with a nonpositive Y keeps due west at -pi, continuous
            # with the southwest headings used by the steering clamp below.
            nose = math.atan2(-abs(dy), sign*dx)
            self.red_turn(nose)
            c, s = math.cos(course), math.sin(course)
            start = self.sim
            while self.sim-start < 7.:
                p = self.cycle()
                ax, ay = arena_xy(p, (-.05, 0.))
                dx, dy = tx-ax, ty-ay
                left, side = c*dx+s*dy, -s*dx+c*dy
                if math.hypot(dx, dy) <= .015 or left <= .006:
                    self.stop()
                    break
                trim = clip(math.atan2(side, max(.08, left)), .22)
                # Both the travel heading and the final push heading use
                # the southern half-plane, including when trimming the line.
                south = min(0., max(-math.pi, nose+trim))
                error = wrap(south-p[2])
                speed = min(.12, .85*left+.025)*max(0., 1.-abs(error)/.28)
                self.command(p, sign*speed, clip(2.*error, .24))
            else:
                raise MissionStop('RED staging translation did not converge')
            p = self.cycle()
            ax, ay = arena_xy(p, (-.05, 0.))
            dx, dy = ax-center[0], ay-center[1]
            if abs(-uy*dx+ux*dy) <= .022 and abs(-ux*dx-uy*dy-distance) <= .04:
                break
        else:
            raise MissionStop('RED axle did not reach the measured push line')
        self.red_turn(heading)

    def align_push(self, center, goal, lead, via=()):
        if self.color != 'red' or self.red_push_started or goal != ROUTES['red'][2][0][1]:
            return super().align_push(center, goal, lead, via)
        self.phase = 'staging'
        h = math.atan2(goal[1]-center[1], goal[0]-center[0])
        self.stage_red(center, h, lead)
        p = self.cycle()
        ux, uy = math.cos(h), math.sin(h)
        dx, dy = p[0]-center[0], p[1]-center[1]
        side, behind = -uy*dx+ux*dy, -ux*dx-uy*dy
        if abs(wrap(h-p[2])) > .06 or abs(side) > .050 or not CONTACT+.025 < behind < 1.:
            raise MissionStop(f'RED blade alignment unconfirmed: side={side:.3f}, behind={behind:.3f}')
        self.red_push_started = self.moving_cube = True
        return self.push_line(center, h, (goal[0]-CONTACT*ux, goal[1]-CONTACT*uy))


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
