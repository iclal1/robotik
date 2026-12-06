#!/usr/bin/env python3
"""iclalversion9: iclalversion8 (3/3, 213.4 s, 5 Dec 20:18) with its turn change undone.

v8 vs v7, simulated seconds per phase:
  pushes (cruise 0.25)       -6.0 s   kept
  withdrawals (0.30 m/s)     -4.5 s   kept
  turns (gain 2.8, min 0.14) +5.7 s   reverted to v7 (gain 1.9, min 0.10)
  blue/2 staging            +21.3 s   V4 short move circled its endpoint for
                                      the full 18 s timeout before retrying.
Short staging moves normally finish in 2-5 s, so the per-point timeout is
cut 18 -> 9 s: a stuck move now reaches the existing restaging retry 9 s
earlier. The motion law, tolerances and guards of the move are unchanged.
"""
import math

import rclpy

import cube_pusher_competition_final_v3 as v3mod
from cube_pusher_competition_final_v3 import CubePusher as V3Pusher
from cube_pusher_competition_final_v3 import MissionStop, arena_xy, clip, wrap
from cube_pusher_competition_final_v4 import CubePusher as V4Pusher
from cube_pusher_chatgpt_v8 import CubePusher as V8Pusher
import iclalversion8 as ic8
from iclalversion8 import CubePusher as IC8Pusher

SHORT_MOVE_TIMEOUT_S = 9.0

# Undo v8's turn patches: restore the original V3 turn and V8 stage_turn laws.
V3Pusher.turn = ic8._ORIG_V3_TURN
V8Pusher.stage_turn = ic8._ORIG_V8_STAGE_TURN


def _v4_go_to(self, x, y, tol=.022, axle=False, via=()):
    # Copy of cube_pusher_competition_final_v4.CubePusher.go_to; only the
    # per-point timeout differs (18 s -> SHORT_MOVE_TIMEOUT_S).
    self.phase = 'staging'
    if self.color == 'green':
        return V3Pusher.go_to(self, x, y, tol, axle)
    points = [*via, (x, y)]
    p = self.cycle()
    for index, point in enumerate(points):
        start = self.sim
        def offset(pose):
            origin = (arena_xy(pose, (-.05, 0.))
                      if axle and index == len(points)-1 else pose[:2])
            return point[0]-origin[0], point[1]-origin[1]

        dx, dy = offset(p)
        direction = 1. if dx*math.cos(p[2]) + dy*math.sin(p[2]) >= 0 else -1.
        blend = False
        if index+1 < len(points):
            nx, ny = points[index+1]
            bend = wrap(math.atan2(ny-point[1], nx-point[0])-math.atan2(dy, dx))
            blend = abs(bend) < .70
        while self.sim-start < SHORT_MOVE_TIMEOUT_S:
            p = self.cycle()
            dx, dy = offset(p)
            distance = math.hypot(dx, dy)
            if distance <= (.09 if blend else tol):
                if not blend:
                    self.stop()
                break
            error = wrap(math.atan2(direction*dy, direction*dx)-p[2])
            speed = min(.32, math.sqrt(.8*max(.002, distance-tol)))
            speed *= max(0., 1.-(abs(error)/.95)**2)
            self.command(p, direction*speed, clip(2.5*error, 1.18))
        else:
            raise MissionStop('Short move did not reach staging point')


V4Pusher.go_to = _v4_go_to


class CubePusher(IC8Pusher):
    def __init__(self):
        super().__init__()
        self.announce('iclalversion9: v7 turns restored; withdraw 0.30 m/s and loaded cruise '
                      f'0.25 m/s kept; short staging move timeout {SHORT_MOVE_TIMEOUT_S:.0f} s')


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
        return 130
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
