#!/usr/bin/env python3
"""gorev_s16_mavi_rota_bolme: gorev_s15_mavi_pay_esigi + the BLUE corner cube is first pushed at 30 deg, then at 55 deg.

Every skip in the last 18 runs (gorev_s13_mavi_son_parca/14/15, 6 Dec) is the BLUE
corner. Cause, from the logs: the first blue push runs at ~45 deg from
(-1.6,-1.2) (measured ~(-1.58,-1.28)) to (-0.45,-0.05). The robot must stand
0.495 m BEHIND the cube on that line, i.e. at about (-1.93,-1.63): 0.32 m from
the south wall (inner face y=-1.95), and it has to turn there next to the cube.
The planner finds 0 +/- 4 mm of extra room; retries plan from the same point,
and longer leads (0.52-0.60 m) move the robot even closer to the wall. Red is
the mirror image but its cube sits ~8 cm farther from its wall.

Geometric fix instead of another retry: blue segment 1 is split.
  1a (corner): (-1.60,-1.20) -> (-1.00,-0.85), heading ~30 deg.
      Stand-off ~(-2.01,-1.53): 0.42 m from the south wall, 0.36 m from the
      corner observation point the robot already reaches with Nav2.
  1b (open floor): (-1.00,-0.85) -> (-0.45,-0.05), heading ~55 deg,
      stand-off ~(-1.28,-1.26), far from every wall.
Segments 2 and 3 are unchanged (gorev_s13_mavi_son_parca: seg 2 ends at (1.70,-0.40),
seg 3 drives straight to 0.50 m behind the cube before turning; that rule now
applies to what is segment 4). About 10-15 s extra for blue; red/green
unchanged; all guards unchanged.
"""
import math

import rclpy

from kup_itici_t03_temel_gorev import ROUTES, MissionStop, wrap
from gorev_s15_mavi_pay_esigi import CubePusher as IC15Pusher

BLUE_SPLIT = (-1.00, -0.85)
TURN_BEHIND_M = 0.50
_blue = ROUTES['blue'][2]
if len(_blue) == 3 and _blue[0][1] == (-0.45, -0.05):
    first = _blue[0]
    _blue[0:1] = [(first[0], BLUE_SPLIT, *first[2:]),
                  (BLUE_SPLIT, first[1], 0.60, [], True)]


class CubePusher(IC15Pusher):
    def __init__(self):
        super().__init__()
        self.announce(f'gorev_s16_mavi_rota_bolme: blue corner push split: (-1.60,-1.20)->{BLUE_SPLIT} '
                      f'(~30 deg, stand-off 0.42 m from the south wall) then ->(-0.45,-0.05)')

    def align_push(self, center, goal, lead, via=()):
        # gorev_s13_mavi_son_parca's straight run before the last blue turn: that segment is now number 4.
        if self.color == 'blue' and getattr(self, 'seg_index', 0) == 4 and via:
            p = self.cycle()
            tx = center[0]-TURN_BEHIND_M
            if p[0] < tx-.02 and abs(wrap(p[2])) < .35:
                d = (tx-p[0])/math.cos(p[2])
                self.announce(f'IC16 blue seg 4: straight {d:.2f} m forward, turn at x={tx:.2f}')
                self.go_to(p[0]+d*math.cos(p[2]), p[1]+d*math.sin(p[2]), tol=.02)
            via = ()
        return super().align_push(center, goal, lead, via)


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
