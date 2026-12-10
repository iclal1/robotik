#!/usr/bin/env python3
"""gorev_s13_mavi_son_parca: gorev_s12_kose_gozlemden_tekrar + BLUE segment 3 gets the same fix RED segment 3 got in iclalversion3b.

15:53 trial (gorev_s12_kose_gozlemden_tekrar, 2/3, 206.0 s): the new corner handling worked -
blue/1 (the corner that failed at 15:48) and blue/2 were delivered. BLUE
segment 3 then failed while turning at its stand-off (1.17,-0.03): the robot
turns in place ~0.3 m from the end of wall B (x=0.90, y=-1.0..0.2) and the
guard held it on wall cells three times ('Persistent motion hold'), the one
retry hit the same spot and blue was skipped ~0.9 m from its target. The
same blue seg-3 hold is in the v7, v8 and v9 logs.

RED had exactly this problem at its seg-3 turn; iclalversion3b fixed it by
ending red segment 2 10 cm farther east and driving STRAIGHT to 0.50 m
behind the cube before turning (red seg 3 has passed in every run since).
Same fix for blue:
- blue segment 2 now ends at (1.70,-0.40) instead of (1.60,-0.40)
  (still 0.68 m from the delivered green cube);
- blue segment 3 starts with a straight drive to 0.50 m behind the cube,
  then plans its turn there, 10 cm farther from the wall B end.
Everything else is gorev_s12_kose_gozlemden_tekrar; all live guards unchanged.
"""
import math

import rclpy

from kup_itici_t03_temel_gorev import ROUTES, MissionStop, wrap
from gorev_s12_kose_gozlemden_tekrar import CubePusher as IC12Pusher

BLUE_SEG2_END = (1.70, -0.40)
TURN_BEHIND_M = 0.50
_blue = ROUTES['blue'][2]
if _blue[1][1] == (1.60, -0.40):
    _blue[1] = (_blue[1][0], BLUE_SEG2_END, *_blue[1][2:])
    _blue[2] = (BLUE_SEG2_END, _blue[2][1], _blue[2][2], _blue[2][3],
                [(BLUE_SEG2_END[0]-TURN_BEHIND_M, BLUE_SEG2_END[1])])


class CubePusher(IC12Pusher):
    def __init__(self):
        super().__init__()
        self.announce(f'gorev_s13_mavi_son_parca: blue seg 2 ends at {BLUE_SEG2_END}; blue seg 3 drives '
                      f'straight to {TURN_BEHIND_M:.2f} m behind the cube before turning')

    def align_push(self, center, goal, lead, via=()):
        if self.color == 'blue' and getattr(self, 'seg_index', 0) == 3 and via:
            p = self.cycle()
            tx = center[0]-TURN_BEHIND_M
            if p[0] < tx-.02 and abs(wrap(p[2])) < .35:
                d = (tx-p[0])/math.cos(p[2])
                self.announce(f'IC13 blue seg 3: straight {d:.2f} m forward, turn at '
                              f'x={tx:.2f} ({TURN_BEHIND_M:.2f} m behind cube), no via')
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
