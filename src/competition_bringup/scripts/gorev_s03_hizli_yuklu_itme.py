#!/usr/bin/env python3
"""gorev_s03_hizli_yuklu_itme: gorev_s02_esnek_hizalama (3/3 in 226.4 s, 5 Dec 17:37) + faster loaded push
+ (v3b) red segment-2 end moved 10 cm east.

17:46 trial (v3a): pushes were ~2-3 s faster each, but RED seg 3 again found
no safe turn at x=1.10 (pivot -0.009 m; +0.007 in the 3/3 run). The robot
turns there between the wall B end and the red cube, so a few mm of AMCL/
LiDAR noise decides. The red cube left at (1.6,-0.1) then also blocked the
BLUE seg-3 stand-off (turn -0.050 m) -> 1/3.
Fix: red segment 2 now ends at (1.70,-0.10) instead of (1.60,-0.10), so the
robot makes its seg-3 turn at x~1.20, 10 cm farther from the wall B end,
with the same 0.50 m to the cube. Seg 3 is then (1.70,-0.10)->(2.35,1.20),
still >0.5 m from the delivered green cube. Blue's route is unchanged.

Timing of the 3/3 trial: RED/BLUE V16 pushes ran at ~0.14-0.15 m/s on
average (cruise 0.17 m/s, V13 cap 0.18 m/s), about 79 s of the 226 s. GREEN
pushes at ~0.26 m/s with no problem. Here only the RED/BLUE loaded CRUISE
speed (camera sees the cube on the blade) is raised to 0.22 m/s; the initial
contact speed (0.105) and the blind speed (0.105) are unchanged, as are
V16's RGB steering, 8.2 cm corridor abort, lost-contact checks, the live
LiDAR/map/camera guard and cmd_vel_guard (0.8 m/s / 1.5 rad/s limits).
gorev_s02_esnek_hizalama stays unchanged as the tested fallback.
"""
import math

import rclpy

import kup_itici_t13_olculen_kupe_devam as v13
import kup_itici_t16_surekli_itme as v16
from kup_itici_t03_temel_gorev import ROUTES, MissionStop, wrap
from gorev_s02_esnek_hizalama import CubePusher as IC2Pusher

LOADED_CRUISE_MPS = 0.22

v16.LOADED_CRUISE_MPS = LOADED_CRUISE_MPS          # read as module global in push_line
v13.LOADED_RED_BLUE_SPEED_MPS = LOADED_CRUISE_MPS  # V13 cap in command()

RED_SEG2_END = (1.70, -0.10)
TURN_BEHIND_M = 0.50
_red = ROUTES['red'][2]
if _red[1][1] == (1.60, -0.10):
    _red[1] = (_red[1][0], RED_SEG2_END, *_red[1][2:])
    _red[2] = (RED_SEG2_END, _red[2][1], _red[2][2], _red[2][3],
               [(RED_SEG2_END[0]-TURN_BEHIND_M, RED_SEG2_END[1])])


class CubePusher(IC2Pusher):
    def __init__(self):
        super().__init__()
        self.announce(f'iclalversion3b: RED/BLUE loaded cruise {LOADED_CRUISE_MPS:.2f} m/s; '
                      f'red seg 2 ends at {RED_SEG2_END}')

    def align_push(self, center, goal, lead, via=()):
        if self.color == 'red' and getattr(self, 'seg_index', 0) == 3 and via:
            # Drive STRAIGHT (no turn) to 0.50 m behind the cube, then plan the
            # turn there; the route via point is not used as a turn point.
            p = self.cycle()
            tx = center[0]-TURN_BEHIND_M
            if p[0] < tx-.02 and abs(wrap(p[2])) < .35:
                d = (tx-p[0])/math.cos(p[2])
                self.announce(f'IC3 red seg 3: straight {d:.2f} m forward, turn at '
                              f'x={tx:.2f} (0.50 m behind cube), no via')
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
