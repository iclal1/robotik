#!/usr/bin/env python3
"""gorev_s17_teslim: gorev_s16_mavi_rota_bolme (6/6, 200.5-232.5 s) + two of iclalversion8's speed changes.

Where the 6 gorev_s16_mavi_rota_bolme runs spend their time (sim s, typical run):
  green 31-36, red 76-107, blue 86-103; the eight guarded pushes alone take
  ~82 s, the post-push withdrawals ~2-3 s each.
Two changes from iclalversion8 (5 Dec, 3/3) that iclalversion9 also kept,
WITHOUT iclalversion8's faster turn gain (that one made v8 slower):
  - RED/BLUE loaded cruise 0.22 -> 0.25 m/s (contact 0.105 and blind push
    speeds unchanged; V16 RGB steering and its 8.2 cm corridor unchanged;
    cmd_vel_guard still clamps);
  - straight guarded withdrawal max reverse speed 0.21 -> 0.30 m/s.
Expected gain ~8-10 s. Everything else is gorev_s16_mavi_rota_bolme.
"""
import math

import rclpy

import kup_itici_t13_olculen_kupe_devam as v13
import kup_itici_t16_surekli_itme as v16
from kup_itici_t03_temel_gorev import CubePusher as V3Pusher
from kup_itici_t03_temel_gorev import MissionStop, clip, wrap
from gorev_s16_mavi_rota_bolme import CubePusher as IC16Pusher

LOADED_CRUISE_MPS = 0.25
WITHDRAW_MAX_V = 0.30
v16.LOADED_CRUISE_MPS = LOADED_CRUISE_MPS
v13.LOADED_RED_BLUE_SPEED_MPS = LOADED_CRUISE_MPS


def _back_off(self, distance=.25, departure=False):
    start = self.sim
    x, y, yaw = self.cycle()
    while self.sim-start < 9.:
        p = self.cycle()
        left = distance + (p[0]-x)*math.cos(yaw) + (p[1]-y)*math.sin(yaw)
        if left <= .004:
            self.stop()
            return
        self.command(p, -min(WITHDRAW_MAX_V, .95*left+.04), clip(1.5*wrap(yaw-p[2]), .22),
                     contact='withdraw')
        if departure and self.hold is not None:
            self.stop()
            return
    raise MissionStop('Withdrawal did not reach observation distance')


V3Pusher.back_off = _back_off   # V4/V11/V13 adjust distance and phase, then call this


class CubePusher(IC16Pusher):
    def __init__(self):
        super().__init__()
        self.announce(f'gorev_s17_teslim: red/blue loaded cruise {LOADED_CRUISE_MPS} m/s, '
                      f'withdrawal {WITHDRAW_MAX_V} m/s (iclalversion8 values, turns unchanged)')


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
