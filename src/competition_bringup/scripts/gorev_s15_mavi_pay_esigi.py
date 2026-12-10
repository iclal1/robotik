#!/usr/bin/env python3
"""gorev_s15_mavi_pay_esigi: gorev_s14_bekleme_sayaci + BLUE corner planner accepts the modelled margin itself (>= -5 mm extra).

Every remaining skip on 6 Dec (gorev_s04_hizli_nav2 15:43, 11 15:05, 13 16:10, 14 22:15)
is the same BLUE corner sequence:
  V12 corner planner: best EXTRA clearance +0.0002 / +0.0004 / +0.0013 /
      +0.0036 / +0.0038 / -0.0032 / -0.0037 m, but requires >= +0.005 m
  -> V8 fallback planner finds no candidate (it is worse in this corner)
  -> V8 tries a reverse escape -> 'Unsafe to reverse: robot not facing the wall'
  -> gorev_s06_kose_yeniden_deneme and 12 retry from the SAME observation point -> identical
     geometry, identical refusal -> blue skipped.
In the successful runs the V12 value was +0.0056 / +0.0156 / +0.0170 m, i.e.
the corner is not unsafe, the extra-clearance threshold is simply a few mm too
strict for this one corner, so the robot falls into the weaker fallback.

"EXTRA" clearance is measured BEYOND every modelled safety margin (footprint,
blade, braking sweep). For blue segment 1 only, the V12 corner planner now
accepts >= -0.005 m extra, i.e. it may use up to 5 mm of the modelled margin
instead of keeping 5 mm on top of it. All live guards (LiDAR, map cells,
camera, cube centres, cmd_vel_guard) still stop the robot if the real
clearance is short, and gorev_s14_bekleme_sayaci makes the hold retries work.
Red and all other segments keep +0.005 m.
"""
import rclpy

import kup_itici_t12_kose_pay_esigi as v12
from kup_itici_t03_temel_gorev import MissionStop
from gorev_s14_bekleme_sayaci import CubePusher as IC14Pusher

BLUE_CORNER_MIN_EXTRA_M = -0.005


class CubePusher(IC14Pusher):
    def __init__(self):
        super().__init__()
        self.announce(f'gorev_s15_mavi_pay_esigi: blue corner planner accepts >= {BLUE_CORNER_MIN_EXTRA_M*1000:+.0f} mm '
                      'extra clearance (red/other segments unchanged); live guards unchanged')

    def align_push(self, center, goal, lead, via=()):
        if self.color != 'blue' or getattr(self, 'seg_index', 0) != 1:
            return super().align_push(center, goal, lead, via)
        old = v12.V12_MIN_EXTRA_SLACK_M
        v12.V12_MIN_EXTRA_SLACK_M = BLUE_CORNER_MIN_EXTRA_M
        try:
            return super().align_push(center, goal, lead, via)
        finally:
            v12.V12_MIN_EXTRA_SLACK_M = old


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
