#!/usr/bin/env python3
"""gorev_s06_kose_yeniden_deneme: gorev_s04_hizli_nav2 (3/3 in 191.3 s) + corner pre-push retry.

iclalversion5 (faster push 0.26 / Nav2 0.75) trial, 5 Dec 18:12: RED corner
pre-push RGB check measured side=-0.046 m > 0.038 m -> RED skipped while
the robot stood right behind the red cube in the corner; Nav2 then could
not leave ('collision ahead', spin/backup failed) -> run lost. The v5 speed
changes are therefore NOT used here (Nav2 stays 0.64 m/s, cruise 0.22).

Robustness fix for the segment-1 corner (RED and BLUE):
- pre-push side tolerance 0.038 -> 0.050 m (V16's RGB steering corrects a
  few cm while pushing; it still aborts outside its 8.2 cm corridor);
- if the pre-push check still fails, the cube is not skipped: V10 corner
  staging runs once more, now planned around the cube centre the camera
  just MEASURED (the first plan used the stored centre, which is where the
  few-cm offset came from). Same planner, same guards, fresh RGB check.

v6b (18:18 trial, 2/3): BLUE corner staging found no clear stand-off from
where Nav2 stopped (V10 -0.0025 m, V8 +0.003 m; earlier runs +0.009..+0.019).
Nav2 accepts the corner observation pose within 0.10 m, so the start pose -
and with it the corner plan - varies run to run. If the corner planners find
nothing, the robot now drives (guarded, short) EXACTLY onto the route's
corner observation point, faces the cube, and plans once more, instead of
skipping the cube.
v6c (18:26 trial, 2/3 again, BLUE corner -0.040/-0.030 then -0.025/-0.015
after the exact reposition): the binding term is the turn next to the cube,
so the retry's V8 fallback now plans around a 0.60 m lead instead of 0.50 m.
"""
import math

import rclpy

import kup_itici_t10_kose_ilk_temas as v10
import gorev_s02_esnek_hizalama as ic2
from kup_itici_t03_temel_gorev import ROUTES, MissionStop
from gorev_s04_hizli_nav2 import CubePusher as IC4Pusher

v10.MAX_ALIGNMENT_SIDE = 0.050   # module global read in V10 align_push
RETRY_ARA_LEAD = 0.60            # corner retry: V8 nominal lead (limits 0.44-0.66)


class CubePusher(IC4Pusher):
    def __init__(self):
        super().__init__()
        self._ic6_retried = set()
        self._ic6_last_rgb = None
        self.announce('iclalversion6c: corner pre-push side tolerance 5.0 cm + one restage '
                      'retry (Nav2 0.64 m/s, cruise 0.22 m/s as gorev_s04_hizli_nav2)')

    def _v10_stationary_rgb(self, expected):
        result = super()._v10_stationary_rgb(expected)
        self._ic6_last_rgb = (self.color, result[0])
        return result

    def align_push(self, center, goal, lead, via=()):
        if self.color == 'green' or getattr(self, 'seg_index', 0) != 1:
            return super().align_push(center, goal, lead, via)
        try:
            return self._ic6_corner(center, goal, lead, via)
        except MissionStop as exc:
            if ('not centered at pre-contact' not in str(exc)
                    or self.color in self._ic6_retried):
                raise
            self._ic6_retried.add(self.color)
            self.stop()
            self.moving_cube = False
            measured = center
            if self._ic6_last_rgb and self._ic6_last_rgb[0] == self.color:
                measured = tuple(self._ic6_last_rgb[1])
            self.announce(f'IC6 {self.color}/1: {exc}; restaging around measured cube '
                          f'({measured[0]:.2f},{measured[1]:.2f})')
            self.centers[self.color] = measured
            return super().align_push(measured, goal, lead, via)

    def _ic6_corner(self, center, goal, lead, via):
        try:
            return super().align_push(center, goal, lead, via)
        except MissionStop as exc:
            msg = str(exc)
            key = ('pose', self.color)
            if (key in self._ic6_retried or not any(k in msg for k in (
                    'No safe V12 corner staging', 'No safe staging candidate',
                    'Unsafe to reverse'))):
                raise
            self._ic6_retried.add(key)
            x, y, _ = ROUTES[self.color][2][0][3][-1]
            self.stop()
            self.announce(f'IC6 {self.color}/1: {msg}; moving exactly to corner '
                          f'observation point ({x:.2f},{y:.2f}) and planning again')
            self.go_to(x, y, tol=.015)
            p = self.cycle()
            self.turn(math.atan2(center[1]-p[1], center[0]-p[0]), tol=.03)
            self._ic2_retried.discard((self.color, 1))   # allow the V8 fallback again
            # v6c: in the 18:26 trial the limit was the TURN next to the cube
            # (cube corner ~0.37 m from the blade corner at lead 0.495). On this
            # retry the V8 fallback plans around a 0.60 m lead (0.54-0.66 m),
            # i.e. turns farther from the cube and then drives straight in.
            old = ic2.ARA_LEAD
            ic2.ARA_LEAD = RETRY_ARA_LEAD
            try:
                return super().align_push(center, goal, lead, via)
            finally:
                ic2.ARA_LEAD = old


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
