#!/usr/bin/env python3
"""gorev_s12_kose_gozlemden_tekrar: gorev_s11_ilerlemesiz_itme + blue/red corner (segment 1) fixes from the 6 Dec 15:48 trial.

15:48 trial (gorev_s11_ilerlemesiz_itme, 2/3, 150.8 s): green and all three red segments
were fine (red done at 117.9 s). BLUE corner pre-push check measured
side=+0.054 m against the 0.050 m limit (blade -0.041 m). gorev_s06_kose_yeniden_deneme's
restage then planned again from the pre-push pose, i.e. right next to the
cube in the corner; its turn in place ran into the wall cells
('Persistent motion hold: occupied/unknown map cell') and blue was skipped.
The blue corner (-1.6, -1.2) is the known weak point of this chain.

Fix A: corner pre-push tolerance side 0.050 -> 0.065 m, blade 0.044 -> 0.055 m.
   V16's RGB-steered push corrects a few cm while pushing and still stops at
   its unchanged 8.2 cm corridor; gorev_s11_ilerlemesiz_itme then rejoins once instead of
   skipping. (Both failures seen today were 4-16 mm outside the old limits.)
Fix B: if the corner still fails (not centered / persistent hold / no safe
   staging / unsafe reverse), the robot does NOT replan from where it stands.
   It drives back exactly to the route's corner observation point (where Nav2
   left it, with free space around it), faces the cube's measured centre and
   plans once more with the 0.60 m corner lead (iclalversion6c's wider turn).
   Once per cube; all live guards unchanged.
"""
import math

import rclpy

import kup_itici_t10_kose_ilk_temas as v10
import gorev_s02_esnek_hizalama as ic2
from kup_itici_t03_temel_gorev import MissionStop, ROUTES
from gorev_s11_ilerlemesiz_itme import CubePusher as IC11Pusher

v10.MAX_ALIGNMENT_SIDE = 0.065
v10.MAX_BLADE_SIDE = 0.055
CORNER_RETRY_LEAD = 0.60
FATAL = ('Emergency stop', 'Simulation clock', 'arena limit', 'timed task expired', 'clock reset',
         'Startup timed out', 'Missing or stale')
RECOVER = ('not centered at pre-contact', 'Persistent motion hold', 'No safe',
           'Unsafe to reverse')


class CubePusher(IC11Pusher):
    def __init__(self):
        super().__init__()
        self._ic12_done = set()
        self.announce('gorev_s12_kose_gozlemden_tekrar: corner tolerance side 6.5 cm / blade 5.5 cm; a failed corner '
                      'returns to its observation point and plans once more (0.60 m lead)')

    def align_push(self, center, goal, lead, via=()):
        if self.color == 'green' or getattr(self, 'seg_index', 0) != 1:
            return super().align_push(center, goal, lead, via)
        # gorev_s06_kose_yeniden_deneme's own 'not centered' restage replans from the pre-push
        # pose next to the cube (that is what jammed at 15:48); Fix B replaces it.
        self._ic6_retried.add(self.color)
        try:
            return super().align_push(center, goal, lead, via)
        except MissionStop as exc:
            msg = str(exc)
            if (self.color in self._ic12_done or any(k in msg for k in FATAL)
                    or not any(k in msg for k in RECOVER)):
                raise
            self._ic12_done.add(self.color)
            self.stop()
            self.moving_cube = False
            measured = tuple(self.centers.get(self.color, center))
            x, y, _ = ROUTES[self.color][2][0][3][-1]
            self.announce(f'IC12 {self.color}/1: {msg[:80]}; back to corner observation point '
                          f'({x:.2f},{y:.2f}), facing measured cube ({measured[0]:.2f},{measured[1]:.2f})')
            self.go_to(x, y, tol=.03)
            p = self.cycle()
            self.turn(math.atan2(measured[1]-p[1], measured[0]-p[0]), tol=.03)
            self._ic2_retried.discard((self.color, 1))
            old = ic2.ARA_LEAD
            ic2.ARA_LEAD = CORNER_RETRY_LEAD
            try:
                return super().align_push(measured, goal, lead, via)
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
