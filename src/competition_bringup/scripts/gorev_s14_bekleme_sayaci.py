#!/usr/bin/env python3
"""gorev_s14_bekleme_sayaci: gorev_s13_mavi_son_parca + retries after a 'Persistent motion hold' really start fresh.

22:01 trial (gorev_s13_mavi_son_parca from a fresh clone of main, Gazebo+RViz open,
RTF 0.37): BLUE corner planning had only +0.4 mm slack, the V8 fallback
staging was held on wall cells and raised 'Persistent motion hold'.
gorev_s12_kose_gozlemden_tekrar then started its retry ('back to corner observation point')
but the cube was skipped 0.2 s later without the robot moving.

Cause: the hold timer `self.hold` (kup_itici_t04_rgb_dogrulama.command)
is set when a command is blocked and cleared only by the next UNBLOCKED
command. When 1.5 s of hold raises MissionStop, the timer is left running,
so the first blocked cycle of ANY retry (gorev_s02_esnek_hizalama RETRY_ON,
gorev_s07_teslim_edilen_kup_filtresi, gorev_s12_kose_gozlemden_tekrar) is already "older than 1.5 s" and raises
again at once. The same instant failure is visible after 'IC2 blue/3 retry
after: Persistent motion hold' in the 15:53 log. So every hold retry in the
chain could never actually run.

Fix: when command() raises 'Persistent motion hold', the timer is cleared
before the exception leaves, so the retry gets its own full 1.5 s of
guarded holding. The hold limit itself, the guard and every retry counter
are unchanged (retries stay bounded).
"""
import rclpy

from kup_itici_t03_temel_gorev import MissionStop
from gorev_s13_mavi_son_parca import CubePusher as IC13Pusher


class CubePusher(IC13Pusher):
    def __init__(self):
        super().__init__()
        self.announce('gorev_s14_bekleme_sayaci: a retry after a persistent motion hold starts with a fresh '
                      '1.5 s hold timer (was left running, so retries failed at once)')

    def command(self, pose, v, w, contact=None):
        try:
            return super().command(pose, v, w, contact)
        except MissionStop as exc:
            if str(exc).startswith('Persistent motion hold'):
                self.hold = None
            raise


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
