#!/usr/bin/env python3
"""iclalversion14: iclalversion13 + retries after a 'Persistent motion hold' really start fresh.

22:01 trial (iclalversion13 from a fresh clone of main, Gazebo+RViz open,
RTF 0.37): BLUE corner planning had only +0.4 mm slack, the V8 fallback
staging was held on wall cells and raised 'Persistent motion hold'.
iclalversion12 then started its retry ('back to corner observation point')
but the cube was skipped 0.2 s later without the robot moving.

Cause: the hold timer `self.hold` (cube_pusher_competition_final_v4.command)
is set when a command is blocked and cleared only by the next UNBLOCKED
command. When 1.5 s of hold raises MissionStop, the timer is left running,
so the first blocked cycle of ANY retry (iclalversion2 RETRY_ON,
iclalversion7, iclalversion12) is already "older than 1.5 s" and raises
again at once. The same instant failure is visible after 'IC2 blue/3 retry
after: Persistent motion hold' in the 15:53 log. So every hold retry in the
chain could never actually run.

Fix: when command() raises 'Persistent motion hold', the timer is cleared
before the exception leaves, so the retry gets its own full 1.5 s of
guarded holding. The hold limit itself, the guard and every retry counter
are unchanged (retries stay bounded).
"""
import rclpy

from cube_pusher_competition_final_v3 import MissionStop
from iclalversion13 import CubePusher as IC13Pusher


class CubePusher(IC13Pusher):
    def __init__(self):
        super().__init__()
        self.announce('iclalversion14: a retry after a persistent motion hold starts with a fresh '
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
