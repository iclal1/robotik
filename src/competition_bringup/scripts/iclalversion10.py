#!/usr/bin/env python3
"""iclalversion10: iclalversion9 + own-cube clipped-silhouette fix at segment starts.

Failure seen at 20:33 (iclalversion9, 2/3): at the start of blue segment 3 the
robot stands ~0.45 m behind the blue cube it has just pushed and verified.
While it turns in place the camera sees that same cube cut off at the image
edge ('unresolved blue RGB contact_or_outline_clipped'). The guard cannot
range a clipped outline, so it holds; after 1.5 s that is a 'Persistent motion
hold', the one retry hits the same view, and blue is skipped. The same hold
appears at blue seg 3 in the v7 and v8 logs too; it only passed there because
the robot happened to turn the other way.

Fix: during red/blue staging or turning for segment 2 or later, an
unresolved silhouette of the CURRENT cube is ignored when the robot base is at
least 0.30 m from that cube's stored centre. The cube itself stays a guarded
obstacle through that stored centre (measured by RGB after the previous push)
plus LiDAR and the map; only its unrangeable camera outline is dropped. Every
other cube, ranged detections of this cube, and all other guards are unchanged.
"""
import math

import rclpy

from cube_pusher_competition_final_v3 import MissionStop
from iclalversion9 import CubePusher as IC9Pusher

OWN_CLIPPED_MIN_DIST_M = 0.30


class CubePusher(IC9Pusher):
    def __init__(self):
        super().__init__()
        self.announce('iclalversion10: own-cube clipped outline ignored while staging/turning '
                      f'for segment >=2 when >= {OWN_CLIPPED_MIN_DIST_M:.2f} m from its stored centre')

    def blocking_obstacle(self, pose, v, w, contact):
        result = super().blocking_obstacle(pose, v, w, contact)
        if not (result and result.startswith(f'unresolved {self.color} RGB')):
            return result
        center = self.centers.get(self.color)
        if (self.color == 'green' or contact or center is None
                or getattr(self, 'seg_index', 0) < 2
                or getattr(self, 'phase', '') not in ('staging', 'turn')
                or math.dist(pose[:2], center[:2]) < OWN_CLIPPED_MIN_DIST_M):
            return result
        saved = self.camera
        self.camera = dict(saved)
        self.camera['detections'] = [
            d for d in saved.get('detections', [])
            if not (d.get('color') == self.color and not d.get('valid'))]
        try:
            return super().blocking_obstacle(pose, v, w, contact)
        finally:
            self.camera = saved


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
