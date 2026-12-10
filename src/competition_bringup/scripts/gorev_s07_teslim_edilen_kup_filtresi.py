#!/usr/bin/env python3
"""gorev_s07_teslim_edilen_kup_filtresi: iclalversion6c + delivered-cube camera filter + hold retry.

19:46 trial (v6c, 1/3) and its video:
- RED segment 3: while turning at its stand-off (1.51,-0.52) the camera
  RANGED the already delivered GREEN cube ~23 cm from where it really is
  (2.08 vs 2.31 m) -> 'Persistent motion hold: green ranged RGB cube'
  -> red skipped. gorev_s02_esnek_hizalama only ignored the *unresolved* silhouette of
  a delivered cube; a wrong *ranged* estimate still blocked.
- BLUE segment 3 then had to stage next to the left-behind red cube, chose
  a tight reverse approach (+0.014 m) and got wedged at the wall B end.
Fix 1: camera detections (ranged or not) of DELIVERED cubes are not used by
  the motion guard at all. The delivered cube is still an obstacle through
  its stored RGB centre and the LiDAR scan, which see the real cube.
Fix 2: a red/blue staging that ends in 'Persistent motion hold' gets the same
  single straight-in retry as the other staging failures (gorev_s02_esnek_hizalama).
"""
import rclpy

import gorev_s02_esnek_hizalama as ic2
from kup_itici_t03_temel_gorev import MissionStop
from gorev_s06_kose_yeniden_deneme import CubePusher as IC6Pusher

if 'Persistent motion hold' not in ic2.RETRY_ON:
    ic2.RETRY_ON = ic2.RETRY_ON + ('Persistent motion hold',)


class CubePusher(IC6Pusher):
    def __init__(self):
        super().__init__()
        self.announce('gorev_s07_teslim_edilen_kup_filtresi: delivered cubes guarded by stored centre + LiDAR only '
                      '(camera ignored); persistent hold -> one restaging retry')

    def blocking_obstacle(self, pose, v, w, contact):
        skip = {c for c in self.delivered if c != self.color}
        if not skip or not self.camera:
            return super().blocking_obstacle(pose, v, w, contact)
        saved = self.camera
        self.camera = dict(saved)
        self.camera['detections'] = [d for d in saved.get('detections', [])
                                     if d.get('color') not in skip]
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
