#!/usr/bin/env python3
"""gorev_s04_hizli_nav2: iclalversion3b (3/3 in 213.2 s, 5 Dec 17:55) + three time savers.

Where the 213 s went (sim): pushes ~89 s, Nav2 ~28 s, in-place turns ~27 s,
staging moves ~25 s, 0.35 m withdrawals ~18 s, standing still only ~16 s.

1. Camera hold on a FAR, not-yet-handled cube colour (red seg 3: ~12 s lost
   to 'unresolved blue RGB ... clipped' while the real blue cube was >3 m
   away; the blue floor target is the likely cause). Like gorev_s02_esnek_hizalama's
   fix for delivered cubes: an unrangeable silhouette of another colour is
   ignored when that cube's stored centre is > 1.0 m from the robot. Stored
   centre + LiDAR still treat the real cube as an obstacle.
2. RED/BLUE loaded push while the camera momentarily cannot see the cube
   ('blind' bridge, still LiDAR/odometry bounded by V16): 0.105 -> 0.15 m/s.
3. RED/BLUE corner (segment 1) final in-place turn command cap 0.30 -> 0.45
   rad/s (limit 1.5). The corner PLANNER still scores clearance with its own
   0.30 copy, and the live swept-footprint guard checks every command.
GREEN, Nav2 parameters, routes and all other guards: unchanged.
"""
import math

import rclpy

import kup_itici_t10_kose_ilk_temas as v10
import kup_itici_t16_surekli_itme as v16
from kup_itici_t03_temel_gorev import MissionStop
from gorev_s03_hizli_yuklu_itme import CubePusher as IC3Pusher

FAR_OTHER_CUBE_M = 1.0
BLIND_MPS = 0.15
CORNER_TURN_CAP = 0.45

v16.LOADED_BLIND_MPS = BLIND_MPS        # module global read in V16 push_line
v10.ROTATION_CAP = CORNER_TURN_CAP      # V10 align_push stage_turn cap only


class CubePusher(IC3Pusher):
    def __init__(self):
        super().__init__()
        self.announce(f'gorev_s04_hizli_nav2: far-cube silhouette filter >{FAR_OTHER_CUBE_M} m, '
                      f'blind push {BLIND_MPS} m/s, corner turn {CORNER_TURN_CAP} rad/s')

    def blocking_obstacle(self, pose, v, w, contact):
        result = super().blocking_obstacle(pose, v, w, contact)
        hidden = set()
        while result and result.startswith('unresolved '):
            color = result.split()[1]
            center = self.centers.get(color)
            if (color == self.color or color in hidden or center is None
                    or math.dist(pose[:2], center) <= FAR_OTHER_CUBE_M):
                break
            hidden.add(color)
            saved = self.camera
            self.camera = dict(saved)
            self.camera['detections'] = [d for d in saved.get('detections', [])
                                         if d.get('color') not in hidden]
            try:
                result = super().blocking_obstacle(pose, v, w, contact)
            finally:
                self.camera = saved
        return result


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
