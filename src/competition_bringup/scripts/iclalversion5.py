#!/usr/bin/env python3
"""iclalversion5: iclalversion4 (3/3 in 191.3 s, 5 Dec 18:06) + two speed-ups.

191 s breakdown: RED/BLUE pushes ~68 s at ~0.17 m/s average (cruise 0.22),
GREEN push 16.6 s, Nav2 legs ~27 s at ~0.47 m/s average (desired 0.64).
1. RED/BLUE loaded cruise (camera sees the cube on the blade) 0.22 -> 0.26
   m/s; GREEN already pushes at 0.23-0.32 m/s with the same blade.
   Contact (0.105) and blind (0.15) speeds, RGB steering, 8.2 cm corridor
   abort and lost-contact checks unchanged.
2. Nav2 RPP desired_linear_vel 0.64 -> 0.75 m/s (limit 0.8; cmd_vel_guard
   still clamps 0.8 m/s / 1.5 rad/s) -- set in the iclalversion5 launch file.
Routes, staging planners, corner/turn logic and every guard: unchanged.
"""
import rclpy

import cube_pusher_chatgpt_v13 as v13
import cube_pusher_chatgpt_v16 as v16
from cube_pusher_competition_final_v3 import MissionStop
from iclalversion4 import CubePusher as IC4Pusher

LOADED_CRUISE_MPS = 0.26

v16.LOADED_CRUISE_MPS = LOADED_CRUISE_MPS
v13.LOADED_RED_BLUE_SPEED_MPS = LOADED_CRUISE_MPS


class CubePusher(IC4Pusher):
    def __init__(self):
        super().__init__()
        self.announce(f'iclalversion5: RED/BLUE loaded cruise {LOADED_CRUISE_MPS:.2f} m/s, '
                      'Nav2 desired 0.75 m/s')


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
