#!/usr/bin/env python3
"""iclalversion8: iclalversion7 (3/3, 204.4 s, 5 Dec 20:05) + motion speed-ups.

Where the 204.4 s went (simulated): pushes 86.0 s (42 %), Nav2 27.8 s,
in-place turns 26.4 s, withdrawals 18.4 s, staging moves 18.4 s, RGB checks
13.5 s, departures 8.1 s. Robot stood still only 16.1 s in total.
Speed limits: max commanded 0.64 m/s and 1.18 rad/s (limits 0.8 / 1.5;
cmd_vel_guard still clamps). Average push 0.17 m/s, withdraw 0.12 m/s.

1. In-place turns (V3 turn + V8 stage_turn): same law w = k*error, cap and
   tolerance, but gain 1.9 -> 2.8 and minimum rate 0.10 -> 0.14 rad/s, so the
   last 30 degrees of each turn finish faster. Explicit caps passed by the
   callers (corner turn 0.45 rad/s) are still honoured; max 1.0 rad/s.
2. Straight guarded withdrawal: max reverse speed 0.21 -> 0.30 m/s (same
   deceleration law, same heading hold, same live guard).
3. RED/BLUE loaded cruise 0.22 -> 0.25 m/s (contact 0.105, blind 0.15 and
   V16's corridor/lost-contact aborts unchanged).
Everything else (routes, planners, Nav2 0.64 m/s, guards) = iclalversion7.
"""
import math

import rclpy

import cube_pusher_chatgpt_v13 as v13
import cube_pusher_chatgpt_v16 as v16
from cube_pusher_chatgpt_v8 import CubePusher as V8Pusher
from cube_pusher_competition_final_v3 import CubePusher as V3Pusher
from cube_pusher_competition_final_v3 import MissionStop, clip, wrap
from iclalversion7 import CubePusher as IC7Pusher

TURN_GAIN = 2.8
TURN_MIN_W = 0.14
WITHDRAW_MAX_V = 0.30
LOADED_CRUISE_MPS = 0.25

v16.LOADED_CRUISE_MPS = LOADED_CRUISE_MPS

_ORIG_V3_TURN = V3Pusher.turn
_ORIG_V8_STAGE_TURN = V8Pusher.stage_turn
v13.LOADED_RED_BLUE_SPEED_MPS = LOADED_CRUISE_MPS


def _turn(self, heading, tol=.025):
    start = self.sim
    while self.sim-start < 18.:
        p = self.cycle()
        error = wrap(heading-p[2])
        if abs(error) < tol:
            self.stop()
            return
        w = math.copysign(max(TURN_MIN_W, min(1.0, TURN_GAIN*abs(error))), error)
        self.command(p, 0., w)
    raise MissionStop('Turn did not reach heading')


def _stage_turn(self, heading, tol=.025, cap=1.0):
    self.phase = 'turn'
    start = self.sim
    while self.sim-start < 18.:
        p = self.cycle()
        error = wrap(heading-p[2])
        if abs(error) < tol:
            self.stop()
            return
        w = math.copysign(max(min(TURN_MIN_W, cap), min(cap, TURN_GAIN*abs(error))), error)
        self.command(p, 0., w)
    raise MissionStop('Staging turn did not reach heading')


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


V3Pusher.turn = _turn               # V4.turn sets the phase, then calls this
V3Pusher.back_off = _back_off       # V4/V11/V13 adjust distance, then call this
V8Pusher.stage_turn = _stage_turn


class CubePusher(IC7Pusher):
    def __init__(self):
        super().__init__()
        self.announce(f'iclalversion8: turn gain {TURN_GAIN}, min {TURN_MIN_W} rad/s; '
                      f'withdraw {WITHDRAW_MAX_V} m/s; loaded cruise {LOADED_CRUISE_MPS} m/s')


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
