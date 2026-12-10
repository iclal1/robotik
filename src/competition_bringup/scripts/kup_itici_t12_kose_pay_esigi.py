#!/usr/bin/env python3
"""V12: resolve the V11 pre-contact planner boundary rejection.

V11 simulation evidence: GREEN 1/3 verified, RED Nav2 completed; no push was
attempted because V10's geometric precheck rejected every candidate with
best reported extra clearance +0.020 m. V10 requires >= 0.020 m, yet formats
the score to 3 decimals, so a score slightly below 0.020 rounds up to 0.020.

This changes ONLY the *planning* acceptance threshold. It does not touch the
live LiDAR/map/cube swept-footprint check in V4, the /cmd_vel guard or estop.
The 12 mm minimum still means positive EXTRA slack beyond the modeled
inflation/braking margin. If the live guard vetoes any turn or translation,
that motion still stops and the mission must not push blindly.

V6 GREEN, the seven source routes, V11 bounded in-segment recovery, RGB
measurement, ROS2 launch, speed limits and watchdogs remain intact.

NOT tested in Gazebo. No 3/3 or completion-time guarantee.
"""
import math

import rclpy

from kup_itici_t03_temel_gorev import MissionStop, wrap
from kup_itici_t08_kose_yerlesme import sweep_slack, turn_slack
from kup_itici_t10_kose_ilk_temas import LEADS, ROTATION_CAP, stand_off_point
from kup_itici_t11_baslangica_donmeden import CubePusher as V11Pusher

# The V8 planner already used a minimum of 12 mm of extra clearance beyond
# footprint, static map, uncertainty and braking margins. V10/V11 used 20 mm.
# This is not a physical footprint reduction and does not bypass the guard.
V12_MIN_EXTRA_SLACK_M = 0.012


class CubePusher(V11Pusher):
    def __init__(self):
        super().__init__()
        self.get_logger().info(
            'V12: V11 GREEN and in-segment retries unchanged; '
            'corner planner accepts >=12 mm EXTRA predicted slack; '
            'real collision guard remains authoritative')

    def _v10_choose(self, pose, cube, goal):
        """Same V10 geometric prescreen, but rank by actual positive clearance.

        Never choose a negative- or zero-slack candidate. All motion after this
        coarse prescreen is still vetted against *live* LiDAR, map and cubes.
        """
        h = math.atan2(goal[1] - cube[1], goal[0] - cube[0])
        obstacles = self._v10_scene(pose, cube)
        options = []
        for lead in LEADS:
            target = stand_off_point(cube, goal, lead)
            bearing = math.atan2(target[1] - pose[1], target[0] - pose[0])
            distance = math.dist(pose[:2], target)
            direction = 1. if math.cos(wrap(bearing - pose[2])) >= 0. else -1.
            arrival_yaw = bearing if direction > 0 else wrap(bearing + math.pi)
            final = sweep_slack((target[0], target[1], h), 0., 0., obstacles)
            axle = (target[0] - .05 * math.cos(arrival_yaw),
                    target[1] - .05 * math.sin(arrival_yaw))
            turn = turn_slack(axle, arrival_yaw, h, obstacles, ROTATION_CAP)
            path = math.inf
            steps = max(4, int(distance/.055))
            for k in range(1, steps + 1):
                x = pose[0] + (target[0] - pose[0]) * k/steps
                y = pose[1] + (target[1] - pose[1]) * k/steps
                path = min(path, sweep_slack((x, y, arrival_yaw),
                                             .07 * direction, 0., obstacles))
            score = min(final, turn, path)
            options.append((score, lead, target, final, turn, path))

        finite = [o for o in options if all(math.isfinite(v) for v in
                  (o[0], o[3], o[4], o[5]))]
        good = [o for o in finite if o[0] >= V12_MIN_EXTRA_SLACK_M]
        if not good:
            best = max(finite or options, key=lambda item: item[0])
            raise MissionStop(
                f'No safe V12 corner staging for {self.color}: '
                f'best EXTRA predicted clearance {best[0]:+.5f}m '
                f'(requires >= {V12_MIN_EXTRA_SLACK_M:.3f}m)')

        # Use the actual widest predicted margin. For nearly equal scores,
        # favor a shorter lead (less near the upper/lower arena walls).
        chosen = max(good, key=lambda o: (o[0], -o[1]))
        if chosen[0] < .020:
            self.announce(
                f'{self.color} V12 conservative boundary case: '
                f'predicted EXTRA clearance {chosen[0]:+.5f}m; '
                'proceeding only under the unchanged live collision guard')
        self.announce(
            f'{self.color} V12 corner staging: lead={chosen[1]:.3f}m, '
            f'extra_slack={chosen[0]:+.5f}m, '
            f'final={chosen[3]:+.5f}m, turn={chosen[4]:+.5f}m, '
            f'path={chosen[5]:+.5f}m')
        return chosen[2], h


def main():
    rclpy.init()
    node = CubePusher()
    try:
        node.run()
    except MissionStop as exc:
        node.stop()
        node.announce('Mission stopped: ' + str(exc))
        return 1
    except KeyboardInterrupt:
        pass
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
