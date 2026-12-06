#!/usr/bin/env python3
"""Close the initial GREEN alignment loop on RGB blade and push-line errors."""
import math
from dataclasses import dataclass
from statistics import median

import numpy as np
import rclpy
from rclpy.time import Time

from cube_pusher_competition_final_v3 import (
    CONTACT, HALF, ROUTES, MissionStop, arena_xy, clip, stamp, wrap,
)
from cube_pusher_competition_final_v5 import CubePusher as V5Pusher


@dataclass(frozen=True)
class Alignment:
    forward: float       # RGB cube center, base_footprint at exposure
    lateral: float       # positive left of the blade centerline
    yaw_error: float     # push direction minus robot yaw
    cross: float         # cube minus chassis, lateral to the push direction
    behind: float        # cube minus chassis, along the push direction

    @classmethod
    def from_observation(cls, xy, pose, goal):
        x, y = xy
        cx, cy = arena_xy(pose, xy)
        yaw = wrap(math.atan2(goal[1]-cy, goal[0]-cx)-pose[2])
        c, s = math.cos(yaw), math.sin(yaw)
        return cls(x, y, yaw, -x*s+y*c, x*c+y*s)

    def aligned(self):
        # Same four GREEN handoff tolerances as V5. The blade is on the
        # chassis centerline, so its lateral offset is measured directly.
        return (abs(self.cross) <= .035 and CONTACT+.025 < self.behind < 1.
                and abs(self.lateral) <= .05 and abs(self.yaw_error) <= .06)

    def residuals(self):
        return (f'line={self.cross:+.3f}m blade={self.lateral:+.3f}m '
                f'yaw={math.degrees(self.yaw_error):+.1f}deg behind={self.behind:.3f}m')


class CubePusher(V5Pusher):
    def green_strip(self):
        """V4's full-width square silhouette fit, directly in the blade frame."""
        if self.band is None or self.info is None:
            return None
        t, a, b, _ = self.band
        info = self.info
        a, b = a*info.width, b*info.width
        if not (0. <= self.sim-t <= .20 and 1 < a < b < info.width-1):
            return None
        # V4 sampled this row at a 0.12 rad depression with 0.20 rad camera pitch.
        fx = info.k[0]*(math.cos(.20)-math.tan(.12-.20)*math.sin(.20))
        lo, hi = (info.k[2]-b)/fx, (info.k[2]-a)/fx
        c, s = self.square_yaws
        left = HALF*(np.abs(s-lo*c)+np.abs(c+lo*s))
        right = HALF*(np.abs(s-hi*c)+np.abs(c+hi*s))
        depth = (left+right)/(hi-lo)
        xs, ys = .205+depth, lo*depth+left
        if xs.max() >= 1.12 or np.ptp(ys) > .05:
            return None
        return round(t*1e9), ((xs.min()+xs.max())/2, (ys.min()+ys.max())/2)

    def green_frame(self, expected):
        """Use one exposure and its own map TF. Never steer from the nominal cube pose."""
        ts = self.camera['stamp']
        ns = ts['sec']*10**9 + ts['nanosec']
        ranged = self.observations('green')
        candidates = [i for i in self.camera.get('detections', [])
                      if i.get('color') == 'green' and i.get('valid')]
        if len(candidates) > 1:
            return None
        strip = self.green_strip()
        if len(ranged) == 1 and 0. <= self.sim-ns*1e-9 <= .20:
            xy = ranged[0]['center_position_base_m']
            source = 'ranged'
            if strip and strip[0] == ns and abs(xy[1]-strip[1][1]) > .05:
                return None
        elif strip:
            ns, xy = strip
            source = 'silhouette'
        else:
            return None
        pose = self.pose(Time(nanoseconds=ns))
        if (pose is None or not all(math.isfinite(v) for v in xy) or xy[0] <= 0.
                or math.dist(arena_xy(pose, xy), expected) > .28):
            return None
        return ns, source, xy, pose

    def green_alignment(self, expected, goal):
        route = ROUTES['green'][2][0]
        route_yaw = math.atan2(goal[1]-route[0][1], goal[0]-route[0][0])
        start = self.sim
        last_seen = start
        direction = 0
        settled = None
        samples = []
        recovered = False
        last_log = -math.inf
        last_error = 'no fresh, unambiguous GREEN observation'
        while self.sim-start < 20.:
            p = self.cycle()
            frame = self.green_frame(expected)
            if frame is None:
                self.stop()
                samples.clear()
                settled = None
                if self.sim-last_seen > 1.0:
                    if recovered:
                        raise MissionStop('GREEN alignment lost RGB evidence; ' + last_error)
                    recovered = True
                    self.back_off(.08)
                    self.phase = 'GREEN alignment'
                    last_seen = self.sim
                continue
            ns, source, xy, exposure = frame
            last_seen = self.sim
            e = Alignment.from_observation(xy, exposure, goal)
            if abs(wrap(exposure[2]+e.yaw_error-route_yaw)) > .28:
                raise MissionStop('GREEN detection outside the planned push corridor')
            last_error = f'{source} {e.residuals()}'
            if self.sim-last_log >= 1.:
                self.get_logger().info('GREEN alignment ' + last_error)
                last_log = self.sim

            if e.aligned():
                self.stop()
                twist = self.odom.twist.twist
                if abs(twist.linear.x) > .018 or abs(twist.angular.z) > .05:
                    settled = None
                    samples.clear()
                    continue
                if settled is None:
                    settled = self.sim
                if ns*1e-9 <= settled:
                    continue
                if samples and (source != samples[-1][1] or ns-samples[-1][0] > 200_000_000):
                    samples.clear()
                if not samples or ns > samples[-1][0]:
                    samples.append((ns, source, xy))
                samples = samples[-3:]
                if (len(samples) < 3 or ns*1e-9-stamp(self.odom.header.stamp) > .04
                        or samples[0][0]*1e-9 > stamp(self.odom.header.stamp)):
                    continue
                points = [sample[2] for sample in samples]
                local = tuple(median(axis) for axis in zip(*points))
                if max(math.dist(q, local) for q in points) > .035:
                    continue
                # The base is stationary. Anchor the verified local measurement
                # to the current AMCL pose once, for V3's arena-frame line follower.
                final = Alignment.from_observation(local, p, goal)
                heading = wrap(p[2]+final.yaw_error)
                if final.aligned() and abs(wrap(heading-route_yaw)) <= .28:
                    self.announce('GREEN blade verified on three fresh frames: ' + final.residuals())
                    return arena_xy(p, local), heading
                continue

            settled = None
            samples.clear()
            # Correct the axle's lateral error by driving a shallow diagonal.
            # A turn alone leaves this pivot fixed. Reverse steering changes
            # sign because reversing changes the direction of lateral travel.
            axle_cross = e.cross-.05*math.sin(e.yaw_error)
            bearing = math.atan2(e.lateral, e.forward+.05)
            translate = abs(axle_cross) > .024 or not .57 < e.behind < .97
            if translate:
                if direction == 0:
                    direction = -1 if e.behind < .77 else 1
                if e.behind < .64:
                    direction = -1
                elif e.behind > .91:
                    direction = 1
                steer = e.yaw_error + direction*clip(math.atan2(axle_cross, .10), .48)
                # Keep the target in view while correcting. The next fresh
                # frame closes the loop. All commands use V4's unloaded sweep.
                steer = bearing + clip(wrap(steer-bearing), .34)
                v = direction*.16*max(0., 1.-abs(steer)/.36)
            else:
                # Aim the blade at the measured cube within the allowed push
                # heading. Turning to the route yaw alone can leave it off-blade.
                steer = e.yaw_error + clip(wrap(bearing-e.yaw_error), .04)
                v = 0.
            self.command(p, v, clip(2.7*steer, .72))
        raise MissionStop('GREEN alignment correction timed out; ' + last_error)

    def align_push(self, center, goal, lead, via=()):
        if self.color != 'green' or self.green_push_started or goal != ROUTES['green'][2][0][1]:
            return super().align_push(center, goal, lead, via)
        self.phase = 'GREEN alignment'
        self.band_enabled = True
        try:
            center, heading = self.green_alignment(center, goal)
        finally:
            self.band_enabled = False
            self.band = None
            self.stop()
        self.centers['green'] = center
        self.green_push_started = self.moving_cube = True
        end = goal[0]-CONTACT*math.cos(heading), goal[1]-CONTACT*math.sin(heading)
        return self.push_line(center, heading, end)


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
