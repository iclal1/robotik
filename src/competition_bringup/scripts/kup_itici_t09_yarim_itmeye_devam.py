#!/usr/bin/env python3
"""kup_itici_t09: retain the successful V8 GREEN and RED staging, safely resume
partially completed RED/BLUE push segments after fresh RGB confirmation.

Observed V8 problem: RED segment 1 stopped, withdrew, and raised
'endpoint unconfirmed' at an estimated cube pose (-1.415, 0.705), while the
planned intermediate endpoint was (-0.400, -0.050). That is a genuine large
remaining distance; it must NEVER be declared delivered by tolerance changes.

We intercept only non-GREEN *endpoint unconfirmed* failures, safely stop, take
several independent camera measurements of the same coloured cube, verify it
made forward progress and remained near the intended corridor, then re-enter
V8's existing guarded segment/alignment/push sequence from the observed cube
position. At most two recoveries per segment. All other failures propagate.

This controller requires the already-installed kup_itici_t08, V6 and V3 Python
modules. No bypass of the velocity guard, collision guard, or RGB verification.
Real-world ROS/Gazebo compatibility and 3/3 delivery remain untested.
"""
import math
import statistics
import time

import rclpy
from vision_msgs.msg import Detection3DArray

from kup_itici_t03_temel_gorev import MissionStop
from kup_itici_t08_kose_yerlesme import CubePusher as V8Pusher

RECOVERY_LIMIT = 2
OBS_WINDOW_S = 3.5
OBS_N = 3
OBS_MIN_CONFIDENCE = 0.62
OBS_MAX_SIGMA_M = 0.16
OBS_MAX_SPREAD_M = 0.14
MAX_CROSS_TRACK_M = 0.33
MIN_PROGRESS_M = 0.055
MAX_RELOCALIZE_JUMP_M = 1.2


def route_metrics(start, end, measured):
    """Return progress, signed cross-track, remaining projection and route length."""
    dx, dy = float(end[0])-float(start[0]), float(end[1])-float(start[1])
    length = math.hypot(dx, dy)
    if length <= 0.1:
        raise MissionStop('Invalid short segment: cannot safely resume')
    ux, uy = dx/length, dy/length
    mx, my = float(measured[0])-float(start[0]), float(measured[1])-float(start[1])
    along = mx*ux + my*uy
    cross = -mx*uy + my*ux
    return along, cross, length-along, length


def candidate_recovery(original_start, current_start, target, observed):
    """Check meaningful progression and reject off-route or backwards measurements.

    Reject a wild camera jump, a cube behind the previous start, or a cube far
    from the original segment corridor. None of these imply safe pushing.
    """
    along, cross, remaining, length = route_metrics(original_start, target, observed)
    recent, _, _, _ = route_metrics(current_start, target, observed)
    jump = math.dist(observed, current_start)
    if not (all(math.isfinite(v) for v in (along, cross, remaining, recent, jump))):
        return False, 'non-finite geometry'
    if abs(cross) > MAX_CROSS_TRACK_M:
        return False, f'off-route cube (cross-track {cross:+.3f}m)'
    if recent < MIN_PROGRESS_M:
        return False, f'no verified forward progress from last contact ({recent:.3f}m)'
    if jump > MAX_RELOCALIZE_JUMP_M:
        return False, f'camera pose jumped {jump:.3f}m'
    if along < -0.05 or along > length+0.20:
        return False, f'cube projected outside segment: {along:.3f}m / {length:.3f}m'
    if remaining < 0.08:
        # This should instead be handled by the original endpoint/containment
        # verifier. We MUST NOT forge a segment-complete result here.
        return False, 'cube already near endpoint; original endpoint verification required'
    return True, (along, cross, remaining)


def robust_camera_center(samples):
    """Combine stationary, distinct-frame metric RGB observations.

    Samples are (x, y, sigma). Require a bounded spread; return conservative
    uncertainty rather than averaging inconsistent detections into a fake pose.
    """
    if len(samples) < OBS_N:
        raise MissionStop('RGB reacquisition: fewer than 3 distinct valid images')
    x = statistics.median(o[0] for o in samples)
    y = statistics.median(o[1] for o in samples)
    spread = max(math.hypot(o[0]-x, o[1]-y) for o in samples)
    sigma = max(o[2] for o in samples)
    if spread > OBS_MAX_SPREAD_M:
        raise MissionStop(f'RGB reacquisition inconsistent: spread {spread:.3f}m')
    return (x, y), (spread+sigma)


class CubePusher(V8Pusher):
    def __init__(self):
        super().__init__()
        self._v9_rgb_frames = []
        self._v9_frame_ids = set()
        self._v9_collect_after = float('inf')
        self._v9_recoveries = 0
        self.create_subscription(Detection3DArray, '/cube_detector/detections_3d',
                                 self._v9_on_detections, 5)
        self.get_logger().info('kup_itici_t09: V8 green/staging preserved; RGB-confirmed RED/BLUE resumption')

    def _v9_on_detections(self, msg):
        if time.monotonic() < self._v9_collect_after:
            return
        color = str(getattr(self, 'color', '') or '')
        if color not in ('red', 'blue'):
            return
        if msg.header.frame_id != 'base_footprint':
            return    # No guesses about other TF frames.
        stamp = (int(msg.header.stamp.sec), int(msg.header.stamp.nanosec))
        if stamp in self._v9_frame_ids:
            return
        for obj in msg.detections:
            if not obj.results:
                continue
            choices = [res for res in obj.results
                       if res.hypothesis.class_id == color+'_cube'
                       and float(res.hypothesis.score) >= OBS_MIN_CONFIDENCE]
            if len(choices) != 1:
                continue
            result = choices[0]
            covariance = list(result.pose.covariance)
            sx2, sy2 = float(covariance[0]), float(covariance[7])
            if not all(math.isfinite(x) and x >= 0 for x in (sx2, sy2)):
                continue
            sigma = math.sqrt(max(sx2, sy2))
            if sigma > OBS_MAX_SIGMA_M:
                continue
            rel = obj.bbox.center.position
            if not all(math.isfinite(float(v)) for v in (rel.x, rel.y)):
                continue
            # Obtain pose very close to exposure time. We only accept these
            # observations while stationary, so frame-timing uncertainty is
            # bounded by the 3-cm static-pose check below.
            pose = self.cycle_pose_for_rgb()
            if pose is None:
                continue
            px, py, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            x = px+c*float(rel.x)-s*float(rel.y)
            y = py+s*float(rel.x)+c*float(rel.y)
            if not all(math.isfinite(v) for v in (x, y)):
                continue
            self._v9_frame_ids.add(stamp)
            self._v9_rgb_frames.append((x, y, sigma, px, py, yaw))
            if len(self._v9_rgb_frames) > 20:
                self._v9_rgb_frames.pop(0)
            return

    def cycle_pose_for_rgb(self):
        """Use cached pose only; never recurse into cycle/spin within callbacks."""
        return getattr(self, '_v9_cached_pose', None)

    def _v9_reacquire_cube(self):
        self.stop()
        self._v9_rgb_frames = []
        self._v9_frame_ids = set()
        self._v9_collect_after = time.monotonic()
        start = time.monotonic()
        try:
            while time.monotonic()-start < OBS_WINDOW_S:
                pose = self.cycle()
                self._v9_cached_pose = pose
                # Camera callback is spun by cycle(); observations use the
                # previously sampled pose because the robot is stationary.
                if len(self._v9_rgb_frames) >= OBS_N:
                    last = self._v9_rgb_frames[-OBS_N:]
                    base_xy = [(f[3],f[4]) for f in last]
                    drift = max(math.dist(base_xy[0], pt) for pt in base_xy)
                    yaw_drift = max(abs(math.atan2(math.sin(f[5]-last[0][5]),
                                                       math.cos(f[5]-last[0][5]))) for f in last)
                    if drift > .035 or yaw_drift > .06:
                        raise MissionStop('RGB reacquisition failed: robot did not remain stationary')
                    center, error = robust_camera_center([f[:3] for f in last])
                    self.announce(f'{self.color} RGB reacquired from 3 frames: '
                                  f'center=({center[0]:.3f},{center[1]:.3f}), '
                                  f'uncertainty<={error:.3f}m')
                    return center
            raise MissionStop(f'{self.color} endpoint incomplete and fresh RGB reacquisition unavailable')
        finally:
            self._v9_collect_after = float('inf')
            self._v9_rgb_frames.clear()
            self._v9_frame_ids.clear()
            self._v9_cached_pose = None

    def segment(self, index, P, Q, dapp, waypoints, mode, last):
        if self.color == 'green':
            # Verified V8 GREEN, exactly as before. No route or logic changes.
            return super().segment(index, P, Q, dapp, waypoints, mode, last)
        original_start = (float(P[0]), float(P[1]))
        current_start = original_start
        for retry in range(RECOVERY_LIMIT+1):
            try:
                return super().segment(index, current_start, Q, dapp,
                                       waypoints, mode, last)
            except MissionStop as exc:
                msg = str(exc).lower()
                # Only THIS proven failure is eligible for safe recovery.
                if 'endpoint unconfirmed' not in msg or retry >= RECOVERY_LIMIT:
                    raise
                self.stop()
                self.moving_cube = False
                self.announce(f'{self.color} segment {index}: endpoint not reached; '
                              f'stopped after partial push, checking real cube position')
                observed = self._v9_reacquire_cube()
                good, detail = candidate_recovery(original_start, current_start, Q, observed)
                if not good:
                    raise MissionStop(f'{self.color} segment {index}: unsafe to resume: {detail}') from exc
                along, cross, remaining = detail
                self.announce(f'{self.color} segment {index}: verified progress '
                              f'{along:.3f}m, cross-track {cross:+.3f}m, '
                              f'{remaining:.3f}m remains. Guarded retry {retry+1}/{RECOVERY_LIMIT}')
                # The staging planner and original segment now work from the
                # camera's fresh observed cube position. No fabricated goal.
                current_start = observed
                # In-flight colours are represented by their latest OBSERVED
                # positions; the independent supervisor still revalidates.
                if hasattr(self, 'centers') and isinstance(self.centers, dict):
                    self.centers[self.color] = observed
        raise MissionStop(f'{self.color} segment {index}: retries exhausted')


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
