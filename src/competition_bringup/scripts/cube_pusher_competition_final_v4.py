#!/usr/bin/env python3
"""Continuous transit and RGB-verified seven-segment mission on the V3 safety path."""
import math
import time
from dataclasses import dataclass

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateThroughPoses
from rclpy.time import Time

from cube_pusher_competition_final_v3 import (
    CONTACT, CUBE_RADIUS, FRONT, HALF, ROUTES, ContactLost, CubePusher as V3Pusher,
    MissionStop, arena_xy, clip, stamp, wrap,
)
from cube_vision import RANGES


@dataclass
class Durations:
    sim: float = 0.
    wall: float = 0.
    moving_sim: float = 0.
    moving_wall: float = 0.
    missing_odom: float = 0.
    held: float = 0.
    distance: float = 0.
    command_distance: float = 0.


class CubePusher(V3Pusher):
    def __init__(self):
        super().__init__()
        self.previous_request = (0., 0.)
        self.request_at = self.sim
        self.band_enabled = False
        yaws = np.linspace(0., math.pi/2, 19)
        self.square_yaws = np.cos(yaws), np.sin(yaws)
        self.sweep_fractions = np.linspace(0., 1., 10)
        self.last_report = time.monotonic()
        self.phase = 'startup'
        self.segment_label = 'startup'
        self.timing = {}
        self.guarded_speed = 0.
        self.guarded_at = -math.inf
        self.timer_sample = None
        self.mission_start = None
        self.last_fix = None
        self.declare_parameter('through_poses_tree', '')

    def stop(self):
        super().stop()
        self.previous_request, self.request_at = (0., 0.), self.sim

    def on_drive(self, msg):
        super().on_drive(msg)
        self.guarded_speed = abs(msg.linear.x)
        self.guarded_at = time.monotonic()

    def sample_timing(self):
        sim, wall = self.sim, time.monotonic()
        if self.timer_sample is not None:
            old_sim, old_wall, stats, speed, moving, held, commanded = self.timer_sample
            ds, dw = max(0., sim-old_sim), wall-old_wall
            stats.sim += ds
            stats.wall += dw
            stats.held += ds * held
            stats.command_distance += ds * commanded
            if speed is None:
                stats.missing_odom += ds
            else:
                stats.moving_sim += ds * moving
                stats.moving_wall += dw * moving
                stats.distance += ds * speed
        speed, moving = None, False
        if self.odom and -.05 <= sim-stamp(self.odom.header.stamp) <= .35:
            twist = self.odom.twist.twist
            speed = abs(twist.linear.x)
            moving = speed > .015 or abs(twist.angular.z) > .05
        key = self.segment_label, self.phase
        if key not in self.timing:
            self.timing[key] = Durations()
        stats = self.timing[key]
        commanded = self.guarded_speed if wall-self.guarded_at <= .3 else 0.
        self.timer_sample = sim, wall, stats, speed, moving, self.hold is not None, commanded
        if self.mission_start is not None and wall-self.last_report >= 25.:
            self.report('progress', self.total())
            self.last_report = wall

    def total(self):
        result = Durations()
        for (segment, _), stats in self.timing.items():
            if segment != 'startup':
                for key, value in vars(stats).items():
                    setattr(result, key, getattr(result, key) + value)
        return result

    def report(self, label, s):
        sim = max(.0001, s.sim)
        self.get_logger().info(
            f'{label} | arena={self.sim:.1f}s sim={s.sim:.2f}s wall={s.wall:.2f}s '
            f'RTF={s.sim/max(.0001, s.wall):.2f} moving_sim={s.moving_sim:.2f}s '
            f'moving_wall={s.moving_wall:.2f}s stopped_sim={max(0., s.sim-s.moving_sim-s.missing_odom):.2f}s '
            f'odom_unknown_sim={s.missing_odom:.2f}s held_sim={s.held:.2f}s '
            f'mean_abs_guarded_v={s.command_distance/sim:.3f}m/s '
            f'mean_abs_odom_v={s.distance/max(.0001, sim-s.missing_odom):.3f}m/s')

    def tick(self):
        super().tick()
        # DDS can wake us on every /clock tick. Sample at odometry cadence.
        if self.timer_sample is None or time.monotonic()-self.timer_sample[1] >= .025:
            self.sample_timing()

    def cycle(self):
        # Guard watchdog is a wall timer. Re-evaluate live inputs sooner at low
        # RTF, but never advance control on a frozen simulation clock.
        sim, wall = self.sim, time.monotonic()
        while True:
            self.tick()
            elapsed = self.sim-sim
            if elapsed >= .05 or (elapsed > 0 and time.monotonic()-wall >= .10):
                break
        issue = self.input_issue()
        if issue:
            self.stop()
            self.get_logger().warn('Awaiting fresh ' + issue)
        while issue:
            if self.sim-sim > 4.:
                raise MissionStop('Missing or stale ' + issue)
            self.tick()
            issue = self.input_issue()
        return self.pose()

    def on_image(self, msg):
        # A narrow strip through the upper part of a nearby cube remains
        # visible when its ground edge is clipped or merges with a target.
        # Use only within the final approach; the ordinary detector supplies
        # the full-frame observations and calibrated ground-plane estimates.
        if not self.band_enabled:
            return
        self.band = None
        info = self.info
        if (not self.color or info is None or msg.encoding not in ('rgb8', 'bgr8')
                or info.width != msg.width or info.height != msg.height
                or msg.header.frame_id != info.header.frame_id or info.k[0] <= 0
                or info.k[4] <= 0 or msg.step < msg.width*3):
            return
        pitch = .20  # fixed camera joint, 0.195 m above the floor
        slope = math.tan(.12 - pitch)
        row = round(info.k[5] + info.k[4]*slope)
        if not 2 <= row < msg.height-2 or len(msg.data) < msg.step*msg.height:
            return
        pixels = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        strip = pixels[row-2:row+3, :msg.width*3].reshape(5, msg.width, 3)
        hsv = cv2.cvtColor(strip, cv2.COLOR_RGB2HSV if msg.encoding == 'rgb8'
                           else cv2.COLOR_BGR2HSV)
        low, high = RANGES[self.color]
        mask = cv2.inRange(hsv, low, high)
        if self.color == 'red':
            mask |= cv2.inRange(hsv, (170, 90, 45), (179, 255, 255))
        hits = np.count_nonzero(mask, axis=0) >= 3
        edges = np.flatnonzero(np.diff(np.r_[False, hits, False]))
        spans = [(a, b) for a, b in zip(edges[::2], edges[1::2])
                 if b-a >= msg.width*.13 and a < .62*msg.width and b > .38*msg.width]
        if len(spans) != 1:
            return
        a, b = spans[0]
        # Tangent rays bound the horizontal square at this image row. At a
        # stationary standoff fit all possible square yaws, retaining the
        # spread as range uncertainty. A cropped edge gives presence only.
        fits = ()
        if self.phase == 'RGB verification' and a > 1 and b < msg.width-1:
            fx = info.k[0]*(math.cos(pitch)-slope*math.sin(pitch))
            lo, hi = (info.k[2]-b)/fx, (info.k[2]-a)/fx
            c, s = self.square_yaws
            low = HALF*(np.abs(s-lo*c) + np.abs(c+lo*s))
            high = HALF*(np.abs(s-hi*c) + np.abs(c+hi*s))
            dx = (low+high)/(hi-lo)
            fits = tuple(zip(.205+dx, lo*dx+low))
        self.band = stamp(msg.header.stamp), a/msg.width, b/msg.width, fits

    def nav2_go(self, points):
        self.phase = 'navigation'
        if len(points) == 1:
            return super().nav2_go(points)
        goal = NavigateThroughPoses.Goal()
        goal.poses = [self.pose_msg(*p) for p in points]
        goal.behavior_tree = self.get_parameter('through_poses_tree').value
        if not self.run_goal(self.navp, goal):
            raise MissionStop('Nav2 could not reach the next observation pose')

    def turn(self, heading, tol=.025):
        self.phase = 'turn'
        return super().turn(heading, tol)

    def go_to(self, x, y, tol=.022, axle=False, via=()):
        self.phase = 'staging'
        if self.color == 'green':
            return super().go_to(x, y, tol, axle)
        # Follow the axle (the true differential-drive pivot). Only blend a via
        # point when the two legs agree on forward/reverse and the bend is
        # shallow. A reversal or tight corner gets a precision handoff.
        points = [*via, (x, y)]
        p = self.cycle()
        for index, point in enumerate(points):
            start = self.sim
            def offset(pose):
                origin = (arena_xy(pose, (-.05, 0.))
                          if axle and index == len(points)-1 else pose[:2])
                return point[0]-origin[0], point[1]-origin[1]

            dx, dy = offset(p)
            direction = 1. if dx*math.cos(p[2]) + dy*math.sin(p[2]) >= 0 else -1.
            blend = False
            if index+1 < len(points):
                nx, ny = points[index+1]
                bend = wrap(math.atan2(ny-point[1], nx-point[0])-math.atan2(dy, dx))
                blend = abs(bend) < .70
            while self.sim-start < 18.:
                p = self.cycle()
                dx, dy = offset(p)
                distance = math.hypot(dx, dy)
                if distance <= (.09 if blend else tol):
                    if not blend:
                        self.stop()
                    break
                error = wrap(math.atan2(direction*dy, direction*dx)-p[2])
                # Large bearing changes are pivots. Smaller changes steer in
                # motion; reduce speed smoothly approaching a precise endpoint.
                speed = min(.32, math.sqrt(.8*max(.002, distance-tol)))
                speed *= max(0., 1.-(abs(error)/.95)**2)
                self.command(p, direction*speed, clip(2.5*error, 1.18))
            else:
                raise MissionStop('Short move did not reach staging point')

    def back_off(self, distance=.25, departure=False):
        self.phase = 'departure' if departure else 'withdraw'
        return super().back_off(distance, departure)

    def push_line(self, center, heading, end):
        self.phase = 'push'
        self.band_enabled = True
        try:
            return super().push_line(center, heading, end)
        finally:
            self.band_enabled = False
            self.band = None

    def blocking_obstacle(self, pose, v, w, contact):
        # Sweep the chassis, blade and optional load through the command and
        # braking interval. Account for rotation about the offset drive axle.
        # Margin includes scan age and motion since the latest scan.
        age = max(0., self.sim-self.scan[0])
        twist = self.odom.twist.twist
        margin = .018 + age*(max(abs(v), abs(twist.linear.x))
                             + .32*max(abs(w), abs(twist.angular.z)))
        _, sx, sy = self.scan
        cx, cy, cube_radii, sources = [], [], [], []
        c, s = math.cos(pose[2]), math.sin(pose[2])
        scan_pose = self.pose(Time(nanoseconds=round(self.scan[0]*1e9)))
        if scan_pose is None:
            return 'lidar frame awaiting timestamped TF'
        # lidar_link and base_footprint share XY at exposure. Express the
        # scan in today's base frame before sweeping the next command.
        dx, dy = scan_pose[0]-pose[0], scan_pose[1]-pose[1]
        delta = scan_pose[2]-pose[2]
        cd, sd = math.cos(delta), math.sin(delta)
        sx, sy = c*dx+s*dy+cd*sx-sd*sy, -s*dx+c*dy+sd*sx+cd*sy
        ts = self.camera['stamp']
        image_ns = ts['sec']*10**9+ts['nanosec']
        image_pose = None
        for color, center in self.centers.items():
            if contact and color == self.color and color not in self.delivered:
                continue
            dx, dy = center[0]-pose[0], center[1]-pose[1]
            cx.append(c*dx+s*dy)
            cy.append(-s*dx+c*dy)
            cube_radii.append(CUBE_RADIUS+max(.018, math.sqrt(2)*self.delivered.get(color, 0.)))
            sources.append(f'{color} stored cube')
            for item in self.camera.get('detections', []):
                if item.get('color') != color:
                    continue
                if image_pose is None:
                    image_pose = self.pose(Time(nanoseconds=image_ns))
                    if image_pose is None:
                        return 'camera frame awaiting timestamped TF'
                if item.get('valid'):
                    # Detector coordinates belong to base_footprint at image
                    # exposure, while the sweep starts at the current pose.
                    ox, oy = arena_xy(image_pose, item['center_position_base_m'])
                    dx, dy = ox-pose[0], oy-pose[1]
                    cx.append(c*dx+s*dy)
                    cy.append(-s*dx+c*dy)
                    cube_radii.append(CUBE_RADIUS+item['position_uncertainty_m'])
                    sources.append(f'{color} ranged RGB cube')
                elif not self.uncertain_clear(item, image_pose, color, v, w, image_ns):
                    return f"unresolved {color} RGB {item.get('reason')} bbox={item['bbox']}"
        # Separate the selected cube's authorized contact from every other cube.
        mx, my, cell_radius = self.map_obstacles
        extent = max(abs(v), abs(twist.linear.x))
        reach = .55 + margin + cell_radius + extent*(.32 + extent/2)
        local = (np.abs(mx-pose[0]) <= reach) & (np.abs(my-pose[1]) <= reach)
        dx, dy = mx[local]-pose[0], my[local]-pose[1]
        ox, oy = np.r_[sx, cx, c*dx+s*dy], np.r_[sy, cy, -s*dx+c*dy]
        radius = np.r_[np.zeros(len(sx)), cube_radii,
                       np.full(len(dx), cell_radius)]
        # When decelerating or changing direction, the current twist may
        # sweep farther than the new request before the drive can stop.
        motions = [(v, w)]
        if abs(v-twist.linear.x) > .02 or abs(w-twist.angular.z) > .06:
            motions.append((twist.linear.x, twist.angular.z))
        # Test all braking poses against the nearby obstacle arrays together.
        # Each row is a complete chassis/blade sweep sample in its future base frame.
        fractions = self.sweep_fractions[:, None]
        for lv, av in motions:
            travel = fractions*lv*(.32+abs(lv)/2.)
            angle = fractions*av*(.32+abs(av)/4.)
            c, s = np.cos(angle), np.sin(angle)
            dx = ox - (travel*np.cos(angle/2)+.05*(c-1.))
            dy = oy - (travel*np.sin(angle/2)+.05*s)
            x, y = c*dx+s*dy, -s*dx+c*dy

            def hits(rear, front, width):
                ex = np.maximum(np.maximum(rear-x, x-front), 0.)
                ey = np.maximum(np.abs(y)-width, 0.)
                return ex*ex+ey*ey <= (radius+margin)**2

            hit = hits(-.20, .20, .15) | hits(-.10, 0., .1675) | hits(.20, FRONT, .12)
            if contact == 'push':
                hit |= hits(FRONT, CONTACT+CUBE_RADIUS, CUBE_RADIUS)
            if np.any(hit):
                row, j = np.unravel_index(np.argmax(hit), hit.shape)
                if j < len(sx):
                    source = 'lidar'
                elif j < len(sx)+len(sources):
                    source = sources[j-len(sx)]
                else:
                    source = 'occupied/unknown map cell'
                return (f'{source} at base ({ox[j]:.2f},{oy[j]:.2f}), '
                        f'sweep {self.sweep_fractions[row]:.1f}')
        return None

    def uncertain_clear(self, item, pose, color, v, w, image_ns):
        """Resolve a partial RGB candidate against the fixed, one-cube layout."""
        twist = self.odom.twist.twist
        if v < 0 and abs(w) < .25 and twist.linear.x <= .015 and abs(twist.angular.z) < .25:
            return True  # withdrawing from the forward camera, rear sweep still checked
        bounds = item.get('tentative_center_range_bounds_m')
        speed = max(abs(v), abs(twist.linear.x))
        age = max(0., self.sim-image_ns*1e-9)
        # Range at exposure must clear intervening motion, the turning body
        # (or load), the candidate cube's radius, and the full braking sweep.
        travel_since_exposure = .8*age
        radius = (.56 if self.moving_cube else .36) + CUBE_RADIUS + .04
        if bounds and bounds[0] > radius + travel_since_exposure + speed*(.32+speed/2):
            return True
        info = self.info
        if info is None:
            return False
        x, y, width, height = item['bbox']
        # Project the observed box against the known cube or the flat colored
        # zone. The cube already has an exclusion in this command's sweep.
        # A new, unexplained near-field candidate must hold the robot.
        def optical(px, py, z):
            dx, dy = px-pose[0], py-pose[1]
            forward = math.cos(pose[2])*dx+math.sin(pose[2])*dy-.205
            right = math.sin(pose[2])*dx-math.cos(pose[2])*dy
            down = .195-z
            depth = math.cos(.20)*forward+math.sin(.20)*down
            return np.array((right, math.cos(.20)*down-math.sin(.20)*forward, depth))

        hulls = []
        for (px, py), radius, top in ((self.centers[color],
                                       CUBE_RADIUS+max(.06, self.delivered.get(color, 0.)), .18),
                                      (ROUTES[color][1], .32, .002)):
            corners = [optical(px+dx, py+dy, z) for dx in (-radius, radius)
                       for dy in (-radius, radius) for z in (0., top)]
            visible = [p for p in corners if p[2] >= .05]
            # Include edge intersections at the camera near plane when a
            # corner leaves the image during the departure turn.
            for i, a in enumerate(corners):
                for bit in (1, 2, 4):
                    b = corners[i ^ bit]
                    if a[2] < .05 <= b[2]:
                        visible.append(a+(b-a)*((.05-a[2])/(b[2]-a[2])))
            pixels = [(info.k[2]+info.k[0]*p[0]/p[2], info.k[5]+info.k[4]*p[1]/p[2])
                      for p in visible]
            if len(pixels) >= 3:
                u, t = zip(*pixels)
                if (color not in self.delivered and min(u)-16 <= x and x+width <= max(u)+16 and
                        min(t)-16 <= y and y+height <= max(t)+16):
                    return True
                hulls.append(cv2.convexHull(np.rint(np.asarray(pixels)/4).astype(np.int32)))
        if color in self.delivered and hulls and item.get('outline'):
            # The detector supplies the component contour from THIS exposure.
            # A verified cube and its same-color floor may form one silhouette.
            # Every observed pixel must be explained, and the measured cube is
            # still present as an inflated obstacle in every swept footprint.
            shape = np.zeros(((info.height+3)//4, (info.width+3)//4), np.uint8)
            for hull in hulls:
                cv2.fillConvexPoly(shape, hull, 255)
            shape = cv2.dilate(shape, np.ones((5, 5), np.uint8))
            contour = np.rint(np.asarray(item['outline']) / 4).astype(np.int32)
            observed = np.zeros_like(shape)
            cv2.drawContours(observed, [contour], 0, 255, cv2.FILLED)
            return bool(np.any(observed) and not np.any(observed & ~shape))
        return False

    def command(self, pose, v, w, contact=None):
        if contact == 'push' and self.color == 'green':
            return super().command(pose, v, w, contact)
        if contact == 'withdraw' and not self.moving_cube:
            contact = None
        if not math.isfinite(v) or not math.isfinite(w):
            raise MissionStop('Nonfinite command')
        # Preserve curvature when a Nav2 arc hits either competition limit.
        scale = max(1., abs(v)/.68, abs(w)/1.5)
        v, w = v/scale, w/scale
        if not v and not w:
            self.stop()
            self.hold = None
            return
        # Slew normal commands in simulation time. A stop or loss of authority
        # bypasses the ramp. The sweep checks the resulting arc AND wheel twist.
        dt = min(.10, max(0., self.sim-self.request_at))
        prev_v, prev_w = self.previous_request
        # Honor Nav2 reductions immediately; the drive already enforces its
        # physical deceleration limit. Never carry forward speed into a pivot.
        if self.nav_active and abs(v) < abs(prev_v) and prev_v*v >= 0.:
            prev_v = v
        v = prev_v + clip(v-prev_v, .90*dt)
        w = prev_w + clip(w-prev_w, 1.9*dt)
        blocker = self.blocking_obstacle(pose, v, w, contact)
        if blocker and not blocker.startswith(('unresolved', 'camera frame', 'lidar frame')):
            # Each candidate uses the full guard including the measured braking
            # sweep. Reduce both axes together so a clear arc keeps its shape.
            for fraction in (.68, .38):
                if not self.blocking_obstacle(pose, fraction*v, fraction*w, contact):
                    v, w, blocker = fraction*v, fraction*w, None
                    break
        if blocker:
            self.stop()
            if self.hold is None:
                self.hold = self.sim
            if self.sim-self.last_hold_log >= 2.:
                self.last_hold_log = self.sim
                self.announce(f'Motion held: {blocker}; arena ({pose[0]:.2f},{pose[1]:.2f}), '
                              f'yaw {pose[2]:.2f}, command ({v:.2f},{w:.2f})')
            if self.sim-self.hold > (16. if self.nav_active else 1.5):
                raise MissionStop(f'Persistent motion hold: {blocker}')
            return blocker
        self.hold = None
        # Verify a commanded interval at both the guarded drive output and
        # the wheels. A healthy ROS graph alone cannot demonstrate movement.
        odom = self.odom.pose.pose
        here = (odom.position.x, odom.position.y,
                2*math.atan2(odom.orientation.z, odom.orientation.w))
        if self.activity is None:
            self.activity = self.sim, here
        start, prev = self.activity
        if self.sim-start >= 1.6:
            if self.drive_seen < start:
                raise MissionStop('No nonzero command at guarded drive output')
            if math.dist(here[:2], prev[:2]) < .008 and abs(wrap(here[2]-prev[2])) < .035:
                raise MissionStop('Drive command present but odometry shows no movement')
            self.activity = self.sim, here
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.previous_request, self.request_at = (v, w), self.sim
        self.cmd.publish(msg)

    def observations(self, color):
        ts = self.camera.get('stamp')
        if not ts or not 0. <= self.sim-(ts['sec']+ts['nanosec']*1e-9) <= .25:
            return []
        return super().observations(color)

    def measure_cube(self, expected, window=1.4):
        self.phase = 'RGB verification'
        self.band_enabled = True
        try:
            return self.stationary_measurement(expected, window)
        finally:
            self.band_enabled = False
            self.band = None

    def stationary_measurement(self, expected, window):
        """Independent, stationary RGB frames. Return center and XY error estimate."""
        self.stop()
        start = self.sim
        still_since = start
        last_det = last_band = -1.
        samples, silhouettes = [], []
        while self.sim-start < window:
            self.cycle()
            twist = self.odom.twist.twist
            if (stamp(self.odom.header.stamp) < start or abs(twist.linear.x) > .018
                    or abs(twist.angular.z) > .05):
                still_since = self.sim
                samples.clear()
                silhouettes.clear()
                continue
            ts = self.camera['stamp']
            t = ts['sec']+ts['nanosec']*1e-9
            ranged_pose = None
            if t > max(still_since, last_det) and 0. <= self.sim-t <= .25:
                ranged_pose = self.pose(Time(nanoseconds=ts['sec']*10**9+ts['nanosec']))
            if ranged_pose is not None:
                last_det = t
                candidates = [item for item in self.observations(self.color)
                              if item['center_position_base_m'][0] > 0.]
                if len(candidates) == 1:
                    item = candidates[0]
                    xy = arena_xy(ranged_pose, item['center_position_base_m'])
                    if math.dist(xy, expected) <= .32:
                        samples.append((*xy, item['position_uncertainty_m'], t))
            band_pose = None
            if (self.band and self.band[0] > max(still_since, last_band)
                    and 0. <= self.sim-self.band[0] <= .25):
                band_pose = self.pose(Time(nanoseconds=round(self.band[0]*1e9)))
            if band_pose is not None:
                last_band, _, _, fits = self.band
                if fits:
                    locations = np.array([arena_xy(band_pose, xy) for xy in fits])
                    lo, hi = locations.min(axis=0), locations.max(axis=0)
                    xy = (lo+hi)/2
                    if math.dist(xy, expected) < .28 and max(f[0] for f in fits) < 1.12:
                        silhouettes.append((*xy, float(max(hi-lo)/2)+.026, last_band))
            # Older frames may contribute to the spread only over a short
            # stationary interval. Require a recent exposure from the chosen source.
            samples = [row for row in samples if self.sim-row[3] <= .55]
            silhouettes = [row for row in silhouettes if self.sim-row[3] <= .55]
            if len(samples) >= 3 or len(silhouettes) >= 5:
                break
        data = (samples if len(samples) >= 2 and self.sim-samples[-1][3] <= .25
                else silhouettes)
        if len(data) < 2 or self.sim-data[-1][3] > .25:
            raise ContactLost('No repeatable RGB location at standoff')
        points = np.asarray(data)
        center = np.median(points[:, :2], axis=0)
        spread = np.max(np.abs(points[:, :2]-center))
        if spread > .055:
            raise ContactLost('Inconsistent stationary RGB observations')
        result = tuple(center), float(spread+np.median(points[:, 2]))
        self.last_fix = self.color, data[-1][3], self.pose(), result
        return result

    def align_push(self, center, goal, lead, via=()):
        if self.color == 'green':
            return super().align_push(center, goal, lead)
        h = math.atan2(goal[1]-center[1], goal[0]-center[0])
        ux, uy = math.cos(h), math.sin(h)
        p = self.cycle()
        # Predict where the blade centerline will land after a turn about
        # the axle. A heading mismatch alone does not require a second approach.
        ax, ay = arena_xy(p, (-.05, 0.))
        dx, dy = ax-center[0], ay-center[1]
        side, behind = -dx*uy+dy*ux, -dx*ux-dy*uy-.05
        if via or not (abs(side) < .025 and CONTACT+.07 < behind < .92):
            # The final in-place turn is about the axle, 5 cm aft of the
            # chassis center. Stage that pivot so the blade ends on the line.
            self.go_to(center[0]-(lead+.05)*ux, center[1]-(lead+.05)*uy, axle=True, via=via)
        if abs(wrap(h-self.cycle()[2])) > .025:
            self.turn(h, tol=.025)
        p = self.cycle()
        dx, dy = p[0]-center[0], p[1]-center[1]
        if abs(-dx*uy+dy*ux) > .050 or not CONTACT+.025 < -dx*ux-dy*uy < 1.0:
            raise MissionStop('Blade failed to align behind selected cube')
        self.moving_cube = True
        self.push_line(center, h, (goal[0]-CONTACT*ux, goal[1]-CONTACT*uy))

    def face_opening(self):
        # Make the broad departure turn before giving Nav2 authority. If the
        # delivered cube/floor silhouette is ambiguous, move the viewpoint by
        # a short straight, swept reverse instead of feeding a vetoed spin to
        # the Nav2 recovery tree. An unexplained obstacle still stops motion.
        self.phase = 'departure'
        retries = 0
        start = self.sim
        while self.sim-start < 14.:
            p = self.cycle()
            heading = math.atan2(-.40-p[1], .90-p[0])
            error = wrap(heading-p[2])
            if abs(error) < .42:
                self.stop()
                return
            blocker = self.command(p, 0., clip(2.*error, 1.18))
            if (blocker and retries < 2 and self.hold is not None
                    and self.sim-self.hold > .25 and
                    any(blocker.startswith(f'unresolved {c} RGB') for c in self.delivered)):
                retries += 1
                self.back_off(.14, departure=True)
        raise MissionStop('Unable to face the opening after verified delivery')

    def current_stationary_fix(self, expected):
        if self.last_fix:
            color, exposure, old_pose, result = self.last_fix
            p = self.pose()
            if (color == self.color and 0. <= self.sim-exposure <= .25
                    and result[0] == expected and old_pose and p
                    and math.dist(old_pose[:2], p[:2]) < .01
                    and abs(wrap(p[2]-old_pose[2])) < .025 and not self.input_issue()):
                return result
        return self.acquire(expected)

    def segment(self, index, P, Q, dapp, waypoints, mode, last):
        h = math.atan2(Q[1]-P[1], Q[0]-P[0])
        expected = self.centers[self.color]
        A = (expected[0]-dapp*math.cos(h), expected[1]-dapp*math.sin(h))
        view_heading = h
        lead = min(dapp, .60) if self.color != 'green' else .50
        self.announce(f'{self.color} segment {index}: {P} -> {Q}')
        pts = [(x, y, math.radians(deg)) for x, y, deg in waypoints]
        via = mode if isinstance(mode, list) else ()
        if mode == 'ara':
            self.face_opening()
            # Face the cube at the open observation waypoint. Stage the axle
            # for the diagonal push only after the stationary measurement.
            x, y, _ = pts[-1]
            view_heading = math.atan2(expected[1]-y, expected[0]-x)
            pts[-1] = x, y, view_heading
            self.nav2_go([(.90, -.40, math.pi), (-.35, -.13, math.pi), *pts])
            lead = .60
        elif not mode:
            self.nav2_go(pts + [(*A, h)])
        if mode and mode != 'ara':
            # Immediately after withdrawal we are looking at the verified
            # intermediate endpoint. Move directly to the measured push line.
            center, _ = self.current_stationary_fix(expected)
        else:
            p = self.cycle()
            if mode == 'ara':
                view_heading = math.atan2(expected[1]-p[1], expected[0]-p[0])
            if abs(wrap(view_heading-p[2])) > .07:
                self.turn(view_heading, tol=.045)
            center, _ = self.acquire(expected)
        ux, uy = math.cos(h), math.sin(h)
        for attempt in range(3):
            self.centers[self.color] = center
            actual_h = math.atan2(Q[1]-center[1], Q[0]-center[0])
            if abs(wrap(actual_h-h)) > .28:
                raise MissionStop('Observed cube requires a push outside the planned corridor')
            try:
                self.align_push(center, Q, lead, via=via if attempt == 0 else ())
                predicted = Q
            except ContactLost as exc:
                self.stop()
                p = self.cycle()
                predicted = arena_xy(p, (CONTACT, 0.))
                self.announce(f'{self.color} segment {index}: {exc}; reacquiring')
            self.back_off()
            center, uncertainty = self.acquire(predicted)
            self.centers[self.color] = center
            self.moving_cube = False
            if last:
                zone = ROUTES[self.color][1]
                if math.dist(center, zone) <= .36:
                    self.finish_delivery(center, uncertainty)
                    return
            elif math.dist(center, Q) <= .13:
                return
            # Only repeat a shortfall along the same safe direction; never
            # push through a target or chase a cube that slipped sideways.
            dx, dy = Q[0]-center[0], Q[1]-center[1]
            if dx*ux+dy*uy <= .04 or abs(-dx*uy+dy*ux) > .13 or attempt == 2:
                raise MissionStop(f'{self.color} segment {index} endpoint unconfirmed: {center}')
            self.announce(f'Resuming {self.color} segment {index} from measured {center}')

    def run(self):
        try:
            self.wait_ready()
            self.mission_start = self.sim
            for self.color, (_, _, route) in ROUTES.items():
                for index, args in enumerate(route, 1):
                    self.segment_label = f'{self.color}/{index}'
                    self.phase = 'staging'
                    self.sample_timing()
                    self.segment(index, *args, last=index == len(route))
                    self.sample_timing()
                    self.report(self.segment_label + ' complete, mission total', self.total())
            self.announce(f'All {len(self.delivered)} RGB delivery checks passed in '
                          f'{self.sim-self.mission_start:.1f} simulated seconds')
        finally:
            self.stop()
            self.sample_timing()
            for (segment, phase), stats in self.timing.items():
                self.report(f'{segment} {phase}', stats)
            self.report(f'mission total, {len(self.delivered)}/3 verified', self.total())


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
