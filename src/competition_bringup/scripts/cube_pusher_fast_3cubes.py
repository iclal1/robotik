#!/usr/bin/env python3
"""Seven original straight pushes, with closed-loop endpoints and observed deliveries.

Based on competition_bringup/scripts/cube_pusher.py at e2e91ac6.
Requires the original winged robot, saved-map AMCL, cube detector and original
single-task arbitration layout. The task owns /cmd_vel only upstream of
cmd_vel_guard. Nav2 commands are forwarded only for this node's accepted goal.
The current workspace supervisor owns that topic and executes contact requests
itself. Its launch configuration requires a different integration.

The stationary delivery check also uses the original package's cube_geometry
and cube_vision camera helpers (installed alongside the task scripts).
Time zero is the first positive simulation time observed by this task, including
readiness waits. Run with use_sim_time:=true. Status is on /cube_pusher/status.
"""
import math
import time
from collections import deque
from dataclasses import dataclass
from statistics import mean

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3DArray

from cube_geometry import calibration_from_info, estimate_cube, rotation_from_quaternion
from cube_vision import RANGES, detect_cube_candidates

START = (-2.40, -1.40)
HALF = 0.09                  # cube half size
FRONT = 0.2375               # base centre -> pusher face
CONTACT = HALF + FRONT       # robot centre - cube centre at contact
MAX_V, MAX_W = 0.30, 1.0     # node-side command limits

# colour: (camera/class name, zone centre,
#          [(cube start, cube end, approach distance, nav2 waypoints, mode), ...])
# mode: False -> Nav2 to the approach pose
#       'ara' -> Nav2 through the waypoints only (last = open staging pose),
#                then a short own move to the approach pose
#       True  -> own move to the approach pose
#       list  -> own moves through these points, then to the approach pose
ROUTES = {
    'green': ('green', (2.35, 0.0), [
        ((-1.60, 0.00), (2.35, -0.10), 0.70, [], False)]),
    'red': ('red', (2.35, 1.2), [
        ((-1.60, 1.20), (-0.40, -0.05), 0.55, [(-2.30, 0.55, 90), (-2.35, 1.40, 90)], 'ara'),
        ((-0.40, -0.05), (1.60, -0.10), 0.60, [], True),
        ((1.60, -0.10), (2.35, 1.20), 0.55, [], [(1.10, -0.10)])]),
    'blue': ('blue', (2.35, -1.2), [
        ((-1.60, -1.20), (-0.45, -0.05), 0.55, [(-2.30, -0.55, -90), (-2.35, -1.40, -90)], 'ara'),
        ((-0.45, -0.05), (1.60, -0.40), 0.60, [], True),
        ((1.60, -0.40), (2.35, -1.20), 0.50, [], False)]),
}
ALIASES = {'yesil': 'green', 'kirmizi': 'red', 'mavi': 'blue'}

ORDER = ('green', 'red', 'blue')
ZONE_HALF = 0.30
CUBE_RADIUS = math.hypot(HALF, HALF)
LIMIT_SEC = 480.0
POSE_AGE = 0.20
CONTROL_PERIOD = 1.0 / 30.0
DRIVE_TOPIC = '/model/pusher_robot/cmd_vel'


class MissionError(RuntimeError):
    pass


@dataclass(frozen=True)
class Observation:
    stamp: float
    track: str
    x: float
    y: float
    uncertainty: float


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def limit(value, cap):
    return max(-cap, min(cap, value))


def project(point, origin, heading):
    dx, dy = point[0] - origin[0], point[1] - origin[1]
    c, s = math.cos(heading), math.sin(heading)
    return dx * c + dy * s, -dx * s + dy * c


def endpoint_names(endpoints):
    return [item.node_namespace.rstrip('/') + '/' + item.node_name for item in endpoints]


class CubePusher(Node):
    def __init__(self):
        super().__init__('cube_pusher_fast_3cubes')
        self.declare_parameter('order', ','.join(ORDER))
        self.declare_parameter('start_delay_sec', 0.0)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.navp = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.status_pub = self.create_publisher(String, '/cube_pusher/status', 10)
        self.output = None
        self.armed = False
        self.estop = False
        self.goal = None
        self.pending_goal = None
        self.nav_active = False
        self.nav_cmd = None
        self.amcl = None
        self.camera = deque(maxlen=12)
        self.last_frame = 0.0
        self.images = deque(maxlen=4)
        self.info = None
        self.delivered = {}
        self.color = ''
        self.stage = 'readiness'
        self.start_sim = None
        self.sim = 0.0
        self.last_clock_wall = time.monotonic()
        self.next_graph_check = 0.0
        self.last_pose_stamp = None
        self.last_pose = None
        self.create_subscription(Bool, '/emergency_stop', self.on_estop, 1)
        self.create_subscription(Twist, '/nav2_cmd_vel', self.on_nav, 1)
        self.create_subscription(Detection3DArray, '/cube_detector/detections_3d',
                                 self.on_detections, 4)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 1)

    def status(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def on_estop(self, msg):
        if msg.data:
            self.estop = True
            self.nav_active = False
            self.stop()

    def on_nav(self, msg):
        if self.nav_active:
            self.nav_cmd = (msg, self.get_clock().now().nanoseconds * 1e-9,
                            time.monotonic())

    def on_amcl(self, msg):
        if msg.header.frame_id == 'map':
            self.amcl = msg

    def on_detections(self, msg):
        stamp = seconds(msg.header.stamp)
        if msg.header.frame_id == 'base_footprint' and stamp > self.last_frame:
            self.last_frame = stamp
            if self.color:
                self.camera.append(msg)

    def stop(self):
        if self.output is not None and rclpy.ok():
            self.output.publish(Twist())

    def pipeline_ready(self):
        owners = endpoint_names(self.get_publishers_info_by_topic('/cmd_vel'))
        own = self.get_fully_qualified_name()
        if any(name != own for name in owners) or len(owners) > int(self.output is not None):
            raise MissionError('another /cmd_vel publisher owns the drive path: %s' % owners)
        if self.count_publishers('/nav2/safety_status'):
            raise MissionError('active navigation supervisor requires its contact protocol')
        direct = endpoint_names(self.get_publishers_info_by_topic(DRIVE_TOPIC))
        if direct and direct != ['/cmd_vel_guard']:
            raise MissionError('unexpected drive publisher: %s' % direct)
        guard_inputs = endpoint_names(self.get_subscriptions_info_by_topic('/cmd_vel'))
        raw_inputs = endpoint_names(self.get_subscriptions_info_by_topic(DRIVE_TOPIC))
        return (direct == ['/cmd_vel_guard'] and '/cmd_vel_guard' in guard_inputs
                and '/core_bridge' in raw_inputs
                and (self.output is None or owners == [own]))

    def tick(self):
        rclpy.spin_once(self, timeout_sec=0.025)
        now = time.monotonic()
        if self.estop or not rclpy.ok():
            raise MissionError('emergency stop or ROS shutdown')
        sim = self.get_clock().now().nanoseconds * 1e-9
        if sim < self.sim:
            raise MissionError('simulation clock reset')
        if sim > self.sim:
            self.last_clock_wall = now
            if self.start_sim is None:
                self.start_sim = sim
        self.sim = sim
        if self.start_sim is not None:
            if sim - self.start_sim >= LIMIT_SEC:
                raise MissionError('480 simulated seconds elapsed')
            if now - self.last_clock_wall > 2.0:
                raise MissionError('simulation clock stalled')
        if self.armed and now >= self.next_graph_check:
            if not self.pipeline_ready():
                raise MissionError('guarded command path disappeared')
            self.next_graph_check = now + 0.10

    def pose(self, at=None):
        """Use the latest common TF time for motion and the image stamp for vision."""
        try:
            # AMCL dates map->odom ahead by its configured 0.30 s tolerance.
            # Check this moving link independently of the camera lookup stamp.
            amcl_tf = self.tf.lookup_transform('map', 'odom', Time())
            if not -0.35 <= self.sim-seconds(amcl_tf.header.stamp) <= POSE_AGE:
                return None
            transform = self.tf.lookup_transform('map', 'base_footprint',
                                                 Time() if at is None else Time.from_msg(at))
        except TransformException:
            return None
        stamp = seconds(transform.header.stamp)
        max_age = POSE_AGE if at is None else 0.5
        if stamp <= 0 or not -0.025 <= self.sim - stamp <= max_age:
            return None
        if at is None and self.last_pose_stamp == stamp:
            return self.last_pose
        tr, q = transform.transform.translation, transform.transform.rotation
        if not all(math.isfinite(v) for v in (tr.x, tr.y, q.x, q.y, q.z, q.w)):
            return None
        if abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) > 0.01:
            return None
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        p = (tr.x + START[0], tr.y + START[1], yaw)
        if at is None:
            self.last_pose_stamp, self.last_pose = stamp, p
        return p

    def wait_pose(self, timeout=1.5):
        deadline = time.monotonic() + timeout
        p = self.pose()
        if p is None:
            self.stop()
        while p is None and time.monotonic() < deadline:
            self.tick()
            p = self.pose()
        if p is None:
            raise MissionError('no fresh map -> base_footprint')
        return p

    def ready(self):
        if not self.get_parameter('use_sim_time').value:
            raise MissionError('use_sim_time:=true is required')
        order = [s.strip() for s in self.get_parameter('order').value.split(',')]
        if tuple(ALIASES.get(s, s) for s in order) != ORDER:
            raise MissionError('the complete mission requires green,red,blue')
        delay = float(self.get_parameter('start_delay_sec').value)
        if not math.isfinite(delay) or not 0 <= delay < LIMIT_SEC:
            raise MissionError('invalid start_delay_sec')
        for topic in ('/cmd_vel', '/nav2_cmd_vel', '/emergency_stop', DRIVE_TOPIC,
                      '/nav2/safety_status'):
            if self.resolve_topic_name(topic) != topic:
                raise MissionError('unexpected command/safety topic remap: ' + topic)
        self.status('Waiting for original guard, navigation, AMCL, winged pusher and camera')
        deadline = time.monotonic() + 120.0
        next_check = 0.0
        while time.monotonic() < deadline:
            self.tick()
            if time.monotonic() < next_check:
                continue
            next_check = time.monotonic() + 0.10
            if not self.pipeline_ready() or not self.nav.server_is_ready():
                continue
            # A stationary AMCL can be silent on /amcl_pose. Require fresh TF
            # now and individual covariance measurements for verification.
            if (self.pose() is None or self.last_frame <= 0
                    or not 0 <= self.sim - self.last_frame <= 0.50):
                continue
            if not all(self.tf.can_transform('pusher_link', 'pusher_wing_' + side, Time())
                       for side in ('left', 'right')):
                continue
            break
        else:
            raise MissionError('original graph, pusher wings or fresh localization/camera unavailable')
        # Delay creation until graph discovery has identified the actual guard and
        # Nav2 stack. Never contend with an already-running task or supervisor.
        self.output = self.create_publisher(Twist, '/cmd_vel', 1)
        discovery_end = time.monotonic() + 3.0
        while not self.pipeline_ready() or self.output.get_subscription_count() == 0:
            self.tick()
            if time.monotonic() >= discovery_end:
                raise MissionError('guard subscription not matched')
        self.armed = True
        ready_at = self.sim
        while self.sim - ready_at < delay:
            self.tick()

    def protect_deliveries(self, p, v, w, pushing):
        """Check the stopping sweep against the measured positions of delivered cubes."""
        if not self.delivered:
            return
        # Include guard timeout, TF age and braking, even on reverse motions.
        horizon = 0.30 + POSE_AGE + max(abs(v) / 1.0, abs(w) / 2.0)
        intervals = max(1, math.ceil(horizon / 0.05))
        for i in range(intervals + 1):
            t = horizon * i / intervals
            yaw = p[2] + w*t
            if abs(w) < 1e-6:
                x, y = p[0] + v*t*math.cos(p[2]), p[1] + v*t*math.sin(p[2])
            else:
                x = p[0] + v/w*(math.sin(yaw) - math.sin(p[2]))
                y = p[1] + v/w*(math.cos(p[2]) - math.cos(yaw))
            for color, (obs, _) in self.delivered.items():
                fx, fy = project((obs.x, obs.y), (x, y), yaw)
                # Union of the wheel/body envelope and both front wing extents.
                body = math.hypot(max(-0.20-fx, fx-0.20, 0), max(abs(fy)-0.1675, 0))
                blade = math.hypot(max(0.20-fx, fx-0.3075, 0), max(abs(fy)-0.13, 0))
                clearance = CUBE_RADIUS + obs.uncertainty + 0.02
                if (min(body, blade) <= clearance or
                        (pushing and math.hypot(fx-CONTACT, fy) <= clearance+CUBE_RADIUS)):
                    raise MissionError('stopping sweep reaches delivered ' + color)

    def send(self, p, v, w, pushing=False):
        if not self.armed or self.estop or not all(math.isfinite(a) for a in (v, w)):
            raise MissionError('invalid motion command or command path')
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = limit(v, MAX_V), limit(w, MAX_W)
        if cmd.linear.x or cmd.angular.z:
            self.protect_deliveries(p, cmd.linear.x, cmd.angular.z, pushing)
        self.output.publish(cmd)

    def poses(self, timeout):
        """One feedback decision per control period, with sim and wall watchdogs."""
        end_sim, end_wall = self.sim + timeout, time.monotonic() + 4*timeout + 3
        next_sample = self.sim
        while self.sim < end_sim and time.monotonic() < end_wall:
            self.tick()
            if self.sim >= next_sample:
                p = self.wait_pose()
                next_sample = self.sim + CONTROL_PERIOD
                yield p
        raise MissionError(self.stage + ' motion timeout')

    def goal_pose(self, point):
        x, y, yaw = point
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x-START[0], y-START[1]
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        return msg

    def navigate(self, points):
        # Keep the original through-goal. Select individual goals only when
        # that server is absent, before any waypoint has been attempted.
        if len(points) > 1 and self.navp.server_is_ready():
            goal = NavigateThroughPoses.Goal()
            goal.poses = [self.goal_pose(point) for point in points]
            self.run_goal(self.navp, goal, points[-1])
        else:
            for point in points:
                goal = NavigateToPose.Goal()
                goal.pose = self.goal_pose(point)
                self.run_goal(self.nav, goal, point)

    def run_goal(self, client, goal, endpoint):
        self.pending_goal = client.send_goal_async(goal)
        deadline = time.monotonic() + 5.0
        while not self.pending_goal.done():
            self.tick()
            if time.monotonic() >= deadline:
                raise MissionError('Nav2 acceptance timeout')
        self.goal = self.pending_goal.result()
        self.pending_goal = None
        if self.goal is None or not self.goal.accepted:
            self.goal = None
            raise MissionError('Nav2 rejected goal')
        result = self.goal.get_result_async()
        self.nav_cmd = None
        self.nav_active = True
        end_sim, end_wall = self.sim + 180, time.monotonic() + 480
        try:
            while not result.done():
                self.tick()
                if result.done():
                    break
                if self.sim >= end_sim or time.monotonic() >= end_wall:
                    raise MissionError('Nav2 result timeout')
                if self.nav_cmd is not None:
                    cmd, stamp, wall = self.nav_cmd
                    self.nav_cmd = None
                    p = self.pose()
                    if (p is None or self.sim-stamp > 0.20 or time.monotonic()-wall > 0.20):
                        self.stop()
                        continue
                    if any(value != 0.0 for value in (cmd.linear.y, cmd.linear.z,
                                                       cmd.angular.x, cmd.angular.y)):
                        raise MissionError('nonplanar Nav2 command')
                    self.send(p, cmd.linear.x, cmd.angular.z)
            response = result.result()
            self.goal = None
            if response is None or response.status != GoalStatus.STATUS_SUCCEEDED:
                raise MissionError('Nav2 goal failed (status %s)' % getattr(response, 'status', None))
        finally:
            self.nav_active = False
            self.nav_cmd = None
            self.stop()
        p = self.wait_pose()
        if math.dist(p[:2], endpoint[:2]) > 0.15:
            raise MissionError('Nav2 result inconsistent with final waypoint pose')

    def turn(self, heading, tol=0.025):
        if abs(wrap(heading - self.wait_pose()[2])) < tol:
            return
        for p in self.poses(18):
            err = wrap(heading - p[2])
            if abs(err) < tol:
                self.stop()
                return
            # Faster bulk turn. Keep the original near-heading gain and floor,
            # and reserve braking distance below the drive's 2 rad/s² limit.
            w = min(0.85, math.sqrt(2.4*abs(err)), max(0.12, 1.5*abs(err)))
            self.send(p, 0.0, math.copysign(w, err))

    def go_to(self, point):
        p = self.wait_pose()
        if math.dist(p[:2], point) < 0.02:
            return
        yaw = math.atan2(point[1]-p[1], point[0]-p[0])
        reverse = abs(wrap(yaw-p[2])) > math.pi/2
        self.turn(wrap(yaw + math.pi) if reverse else yaw, tol=0.04)
        for p in self.poses(22):
            distance = math.dist(p[:2], point)
            ahead, _ = project(point, p, p[2])
            if distance < 0.02 or (ahead < 0) != reverse:
                self.stop()
                if distance > 0.04:
                    raise MissionError('short approach missed waypoint')
                return
            v = min(0.15, 0.8*distance + 0.025)
            self.send(p, -v if reverse else v, 0.0)

    def push_line(self, center, heading, end):
        # Keep the baseline's 0.18 m/s cruise and both cross-track gains.
        # Taper locally at first contact and at the endpoint, without a stop.
        for p in self.poses(90):
            along, cross = project(p, center, heading)
            left, _ = project(end, p, heading)
            err = wrap(heading-p[2])
            if abs(cross) > 0.075 or abs(err) > 0.30:
                raise MissionError('push lost alignment')
            if left <= 0.0:
                self.stop()
                if left < -0.035 or abs(cross) > 0.04:
                    raise MissionError('push missed endpoint')
                return
            ease_end = math.sqrt(0.035**2 + 2*0.16*left)
            contact_speed = 0.11 + 0.7*abs(along + CONTACT)
            v = min(0.18, ease_end, contact_speed)
            if abs(cross) > 0.025 or abs(err) > 0.10:
                v = min(v, 0.10)
            self.send(p, v, limit(2.0*err - 3.0*cross, 0.5), pushing=True)

    def back_off(self):
        p0 = self.wait_pose()
        for p in self.poses(8):
            forward, side = project(p, p0, p0[2])
            if abs(side) > 0.04 or forward > 0.025:
                raise MissionError('withdrawal deviated from push line')
            left = 0.25 + forward
            if left <= 0:
                self.stop()
                return
            self.send(p, -min(0.15, math.sqrt(0.04**2 + 0.5*left)), 0.0)

    def observation(self, frame, final):
        """Detector publishes confirmed 3-D tracks in base_footprint, with covariance."""
        matches = [d for d in frame.detections if d.results and
                   d.results[0].hypothesis.class_id == self.color + '_cube']
        if len(matches) != 1:
            return None
        det = matches[0]
        fx, fy = det.bbox.center.position.x, det.bbox.center.position.y
        result = det.results[0]
        variances = [result.pose.covariance[i] for i in (0, 7)]
        if (not det.id or not all(math.isfinite(a) for a in (fx, fy, *variances))
                or min(variances) < 0 or fx <= 0):
            return None
        return self.to_arena(frame.header.stamp, det.id, fx, fy, math.sqrt(max(variances)), final)

    def to_arena(self, stamp, track, fx, fy, uncertainty, final):
        p = self.pose(stamp)
        if p is None:
            return None
        if final:
            if self.amcl is None or not 0 <= self.sim-seconds(self.amcl.header.stamp) <= 3.0:
                return None
            var = [self.amcl.pose.covariance[i] for i in (0, 7, 35)]
            if not all(math.isfinite(v) and v >= 0 for v in var):
                return None
            # A rotation of the base also displaces a camera-derived map point.
            uncertainty += math.sqrt(max(var[:2])) + math.hypot(fx, fy)*math.sqrt(var[2])
        c, s = math.cos(p[2]), math.sin(p[2])
        return Observation(seconds(stamp), track, p[0]+c*fx-s*fy, p[1]+s*fx+c*fy, uncertainty)

    def on_image(self, msg):
        self.images.append(msg)

    def on_info(self, msg):
        self.info = msg

    def target_image_observation(self, image, info):
        """Recover the cube silhouette when its same-hue floor patch joins it.

        All three cube materials are more saturated than their matching floor
        patches. Use only a resolvable split in the observed saturation values.
        The original calibrated ground/top reprojection must still identify
        one complete 18 cm cube. The expected zone never supplies its position.
        """
        if (image.encoding not in ('rgb8', 'bgr8') or image.step < image.width*3
                or len(image.data) < image.step*image.height
                or info.header.frame_id != image.header.frame_id
                or (info.width, info.height) != (image.width, image.height)
                or abs(seconds(info.header.stamp)-seconds(image.header.stamp)) > 0.5):
            return None
        cal = calibration_from_info(info)
        if cal is None:
            return None
        try:
            t = self.tf.lookup_transform('base_footprint', image.header.frame_id,
                                         Time.from_msg(image.header.stamp)).transform
        except TransformException:
            return None
        rotation = rotation_from_quaternion(t.rotation)
        origin = np.array([t.translation.x, t.translation.y, t.translation.z])
        if rotation is None or not np.all(np.isfinite(origin)):
            return None
        pixels = np.frombuffer(image.data, np.uint8, count=image.height*image.step)
        pixels = pixels.reshape(image.height, image.step)[:, :image.width*3]
        pixels = pixels.reshape(image.height, image.width, 3)
        bgr = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR) if image.encoding == 'rgb8' else pixels
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        low, high = RANGES[self.color]
        mask = cv2.inRange(hsv, low, high)
        if self.color == 'red':
            mask |= cv2.inRange(hsv, (170, 90, 45), (179, 255, 255))
        saturation = hsv[:, :, 1]
        values = saturation[mask != 0]
        if values.size < 1000:
            return None
        cut, _ = cv2.threshold(values.reshape(-1, 1), 0, 255,
                               cv2.THRESH_BINARY | cv2.THRESH_OTSU)
        floor, cube = values[values <= cut], values[values > cut]
        if min(floor.size, cube.size) < 240 or np.median(cube)-np.median(floor) < 6:
            return None
        mask[saturation <= cut] = 0
        isolated = cv2.bitwise_and(bgr, bgr, mask=mask)
        candidates = detect_cube_candidates(isolated, cal['k'][0, 0], cal['k'][0, 2])
        fixes = []
        for item in candidates:
            if item['color'] != self.color or item['partial_view']:
                continue
            est = estimate_cube(item, cal, rotation, origin)
            if not est.get('valid') or est['geometry_confidence'] < 0.75:
                continue
            # The calibrated height check also rejects a flat target. Check
            # the observed horizontal size against a square seen at any yaw.
            fx, fy = est['center_position_base_m']
            front = np.asarray(est['surface_position_base_m'])
            optical_depth = (rotation.T @ (np.array([*front, 0.0]) - origin))[2]
            width = item['bbox'][2] * optical_depth / cal['k'][0, 0]
            if not 0.14 <= width <= 2*CUBE_RADIUS + 0.025:
                continue
            fix = self.to_arena(image.header.stamp, self.color + '_silhouette', fx, fy,
                                est['position_uncertainty_m'], True)
            if fix is not None:
                fixes.append(fix)
        return fixes[0] if len(fixes) == 1 else None

    def verify_delivery(self, zone):
        # Normal case uses only the confirmed detector stream. Subscribe to
        # full-size images only during the stationary fallback.
        fix = self.measure_cube(zone, final=True)
        if fix is not None:
            return fix
        self.get_logger().info('Checking cube silhouette against the matching floor patch')
        self.images.clear()
        self.info = None
        image_sub = self.create_subscription(Image, '/camera/image_raw', self.on_image, 1)
        info_sub = self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 1)
        try:
            return self.measure_cube(zone, final=True, use_image=True)
        finally:
            self.destroy_subscription(image_sub)
            self.destroy_subscription(info_sub)
            self.images.clear()
            self.info = None

    def measure_cube(self, expected, final=False, use_image=False):
        """Three distinct consistent images; only first-approach acquisition can fall back."""
        samples = deque(maxlen=3)
        start = self.sim
        # A terminal observation must have been exposed AFTER the full withdrawal.
        after = start if final else start - 0.20
        timeout = 3.0 if use_image else 1.0
        deadline = time.monotonic() + 4*timeout + 1
        last_issue = 'no confirmed 3-D track'
        frames = self.images if use_image else self.camera
        while self.sim-start < timeout and time.monotonic() < deadline:
            self.tick()
            while frames:
                frame = frames[0]
                stamp = seconds(frame.header.stamp)
                recent = stamp > after and self.sim-stamp <= 0.45
                if recent:
                    # Hold this frame briefly for bracketing TF/calibration.
                    if (stamp > self.sim or (use_image and self.info is None)
                            or not self.tf.can_transform('map', 'base_footprint',
                                                         Time.from_msg(frame.header.stamp))):
                        break
                frames.popleft()
                if not recent:
                    continue
                after = stamp
                obs = (self.target_image_observation(frame, self.info) if use_image
                       else self.observation(frame, final))
                if obs is None:
                    samples.clear()
                    continue
                if (samples and (obs.track != samples[-1].track
                                 or stamp-samples[-1].stamp > 0.35
                                 or any(math.hypot(obs.x-o.x, obs.y-o.y) > 0.025
                                        for o in samples))):
                    samples.clear()
                if final:
                    offset = max(abs(obs.x-expected[0]), abs(obs.y-expected[1]))
                    if offset-obs.uncertainty > ZONE_HALF:
                        raise MissionError('camera observed cube outside target')
                    if offset + CUBE_RADIUS + obs.uncertainty > ZONE_HALF:
                        last_issue = 'observed cube or its uncertainty extends beyond target'
                        samples.clear()
                        continue
                elif math.dist((obs.x, obs.y), expected) > 0.35:
                    # An observed cube far from the known start invalidates the approach.
                    raise MissionError('observed cube disagrees with route start')
                samples.append(obs)
                if len(samples) == samples.maxlen:
                    x, y = mean(o.x for o in samples), mean(o.y for o in samples)
                    u = max(o.uncertainty + math.hypot(o.x-x, o.y-y) for o in samples)
                    return Observation(stamp, obs.track, x, y, u)
        if use_image:
            raise MissionError('delivery unverified: ' + last_issue)
        if final:
            return None
        if self.sim-self.last_frame > 0.50:
            raise MissionError('camera stream stale during acquisition')
        self.get_logger().warn('No stable camera fix; using original nominal approach')
        return None

    def segment(self, index, spec):
        start, end, dapp, waypoints, mode = spec
        self.stage = '%s segment %d' % (self.color, index)
        self.status(self.stage)
        h = math.atan2(end[1]-start[1], end[0]-start[0])
        approach = (start[0]-dapp*math.cos(h), start[1]-dapp*math.sin(h))
        pts = [(x, y, math.radians(deg)) for x, y, deg in waypoints]
        if mode == 'ara':
            self.navigate(pts)
            self.go_to(approach)
        elif mode:
            if isinstance(mode, list):
                for point in mode:
                    self.go_to(point)
            self.go_to(approach)
        else:
            self.navigate(pts + [(*approach, h)])

        center = start
        self.turn(h)
        if index == 1:
            fix = self.measure_cube(start)
            if fix is not None:
                center = (fix.x, fix.y)
        heading = math.atan2(end[1]-center[1], end[0]-center[0])
        c, s = math.cos(heading), math.sin(heading)
        p = self.wait_pose()
        along, side = project(p, center, heading)
        # The original lead-in gate includes yaw, lateral error and standoff.
        if not (abs(side) < 0.025 and abs(wrap(heading-p[2])) < 0.15
                and -along > CONTACT + 0.05):
            lead = min(0.50, dapp)
            self.go_to((center[0]-lead*c, center[1]-lead*s))
        self.turn(heading)
        # Rotation about the offset axle can move the chassis centre. Check
        # the original alignment conditions at the actual post-turn pose.
        p = self.wait_pose()
        along, side = project(p, center, heading)
        if abs(side) >= 0.025 or -along <= CONTACT + 0.05:
            lead = min(0.50, dapp)
            self.go_to((center[0]-lead*c, center[1]-lead*s))
            self.turn(heading)
            p = self.wait_pose()
            along, side = project(p, center, heading)
            if abs(side) >= 0.035 or -along <= CONTACT + 0.05:
                raise MissionError('cannot establish push line')
        self.push_line(center, heading, (end[0]-CONTACT*c, end[1]-CONTACT*s))
        self.back_off()

    def run(self):
        self.ready()
        for self.color in ORDER:
            self.camera.clear()
            _, zone, route = ROUTES[self.color]
            for index, spec in enumerate(route, 1):
                self.segment(index, spec)
            self.stage = self.color + ' verification'
            observed = self.verify_delivery(zone)
            # Check the combined multi-frame envelope as well as individual frames.
            if (max(abs(observed.x-zone[0]), abs(observed.y-zone[1]))
                    + observed.uncertainty + CUBE_RADIUS > ZONE_HALF):
                raise MissionError('combined observations do not establish containment')
            elapsed = self.sim - self.start_sim
            self.delivered[self.color] = (observed, elapsed)
            self.status('%s verified at (%.3f, %.3f), %.1f sim s, %d/3'
                        % (self.color, observed.x, observed.y, elapsed, len(self.delivered)))
        self.tick()
        self.stop()
        self.status('SUCCESS 3/3 green,red,blue verified in %.1f sim s'
                    % (self.sim-self.start_sim))

    def halt(self):
        self.nav_active = False
        self.armed = False
        self.stop()
        # A request can still be in flight when the clock expires or E-stop
        # arrives. Never forward commands during acceptance/cancellation.
        deadline = time.monotonic() + 2.0
        if self.pending_goal is not None:
            while rclpy.ok() and not self.pending_goal.done() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.025)
            if self.pending_goal.done():
                self.goal = self.pending_goal.result()
            else:
                self.get_logger().warn('Nav2 goal acceptance still unknown at shutdown')
        if self.goal is not None and self.goal.accepted and rclpy.ok():
            cancel = self.goal.cancel_goal_async()
            deadline = time.monotonic() + 2.0
            while rclpy.ok() and not cancel.done() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.025)
            if not cancel.done() or not cancel.result().goals_canceling:
                self.get_logger().warn('Nav2 cancellation not acknowledged')
        self.stop()


def main():
    rclpy.init()
    node = CubePusher()
    result = 1
    try:
        node.run()
        result = 0
    except (Exception, KeyboardInterrupt) as exc:
        node.stop()
        elapsed = node.sim-node.start_sim if node.start_sim is not None else 0.0
        if rclpy.ok():
            node.status('ABORT %s; %d/3 verified; %.1f sim s; %s'
                        % (node.stage, len(node.delivered), elapsed, exc))
    finally:
        try:
            if rclpy.ok():
                node.halt()
        except (ExternalShutdownException, KeyboardInterrupt):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    return result


if __name__ == '__main__':
    raise SystemExit(main())
