#!/usr/bin/env python3
"""Competition final. Seven push segments from iclal1/robotik e2e91ac.
Arena coordinates are map coordinates plus START. Only the selected cube can
enter the blade during a verified push or straight withdrawal.
"""
import json
import math
import time

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String
from tf2_ros import Buffer, TransformListener
from cube_vision import RANGES

START = (-2.40, -1.40)
HALF = 0.09                  # cube half size
FRONT = 0.2375               # base centre -> pusher face
CONTACT = HALF + FRONT       # robot centre - cube centre at contact
MAX_V, MAX_W = 0.32, 1.0     # node-side command limits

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
CUBE_RADIUS = math.sqrt(2) * HALF
DRIVE = '/model/pusher_robot/cmd_vel'


class MissionStop(RuntimeError):
    """Motion could not be completed within the checked envelope."""


class ContactLost(Exception):
    """The next motion must be a stop and a checked withdrawal."""


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clip(value, limit):
    return max(-limit, min(limit, value))


def stamp(message):
    return message.sec + message.nanosec * 1e-9


def arena_xy(pose, point):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c*point[0] - s*point[1], y + s*point[0] + c*point[1]


class CubePusher(Node):
    def __init__(self):
        super().__init__('cube_pusher_competition_final_v2')
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.navp = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self.bt_state = self.create_client(GetState, '/bt_navigator/get_state')
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 1)
        self.status = self.create_publisher(String, '/cube_pusher/status', 5)
        self.cloud = self.create_publisher(PointCloud2, '/nav2/cube_obstacles', 1)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.color = None
        self.centers = {color: route[2][0][0] for color, route in ROUTES.items()}
        self.camera = {}
        self.map_obstacles = self.amcl = None
        self.moving_cube = False
        self.info = self.band = self.scan = self.odom = None
        self.nav_cmd = None
        self.nav_active = False
        self.ready = False
        self.goal_handle = None
        self.estop = False
        self.guard_seen = self.drive_seen = -math.inf
        self.graph_ok = False
        self.last_graph = self.last_cloud = -math.inf
        self.sim_last = 0.
        self.clock_seen = time.monotonic()
        self.activity = self.hold = None
        self.create_subscription(Twist, '/nav2_cmd_vel', self.on_nav, 1)
        self.create_subscription(Twist, DRIVE, self.on_drive, 1)
        self.create_subscription(Bool, '/emergency_stop', self.on_estop, 1)
        self.create_subscription(Bool, '/competition/guard_ready', self.on_guard, 1)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 lambda m: setattr(self, 'amcl', m), 5)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/cube_detector/status', self.on_camera, 1)
        self.create_subscription(CameraInfo, '/camera/camera_info',
                                 lambda m: setattr(self, 'info', m), qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)

    @property
    def sim(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def announce(self, message):
        self.status.publish(String(data=message))
        self.get_logger().info(message)

    def stop(self):
        self.cmd.publish(Twist())
        self.activity = None

    def on_estop(self, msg):
        if msg.data:
            self.estop = True
            self.stop()

    def on_guard(self, msg):
        if msg.data:
            self.guard_seen = time.monotonic()
        else:
            self.on_estop(Bool(data=True))

    def on_nav(self, msg):
        if self.nav_active:
            self.nav_cmd = self.sim, msg

    def on_drive(self, msg):
        if abs(msg.linear.x) + abs(msg.angular.z) > .005:
            self.drive_seen = self.sim

    def on_camera(self, msg):
        data = json.loads(msg.data)
        if data.get('frame_id') == 'base_footprint':
            self.camera = data

    def on_map(self, msg):
        info = msg.info
        if msg.header.frame_id != 'map' or not info.width or not info.height:
            return
        grid = np.asarray(msg.data).reshape(info.height, info.width)
        iy, ix = np.nonzero((grid < 0) | (grid >= 65))
        # The saved map has an unrotated origin. Include its outside border.
        yy, xx = np.indices((info.height+2, info.width+2))
        edge = (xx == 0) | (yy == 0) | (xx == info.width+1) | (yy == info.height+1)
        x = np.r_[ix, xx[edge]-1]
        y = np.r_[iy, yy[edge]-1]
        self.map_obstacles = (
            (x+.5)*info.resolution + info.origin.position.x + START[0],
            (y+.5)*info.resolution + info.origin.position.y + START[1],
            info.resolution/math.sqrt(2))

    def on_scan(self, msg):
        ranges = np.asarray(msg.ranges, dtype=float)
        if (msg.header.frame_id != 'lidar_link' or len(ranges) < 2 or
                (len(ranges)-1)*msg.angle_increment < 2*math.pi-.025 or
                np.any(np.isnan(ranges) | (ranges < msg.range_min))):
            self.scan = None
            return
        # This scanner is centered in XY and above the 18 cm cubes. All
        # returns are obstacles, including any in front of the selected cube.
        near = np.flatnonzero(ranges < 1.25)
        angles = msg.angle_min + near*msg.angle_increment
        self.scan = (stamp(msg.header.stamp), ranges[near]*np.cos(angles),
                     ranges[near]*np.sin(angles))

    def on_image(self, msg):
        # A narrow strip through the upper part of a nearby cube remains
        # visible when its ground edge is clipped or merges with a target.
        # Use only within the final approach; the ordinary detector supplies
        # the full-frame observations and calibrated ground-plane estimates.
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
        fits = []
        if a > 1 and b < msg.width-1:
            fx = info.k[0]*(math.cos(pitch)-slope*math.sin(pitch))
            lo, hi = (info.k[2]-b)/fx, (info.k[2]-a)/fx
            for theta in np.linspace(0., math.pi/2, 19):
                c, s = math.cos(theta), math.sin(theta)
                low_extent = HALF*(abs(s-lo*c) + abs(c+lo*s))
                high_extent = HALF*(abs(s-hi*c) + abs(c+hi*s))
                dx = (low_extent + high_extent)/(hi-lo)
                fits.append((.205 + dx, lo*dx + low_extent))
        self.band = stamp(msg.header.stamp), a/msg.width, b/msg.width, fits

    def check_graph(self):
        def writers(topic):
            return sorted(e.node_name for e in self.get_publishers_info_by_topic(topic))

        def readers(topic):
            return {e.node_name for e in self.get_subscriptions_info_by_topic(topic)}

        self.graph_ok = (writers('/cmd_vel') == [self.get_name()]
                         and writers(DRIVE) == ['cmd_vel_guard']
                         and 'cmd_vel_guard' in readers('/cmd_vel')
                         and 'core_bridge' in readers(DRIVE)
                         and set(writers('/nav2_cmd_vel')) == {'controller_server', 'behavior_server'}
                         and self.get_name() in readers('/nav2_cmd_vel'))

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return None
        if not -.35 <= self.sim-stamp(t.header.stamp) <= .45:
            return None
        q = t.transform.rotation
        p = (t.transform.translation.x+START[0], t.transform.translation.y+START[1],
             2*math.atan2(q.z, q.w))
        return p if all(math.isfinite(v) for v in p) else None

    def tick(self):
        rclpy.spin_once(self, timeout_sec=.025)
        now, wall = self.sim, time.monotonic()
        if self.estop:
            raise MissionStop('Emergency stop latched')
        if now < self.sim_last or now >= 480.:
            raise MissionStop('Simulation clock reset or 480 s arena limit reached')
        if now > self.sim_last:
            self.clock_seen = wall
            self.sim_last = now
        if wall-self.clock_seen > (5. if self.ready else 120.):
            raise MissionStop('Simulation clock unavailable')
        if wall-self.last_graph > .5:
            self.check_graph()
            self.last_graph = wall
        if now-self.last_cloud > .25:
            self.publish_obstacles()
            self.last_cloud = now

    def publish_obstacles(self):
        # Nav2's existing scan layer clears these cells as cubes move. Publish
        # the currently stationary objects during navigation and staging only.
        header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
        points = [(x-START[0]+dx, y-START[1]+dy, HALF)
                  for color, (x, y) in self.centers.items()
                  if not (self.moving_cube and color == self.color)
                  for dx in (-HALF, 0., HALF) for dy in (-HALF, 0., HALF)]
        self.cloud.publish(point_cloud2.create_cloud_xyz32(header, points))

    def input_issue(self):
        sim = self.sim
        if not self.graph_ok or time.monotonic()-self.guard_seen > .65:
            return 'command graph or guard heartbeat'
        if self.scan is None or not -.05 <= sim-self.scan[0] <= .35:
            return '360-degree lidar'
        if self.odom is None or not -.05 <= sim-stamp(self.odom.header.stamp) <= .35:
            return 'odometry'
        if self.map_obstacles is None or self.amcl is None:
            return 'saved map or AMCL pose'
        if not all(0. < self.amcl.pose.covariance[i] <= .25 for i in (0, 7, 35)):
            return 'AMCL covariance'
        ts = self.camera.get('stamp')
        if (not ts or self.camera.get('perception_state') == 'invalid_perception' or
                not -.05 <= sim-(ts['sec']+ts['nanosec']*1e-9) <= .65):
            return 'camera stream'
        if self.pose() is None:
            return 'AMCL transform'
        return None

    def wait_ready(self):
        self.announce('Waiting for Nav2, localization, sensors and guarded drive path')
        deadline = time.monotonic()+150.
        query, next_poll = None, 0.
        while time.monotonic() < deadline:
            self.tick()
            if (self.sim and self.nav.server_is_ready() and self.navp.server_is_ready()
                    and self.bt_state.service_is_ready() and not self.input_issue()):
                if query is not None and query.done():
                    if query.result().current_state.label == 'active':
                        self.ready = True
                        return
                    query = None
                if query is None and time.monotonic() >= next_poll:
                    query = self.bt_state.call_async(GetState.Request())
                    next_poll = time.monotonic()+.3
        raise MissionStop('Startup timed out: '+str(self.input_issue() or 'Nav2 actions'))

    def cycle(self):
        # Emit at most one control command per 50 ms of simulation. Service
        # DDS at full rate between commands, including while the robot rests.
        start = self.sim
        while self.sim-start < .05:
            self.tick()
        issue = self.input_issue()
        if issue:
            self.stop()
        while issue:
            if self.sim-start > 4.:
                raise MissionStop('Missing or stale '+issue)
            self.tick()
            issue = self.input_issue()
        return self.pose()

    def observations(self, color):
        return [item for item in self.camera.get('detections', [])
                if item.get('color') == color and item.get('valid')
                and item.get('position_uncertainty_m', 1.) <= .13
                and item.get('confidence', 0.) >= .60
                and (not item.get('partial_view') or item.get('contact_edge'))]

    def clearance(self, pose, v, w, contact):
        # Sweep the chassis, blade and optional load through the command and
        # braking interval. Account for rotation about the offset drive axle.
        # Margin includes scan age and motion since the latest scan.
        age = max(0., self.sim-self.scan[0])
        margin = .018 + age*(abs(v) + .30*abs(w))
        _, sx, sy = self.scan
        cx, cy, cube_radii = [], [], []
        c, s = math.cos(pose[2]), math.sin(pose[2])
        for color, center in self.centers.items():
            if contact and color == self.color:
                continue
            dx, dy = center[0]-pose[0], center[1]-pose[1]
            cx.append(c*dx+s*dy)
            cy.append(-s*dx+c*dy)
            cube_radii.append(CUBE_RADIUS+.018)
            for item in self.camera.get('detections', []):
                if item.get('color') != color:
                    continue
                if item.get('valid'):
                    # Even a side-cropped range is an obstacle estimate.
                    bx, by = item['center_position_base_m']
                    cx.append(bx)
                    cy.append(by)
                    cube_radii.append(CUBE_RADIUS+item['position_uncertainty_m'])
                elif not self.uncertain_clear(item, pose, color, v, w):
                    return False
        # Separate the selected cube's authorized contact from every other cube.
        mx, my, cell_radius = self.map_obstacles
        local = (np.abs(mx-pose[0]) < .85) & (np.abs(my-pose[1]) < .85)
        dx, dy = mx[local]-pose[0], my[local]-pose[1]
        ox, oy = np.r_[sx, cx, c*dx+s*dy], np.r_[sy, cy, -s*dx+c*dy]
        radius = np.r_[np.zeros(len(sx)), cube_radii,
                       np.full(len(dx), cell_radius)]
        linear = v*(.32+abs(v)/2.)
        angular = w*(.32+abs(w)/4.)
        for f in np.linspace(0., 1., 6):
            a = f*angular
            c, s = math.cos(a), math.sin(a)
            px = f*linear*math.cos(a/2)+.05*(c-1.)
            py = f*linear*math.sin(a/2)+.05*s
            dx, dy = ox-px, oy-py
            x, y = c*dx+s*dy, -s*dx+c*dy
            # Rounded Minkowski expansion of each rectangle by object radius.
            def blocked(rear, front, width):
                ex = np.maximum(np.maximum(rear-x, x-front), 0.)
                ey = np.maximum(np.abs(y)-width, 0.)
                return np.any(ex*ex+ey*ey <= (radius+margin)**2)
            if blocked(-.20, .20, .1675) or blocked(.20, FRONT, .12):
                return False
            if contact == 'push' and blocked(FRONT, CONTACT+CUBE_RADIUS, CUBE_RADIUS):
                return False
        return True

    def uncertain_clear(self, item, pose, color, v, w):
        """Resolve a partial RGB candidate against the fixed, one-cube layout."""
        if v < 0 and abs(w) < .25:
            return True  # withdrawing from the forward camera, rear sweep still checked
        bounds = item.get('tentative_center_range_bounds_m')
        if bounds and bounds[0] > .58+abs(v)*.5:
            return True
        info = self.info
        if info is None:
            return False
        x, y, width, height = item['bbox']
        # Project the observed box against the known cube or the flat colored
        # zone. The cube already has an exclusion in this command's sweep.
        # A new, unexplained near-field candidate must hold the robot.
        def projected(px, py, z):
            dx, dy = px-pose[0], py-pose[1]
            forward = math.cos(pose[2])*dx+math.sin(pose[2])*dy-.205
            right = math.sin(pose[2])*dx-math.cos(pose[2])*dy
            down = .195-z
            depth = math.cos(.20)*forward+math.sin(.20)*down
            if depth < .05:
                return None
            return (info.k[2]+info.k[0]*right/depth,
                    info.k[5]+info.k[4]*(math.cos(.20)*down-math.sin(.20)*forward)/depth)

        for (px, py), radius, levels in ((self.centers[color], CUBE_RADIUS+.06, (0., .18)),
                                         (ROUTES[color][1], .32, (0.,))):
            pixels = [projected(px+dx, py+dy, z) for dx in (-radius, radius)
                      for dy in (-radius, radius) for z in levels]
            pixels = [p for p in pixels if p is not None]
            if pixels:
                u, t = zip(*pixels)
                if (min(u)-16 <= x and x+width <= max(u)+16 and
                        min(t)-16 <= y and y+height <= max(t)+16):
                    return True
        return False

    def command(self, pose, v, w, contact=None):
        if not math.isfinite(v) or not math.isfinite(w):
            raise MissionStop('Nonfinite command')
        v, w = clip(v, MAX_V), clip(w, MAX_W)
        if not v and not w:
            self.stop()
            self.hold = None
            return
        if not self.clearance(pose, v, w, contact):
            self.stop()
            if self.hold is None:
                self.hold = self.sim
            if self.sim-self.hold > (8. if self.nav_active else 1.5):
                raise MissionStop('Obstacle in commanded stopping footprint')
            return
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
        self.cmd.publish(msg)

    def pose_msg(self, x, y, yaw):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = x-START[0], y-START[1]
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        return ps

    def run_goal(self, client, goal):
        pending = client.send_goal_async(goal)
        start = self.sim
        while not pending.done():
            self.tick()
            if self.sim-start > 8.:
                raise MissionStop('Nav2 did not acknowledge goal')
        handle = pending.result()
        if not handle.accepted:
            return False
        self.goal_handle = handle
        result = handle.get_result_async()
        self.nav_active, self.nav_cmd = True, None
        try:
            while not result.done():
                p = self.cycle()
                if result.done():
                    break
                if self.sim-start > 130.:
                    raise MissionStop('Nav2 leg timed out')
                if self.nav_cmd and self.sim-self.nav_cmd[0] <= .30:
                    cmd = self.nav_cmd[1]
                    self.command(p, cmd.linear.x, cmd.angular.z)
                else:
                    self.stop()
            return result.result().status == GoalStatus.STATUS_SUCCEEDED
        finally:
            self.nav_active, self.nav_cmd = False, None
            self.stop()
            if not result.done():
                handle.cancel_goal_async()
            self.goal_handle = None

    def nav2_go(self, points):
        if len(points) > 1:
            goal = NavigateThroughPoses.Goal()
            goal.poses = [self.pose_msg(*p) for p in points]
            if self.run_goal(self.navp, goal):
                return
            self.announce('Nav2 through-poses goal ended; retrying staging points individually')
        for p in points:
            goal = NavigateToPose.Goal()
            goal.pose = self.pose_msg(*p)
            if not self.run_goal(self.nav, goal):
                raise MissionStop('Nav2 could not reach staging pose '+str(p[:2]))

    def turn(self, heading, tol=.025):
        start = self.sim
        while self.sim-start < 18.:
            p = self.cycle()
            error = wrap(heading-p[2])
            if abs(error) < tol:
                self.stop()
                return
            w = math.copysign(max(.10, min(.80, 1.65*abs(error))), error)
            self.command(p, 0., w)
        raise MissionStop('Turn did not reach heading')

    def go_to(self, x, y, tol=.022, axle=False):
        # Original forward/reverse selection and short straight reposition.
        # Small heading corrections keep the endpoint inside its tolerance.
        p = self.cycle()
        def error_xy(pose):
            px, py = arena_xy(pose, (-.05, 0.)) if axle else pose[:2]
            return x-px, y-py

        dx, dy = error_xy(p)
        if math.hypot(dx, dy) <= tol:
            return
        yaw = math.atan2(dy, dx)
        reverse = abs(wrap(yaw-p[2])) > math.pi/2
        direction = -1. if reverse else 1.
        self.turn(wrap(yaw+math.pi) if reverse else yaw, tol=.04)
        start = self.sim
        while self.sim-start < 18.:
            p = self.cycle()
            dx, dy = error_xy(p)
            distance = math.hypot(dx, dy)
            if distance <= tol:
                self.stop()
                return
            desired = math.atan2(direction*dy, direction*dx)
            error = wrap(desired-p[2])
            speed = min(.19, .65*distance+.025)*max(0., math.cos(error))
            self.command(p, direction*speed, clip(1.8*error, .6))
        raise MissionStop('Short move did not reach staging point')

    def back_off(self, distance=.25):
        start = self.sim
        x, y, yaw = self.cycle()
        while self.sim-start < 9.:
            p = self.cycle()
            left = distance + (p[0]-x)*math.cos(yaw) + (p[1]-y)*math.sin(yaw)
            if left <= .004:
                self.stop()
                return
            self.command(p, -min(.18, .8*left+.035), clip(1.5*wrap(yaw-p[2]), .22),
                         contact='withdraw')
        raise MissionStop('Withdrawal did not reach observation distance')

    def measure_cube(self, expected, window=1.4):
        """Independent, stationary RGB frames. Return center and XY error estimate."""
        self.stop()
        start = self.sim
        last_det = last_band = -1.
        samples, silhouettes = [], []
        while self.sim-start < window:
            p = self.cycle()
            ts = self.camera['stamp']
            t = ts['sec']+ts['nanosec']*1e-9
            if t > max(start+.10, last_det):
                last_det = t
                candidates = [item for item in self.observations(self.color)
                              if item['center_position_base_m'][0] > 0.]
                if len(candidates) == 1:
                    item = candidates[0]
                    xy = arena_xy(p, item['center_position_base_m'])
                    if math.dist(xy, expected) <= .32:
                        samples.append((*xy, item['position_uncertainty_m']))
            if self.band and self.band[0] > max(start+.10, last_band):
                last_band, _, _, fits = self.band
                if fits:
                    locations = np.array([arena_xy(p, xy) for xy in fits])
                    lo, hi = locations.min(axis=0), locations.max(axis=0)
                    xy = (lo+hi)/2
                    if math.dist(xy, expected) < .28 and max(f[0] for f in fits) < 1.12:
                        silhouettes.append((*xy, float(max(hi-lo)/2)+.026))
            if len(samples) >= 4 or (len(silhouettes) >= 5 and self.sim-start > .55):
                break
        data = samples if len(samples) >= 2 else silhouettes
        if len(data) < 2:
            raise ContactLost('No repeatable RGB location at standoff')
        points = np.asarray(data)
        center = np.median(points[:, :2], axis=0)
        spread = np.max(np.abs(points[:, :2]-center))
        if spread > .055:
            raise ContactLost('Inconsistent stationary RGB observations')
        return tuple(center), float(spread+np.median(points[:, 2]))

    def acquire(self, expected):
        try:
            return self.measure_cube(expected)
        except ContactLost:
            # A second view is bounded in distance and uses the rear scan.
            self.announce(self.color+' outline unclear; taking a second view')
            self.back_off(.09)
            try:
                return self.measure_cube(expected, window=2.)
            except ContactLost as exc:
                raise MissionStop(str(exc)) from exc

    def push_line(self, center, heading, end):
        """Stop the push for a stationary RGB check; this step cannot certify delivery."""
        ux, uy = math.cos(heading), math.sin(heading)
        start = self.sim
        evidence_at = None
        off_since = None
        best_left = math.inf
        last_progress = start
        while True:
            p = self.cycle()
            x, y, yaw = p
            along = (x-center[0])*ux + (y-center[1])*uy
            cross = -(x-center[0])*uy + (y-center[1])*ux
            left = (end[0]-x)*ux + (end[1]-y)*uy
            heading_error = wrap(heading-yaw)
            if abs(cross) > .085 or abs(heading_error) > .29:
                raise ContactLost('Robot left the aligned push corridor')
            # Half a saved-map cell is close enough to stop the blade and look.
            # The caller still measures the cube and applies the original bounds.
            if left <= .025:
                self.stop()
                self.announce(f'{self.color} push endpoint: {left:.3f} m along-line residual; checking RGB')
                return
            if left <= best_left-.015:
                best_left, last_progress = left, self.sim
            elapsed = self.sim-start
            # At the tail of the push, stop creeping if localization shows
            # less than 1.5 cm additional progress in three simulated seconds.
            near_stall = left <= .13 and self.sim-last_progress >= 3.
            if elapsed >= 65. or (near_stall and self.hold is None):
                self.stop()
                if self.hold is not None:
                    raise MissionStop('Push time limit during an obstacle hold')
                reason = 'time limit' if elapsed >= 65. else 'near-end progress stalled'
                # Existing bounded withdrawal/reacquisition handles a shortfall
                # from the blade position as well as a cube already in its zone.
                raise ContactLost(f'Push {reason} at {elapsed:.1f} s: '
                                  f'{left:.3f} m remaining, {cross:.3f} m cross-track')
            speed = .23
            if along < -CONTACT+.08:
                speed = .14   # approach and load the flat blade gently
            elif along > -CONTACT:
                ranged = self.observations(self.color)
                near = any(.25 < item['center_position_base_m'][0] < .45
                           and abs(item['center_position_base_m'][1]) < .075 for item in ranged)
                band = self.band
                visible = band and -.05 <= self.sim-band[0] <= .30
                centered = visible and band[1] < .42 and band[2] > .58 and band[2]-band[1] > .46
                if near or centered:
                    evidence_at = along
                    off_since = None
                else:
                    # Short odometry bridge for missing frames. Time and
                    # distance are both bounded; a wide central crop counts
                    # as contact evidence but never supplies a 3D position.
                    if off_since is None:
                        off_since = self.sim
                    if evidence_at is None:
                        evidence_at = along
                    if along-evidence_at > .22 or self.sim-off_since > 1.7:
                        raise ContactLost('Selected cube lost from blade view')
                    speed = .14
            self.command(p, min(speed, .45*left+.032),
                         clip(2.*heading_error-3.*cross, .50), contact='push')

    def align_push(self, center, goal, lead):
        h = math.atan2(goal[1]-center[1], goal[0]-center[0])
        ux, uy = math.cos(h), math.sin(h)
        p = self.cycle()
        dx, dy = p[0]-center[0], p[1]-center[1]
        side, behind = -dx*uy+dy*ux, -dx*ux-dy*uy
        if not (abs(side) < .025 and abs(wrap(h-p[2])) < .15 and behind > CONTACT+.05):
            # The final in-place turn is about the axle, 5 cm aft of the
            # chassis center. Stage that pivot so the blade ends on the line.
            self.go_to(center[0]-(lead+.05)*ux, center[1]-(lead+.05)*uy, axle=True)
        self.turn(h)
        p = self.cycle()
        dx, dy = p[0]-center[0], p[1]-center[1]
        if abs(-dx*uy+dy*ux) > .050 or not CONTACT+.025 < -dx*ux-dy*uy < 1.0:
            raise MissionStop('Blade failed to align behind selected cube')
        self.moving_cube = True
        self.push_line(center, h, (goal[0]-CONTACT*ux, goal[1]-CONTACT*uy))

    def inside(self, center, error):
        zone = ROUTES[self.color][1]
        return max(abs(center[i]-zone[i]) for i in (0, 1))+CUBE_RADIUS+error <= .30

    def finish_delivery(self, center, uncertainty):
        zone = ROUTES[self.color][1]
        if not self.inside(center, uncertainty):
            # Reobserve after a short checked withdrawal before moving a cube
            # that may already be inside. Permit one corrective push only.
            self.back_off(.10)
            center, uncertainty = self.acquire(center)
            self.centers[self.color] = center
        if not self.inside(center, uncertainty):
            distance = math.dist(center, zone)
            if not .055 <= distance <= .36:
                raise MissionStop(f'{self.color} target containment uncertain at {center}')
            h = math.atan2(zone[1]-center[1], zone[0]-center[0])
            self.announce(f'{self.color} needs a final centering push ({distance:.2f} m)')
            self.nav2_go([(center[0]-.54*math.cos(h), center[1]-.54*math.sin(h), h)])
            self.turn(h)
            center, _ = self.acquire(center)
            try:
                self.align_push(center, zone, .50)
            except ContactLost:
                self.stop()
            self.back_off()
            center, uncertainty = self.acquire(zone)
            self.centers[self.color] = center
            self.moving_cube = False
        if not self.inside(center, uncertainty):
            raise MissionStop(f'{self.color} target containment unconfirmed at {center}')
        self.announce(f'{self.color} inside target by RGB estimate {center}, '
                      f'center uncertainty {uncertainty:.3f} m')

    def segment(self, index, P, Q, dapp, waypoints, mode, last):
        h = math.atan2(Q[1]-P[1], Q[0]-P[0])
        A = (P[0]-dapp*math.cos(h), P[1]-dapp*math.sin(h))
        self.announce(f'{self.color} segment {index}: {P} -> {Q}')
        pts = [(x, y, math.radians(deg)) for x, y, deg in waypoints]
        if mode == 'ara':
            self.nav2_go(pts)
            self.go_to(*A)
        elif mode:
            for point in mode if isinstance(mode, list) else []:
                self.go_to(*point)
            self.go_to(*A)
        else:
            self.nav2_go(pts + [(*A, h)])
        self.turn(h)
        center, _ = self.acquire(self.centers[self.color])
        ux, uy = math.cos(h), math.sin(h)
        for attempt in range(3):
            self.centers[self.color] = center
            actual_h = math.atan2(Q[1]-center[1], Q[0]-center[0])
            if abs(wrap(actual_h-h)) > .28:
                raise MissionStop('Observed cube requires a push outside the planned corridor')
            try:
                self.align_push(center, Q, min(.50, dapp))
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
        self.wait_ready()
        start = self.sim
        for self.color, (_, _, route) in ROUTES.items():
            self.band = None
            for i, args in enumerate(route, 1):
                self.segment(i, *args, last=(i == len(route)))
        self.stop()
        self.announce(f'All three RGB delivery checks passed in {self.sim-start:.1f} mission '
                      f'seconds (arena clock {self.sim:.1f} s). Robot stopped.')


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
