#!/usr/bin/env python3
"""Experimental race profile of the CURRENT camera-contact safety supervisor.

Only imports contact_control_race (0.10m/s vs 0.05m/s). All emergency-stop,
perception, envelope, scan/path and pipeline checks remain unchanged.
Never run at the same time as the original nav2_safety_supervisor.py.
"""
import json
import math
import signal
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from autonomous_core import (CUBE_RADIUS_M, ROBOT_SWEEP_RADIUS_M, make_grid,
                             path_clear, rate_limit_command)
from cube_tracks import CubeTracks
from contact_control_race import PULSE, SPEED, check_envelope, contained, project, segment_geometry
from push_routes import CONTACT, ROUTES, START
from motion_safety import (INITIAL_CUBE_ZONES, START_WORLD_XY,
                           ZONE_UNCERTAINTY_M, SAFETY_MARGIN_M, camera_candidate_blocks,
                           first_unsafe_path_point,
                           stopping_distance, swept_clearance, payload_scan_clear)


def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def transform_xy(x, y, transform):
    yaw = yaw_of(transform.transform.rotation)
    c, s = math.cos(yaw), math.sin(yaw)
    return (transform.transform.translation.x+c*x-s*y,
            transform.transform.translation.y+s*x+c*y)


def disk_points(x, y, radius, step=.05):
    """Dense occupied disk; inflation and the footprint add Nav2 clearance."""
    reach = math.ceil(radius/step)
    for ix in range(-reach, reach+1):
        for iy in range(-reach, reach+1):
            dx, dy = ix*step, iy*step
            if dx*dx+dy*dy <= radius*radius:
                yield (x+dx, y+dy, .09)


def segment_distance(point, start, end):
    dx, dy = end[0]-start[0], end[1]-start[1]
    length2 = dx*dx+dy*dy
    t = max(0., min(1., ((point[0]-start[0])*dx +
                             (point[1]-start[1])*dy)/length2)) if length2 else 0.
    return math.dist(point, (start[0]+t*dx, start[1]+t*dy))


def inverse_transform_xy(x, y, transform):
    yaw = yaw_of(transform.transform.rotation)
    dx = x-transform.transform.translation.x
    dy = y-transform.transform.translation.y
    return (math.cos(yaw)*dx+math.sin(yaw)*dy,
            -math.sin(yaw)*dx+math.cos(yaw)*dy)


class Nav2SafetySupervisor(Node):
    def __init__(self):
        super().__init__('nav2_safety_supervisor')
        self.declare_parameter('enable_motion', False)
        self.allow_contact = self.declare_parameter('enable_controlled_contact', False).value
        self.declare_parameter('max_linear_mps', .10)
        self.declare_parameter('max_angular_radps', .25)
        self.declare_parameter('passive_cube_drift_mps', .005)
        self.enable_motion = bool(self.get_parameter('enable_motion').value)
        self.max_linear = float(self.get_parameter('max_linear_mps').value)
        self.max_angular = float(self.get_parameter('max_angular_radps').value)
        drift = float(self.get_parameter('passive_cube_drift_mps').value)
        if not 0 < self.max_linear <= .10 or not 0 < self.max_angular <= .25:
            raise ValueError('Nav2 validation speeds must stay at Phase 4C limits')
        if not .005 <= drift <= .02:
            raise ValueError('Passive cube drift bound must be in [.005, .02] m/s')
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # In the unchanged single-robot pre-push arena, cubes are passive and
        # the guarded path prevents contact. Their uncertainty still grows.
        # Pushing mode must use a faster contact-aware model.
        self.tracker = CubeTracks(growth_mps=drift)
        self.map_msg = self.scan = self.odom = self.camera_status = None
        self.amcl_pose = None
        self.plan = None
        self.nav_command = Twist()
        self.nav_command_wall = None
        self.last_command = (0., 0.)
        self.last_tick = time.monotonic()
        self.seen = {}
        self.stamps = {}
        self.emergency_latched = False
        self.safety_halt_latched = False
        self.time_reset_latched = False
        self.motion_ever_commanded = False
        self.reason = 'motion_opt_in_required' if not self.enable_motion else 'awaiting_inputs'
        self.min_scan_margin = None
        self.trajectory = []
        self.reobservation = None
        self.reobservation_state = 'idle'
        self.reobservation_color = None
        self.costmap_refresh_futures = None
        self.costmap_refresh_until = 0.
        reliable = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.contact = None
        self.camera_hold = None
        self.guard_seen = -math.inf
        self.pipeline_ok = False
        self.protected = set()
        self.delivery_status = {}
        self.moved_colors = set()
        self.last_advance = None
        self.used_tokens = set()
        self.segment_tracks = {}
        self.reached_segments = set()
        self.next_segment = {color:1 for color in ROUTES}
        self.contact_result = self.create_publisher(String, '/competition/contact_result', 4)
        self.create_subscription(String, '/competition/contact_request', self.on_contact, 1)
        self.create_subscription(Bool, '/competition/guard_ready', self.on_guard, 1)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, reliable)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self.on_amcl, reliable)
        self.create_subscription(String, '/cube_detector/status',
                                 self.on_camera, reliable)
        self.create_subscription(Path, '/plan', self.on_plan, reliable)
        self.create_subscription(Twist, '/nav2_cmd_vel', self.on_nav_command,
                                 reliable)
        self.create_subscription(Bool, '/emergency_stop', self.on_emergency,
                                 reliable)
        self.create_subscription(String, '/nav2/reobservation_request',
                                 self.on_reobservation_request, reliable)
        self.global_clear = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self.local_clear = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.cloud_pub = self.create_publisher(
            point_cloud2.PointCloud2, '/nav2/cube_obstacles', 2)
        self.status_pub = self.create_publisher(String, '/nav2/safety_status', 2)
        self.trajectory_pub = self.create_publisher(Path, '/nav2/trajectory', 1)
        self.marker_pub = self.create_publisher(MarkerArray,
                                                '/nav2/safety_markers', 1)
        self.create_timer(.1, self.control_tick)
        self.create_timer(.2, self.check_pipeline)
        self.create_timer(.2, self.publish_cube_cloud)
        self.create_timer(1., self.report_tick)
        self.cmd_pub.publish(Twist())

    def mark(self, name, stamp):
        value = stamp.sec + stamp.nanosec*1e-9
        if value <= 0:
            return
        old = self.stamps.get(name)
        if old is not None and value < old-.1:
            self.time_reset_latched = True
        if old is not None and value <= old:
            return
        self.stamps[name] = value
        self.seen[name] = time.monotonic()

    def on_map(self, msg):
        self.map_msg = msg
        self.mark('map', msg.header.stamp)

    def on_scan(self, msg):
        self.scan = msg
        self.mark('scan', msg.header.stamp)

    def on_odom(self, msg):
        self.odom = msg
        self.mark('odom', msg.header.stamp)

    def on_amcl(self, msg):
        self.amcl_pose = msg
        self.mark('amcl', msg.header.stamp)

    def on_plan(self, msg):
        if msg.header.frame_id == 'map' and msg.poses:
            self.plan = [(p.pose.position.x, p.pose.position.y)
                         for p in msg.poses]

    def on_nav_command(self, msg):
        self.nav_command = msg
        self.nav_command_wall = time.monotonic()

    def on_emergency(self, msg):
        if msg.data:
            self.emergency_latched = True
            if self.contact:
                self.finish_contact(False, 'emergency_stop_latched')
            self.stop('emergency_stop_latched')

    def on_reobservation_request(self, msg):
        """Arm one camera-facing rotation only after the whole sweep is clear."""
        try:
            request = json.loads(msg.data)
            goal = request['blocked_goal_map_xy']
            if (len(goal) != 2 or not all(math.isfinite(v) for v in goal)):
                raise ValueError('Invalid goal')
        except (KeyError, TypeError, ValueError):
            self.reobservation_state = 'invalid_request'
            return
        now = time.monotonic()
        if (self.contact or not self.enable_motion or self.reobservation is not None or
                self.costmap_refresh_futures is not None or
                now < self.costmap_refresh_until or self.input_failures() or
                any(abs(v) > 1e-5 for v in self.last_command) or
                (self.nav_command_wall is not None and
                 now-self.nav_command_wall < .5 and
                 (abs(self.nav_command.linear.x) > 1e-5 or
                  abs(self.nav_command.angular.z) > 1e-5))):
            self.reobservation_state = 'preconditions_failed'
            return
        map_odom = self.map_transform()
        pose = self.robot_pose(map_odom) if map_odom is not None else None
        if pose is None:
            self.reobservation_state = 'tf_invalid'
            return
        goal_odom = inverse_transform_xy(*goal, map_odom)
        base_odom = self.odom_transform_at(self.odom.header.stamp)
        if base_odom is None:
            self.reobservation_state = 'odom_tf_invalid'
            return
        start_odom = (base_odom.transform.translation.x,
                      base_odom.transform.translation.y)
        candidates = []
        for color, track in self.tracker.tracks.items():
            age = self.tracker.age(color, now)
            if track['inconsistent'] or not track['confirmed'] or age <= 1.2:
                continue
            radius = (ROBOT_SWEEP_RADIUS_M + .10 + CUBE_RADIUS_M +
                      track['uncertainty'] + self.tracker.growth_mps*age)
            distance = segment_distance(track['odom_xy'],start_odom,goal_odom)
            # Start before the exclusion reaches the route. A later request
            # may be impossible because the uncertain disk reaches the robot.
            if distance <= radius + .20:
                candidates.append((distance-radius,color,track))
        if not candidates:
            self.reobservation_state = 'no_stale_track_intersects_route'
            return
        _,color,track = min(candidates)
        target = math.atan2(track['odom_xy'][1]-start_odom[1],
                            track['odom_xy'][0]-start_odom[0])
        base_yaw = yaw_of(base_odom.transform.rotation)
        delta = math.atan2(math.sin(target-base_yaw),math.cos(target-base_yaw))
        if not .10 <= abs(delta) <= 1.8:
            self.reobservation_state = 'observation_angle_unavailable'
            return
        direction = math.copysign(1.,delta)
        grid = self.grid(map_odom)
        nearfield = ROBOT_SWEEP_RADIUS_M + .10 + stopping_distance(0.,1.)
        if camera_candidate_blocks(self.camera_status,nearfield,
                                   self.tracker.tracks,now):
            self.reobservation_state = 'camera_nearfield_unvalidated'
            return
        clear,_,reason = swept_clearance(
            grid,self.scan,pose,0.,direction*.15,horizon=abs(delta)/.15)
        if not clear:
            self.reobservation_state = 'rotation_unsafe_'+reason
            return
        self.reobservation = {'color':color,'direction':direction,
                              'start_yaw':base_yaw,'max_angle':abs(delta)+.08,
                              'started':now,'track_seen':track['seen']}
        self.reobservation_color = color
        self.reobservation_state = 'rotating_to_observe'
        self.last_tick = now

    def start_costmap_refresh(self):
        # Clear only while stopped; the static map, scan, and current cube cloud
        # repopulate the costmaps before any later Nav2 command is admitted.
        self.stop('costmap_refresh_hold')
        if not self.global_clear.service_is_ready() or not self.local_clear.service_is_ready():
            self.reobservation_state = 'costmap_clear_service_unavailable'
            self.costmap_refresh_until = math.inf
            return
        request = ClearEntireCostmap.Request()
        self.costmap_refresh_futures = (
            self.global_clear.call_async(request),
            self.local_clear.call_async(ClearEntireCostmap.Request()))
        self.reobservation_state = 'refreshing_costmaps'

    def refresh_tick(self):
        if self.costmap_refresh_futures is None:
            return False
        self.stop('costmap_refresh_hold')
        if not all(f.done() for f in self.costmap_refresh_futures):
            return True
        if any(f.exception() is not None for f in self.costmap_refresh_futures):
            self.reobservation_state = 'costmap_refresh_failed'
            self.costmap_refresh_until = math.inf
        else:
            self.reobservation_state = 'reobservation_complete'
            self.costmap_refresh_until = time.monotonic()+2.
        self.costmap_refresh_futures = None
        return True

    def odom_transform_at(self, stamp):
        try:
            return self.tf_buffer.lookup_transform('odom', 'base_footprint',
                                                   Time.from_msg(stamp))
        except Exception:
            return None

    def on_camera(self, msg):
        try:
            status = json.loads(msg.data)
        except (ValueError, TypeError):
            self.camera_status = None
            return
        if status.get('frame_id') != 'base_footprint':
            self.camera_status = None
            return
        self.camera_status = status
        stamp = status.get('stamp')
        if not stamp:
            return
        source = TimeMsg(**stamp)
        self.mark('camera', source)
        self.track_camera_frame(status, source)

    def track_camera_frame(self, status, source):
        transform = self.odom_transform_at(source)
        if transform is not None:
            for item in status.get('detections', []):
                if not item.get('valid'):
                    continue
                xy = item.get('center_position_base_m')
                uncertainty = item.get('position_uncertainty_m')
                if xy is None or uncertainty is None:
                    continue
                self.tracker.observe(
                    item.get('color'), transform_xy(*xy, transform),
                    uncertainty, source, time.monotonic(),
                    item.get('track_id'), item.get('confirmed', False),
                    item.get('partial_view', False) and not item.get('contact_edge'))
        self.tracker.note_visibility(
            {item.get('color') for item in status.get('detections', [])
             if item.get('valid')})

    def map_transform(self):
        try:
            transform = self.tf_buffer.lookup_transform('map', 'odom', Time())
            age = (self.get_clock().now()-Time.from_msg(
                transform.header.stamp)).nanoseconds/1e9
            return transform if -.5 <= age <= .6 else None
        except Exception:
            return None

    def robot_pose(self, map_odom):
        try:
            base = self.tf_buffer.lookup_transform('odom', 'base_footprint',
                                                   Time())
            age = (self.get_clock().now()-Time.from_msg(
                base.header.stamp)).nanoseconds/1e9
            if not 0 <= age <= .2:
                return None
            xy = transform_xy(base.transform.translation.x,
                              base.transform.translation.y, map_odom)
            yaw = yaw_of(map_odom.transform.rotation)+yaw_of(
                base.transform.rotation)
            return (xy[0], xy[1], math.atan2(math.sin(yaw), math.cos(yaw)))
        except Exception:
            return None

    def layout_odom(self):
        transform = self.map_transform()
        if transform is None:
            return []
        return [inverse_transform_xy(x, y, transform) for x, y, _ in self.fixed_obstacles()]

    def fixed_obstacles(self, selected=None):
        # Arena coordinates are anchored in the saved map. Wheel odometry
        # accumulates error after turns; never attach a fixed zone to odom.
        for color, (x, y) in zip(('red','green','blue'), INITIAL_CUBE_ZONES):
            if color != selected and color not in self.moved_colors:
                yield x-START[0], y-START[1], ZONE_UNCERTAINTY_M
        for color in self.protected:
            if color != selected:
                x, y = ROUTES[color][1]
                # Any center fully contained in the target lies within this disk.
                yield x-START[0], y-START[1], math.sqrt(2)*(.30-.09)

    def grid(self, map_odom, selected=None):
        info = self.map_msg.info
        origin = info.origin
        obstacles = [(x,y,u,0.) for x,y,u in self.fixed_obstacles(selected)]
        for color, track in self.tracker.tracks.items():
            if color != selected:
                age = self.tracker.age(color, time.monotonic())
                obstacles.append((*transform_xy(*track['odom_xy'],map_odom),
                                  track['uncertainty']+age*self.tracker.growth_mps,0.))
        return make_grid(self.map_msg.data,info.width,info.height,
                         info.resolution,
                         (origin.position.x,origin.position.y,
                          yaw_of(origin.orientation)),obstacles)

    def input_failures(self):
        now = time.monotonic()
        # AMCL publishes a pose only when its motion update threshold is met.
        # Its map->odom transform is refreshed from scans and is checked below.
        limits = {'scan':.35,'camera':.5,'odom':.2}
        failures = [name+'_stale' for name,limit in limits.items()
                    if now-self.seen.get(name,-math.inf)>limit]
        sim_now = self.get_clock().now().nanoseconds*1e-9
        for name, limit in limits.items():
            age = sim_now-self.stamps.get(name,-math.inf)
            if not -.025 <= age <= limit:
                failures.append(name+'_stamp_invalid')
        if self.map_msg is None:
            failures.append('map_unavailable')
        if self.amcl_pose is None:
            failures.append('amcl_pose_unavailable')
        if self.emergency_latched:
            failures.append('emergency_stop_latched')
        if self.safety_halt_latched:
            failures.append('safety_halt_latched')
        if self.time_reset_latched:
            failures.append('simulation_time_reset_latched')
        if (self.camera_status is None or
                self.camera_status.get('perception_state') == 'invalid_perception'):
            failures.append('cube_perception_invalid')
        if self.amcl_pose is not None:
            covariance = self.amcl_pose.pose.covariance
            if (not all(math.isfinite(covariance[i]) and covariance[i] > 0 for i in (0,7,35)) or
                    max(covariance[0],covariance[7]) > .25 or
                    covariance[35] > .25):
                failures.append('localization_uncertain')
        for color,track in self.tracker.tracks.items():
            if track['inconsistent']:
                failures.append(color+'_cube_position_jump')
        return failures

    def camera_hold_tick(self, now):
        """Stop throughout a transient occlusion, including between Nav2 requests."""
        hold = self.camera_hold
        self.stop('awaiting_stationary_camera_confirmation')
        if now-hold['start'] > 1.2:
            self.safety_halt_latched = True
            self.stop('visible_cube_nearfield_unvalidated')
            return
        frame = self.stamps.get('camera')
        if frame == hold['last']:
            return
        hold['last'] = frame
        items = self.camera_status['detections']
        resolved = all(
            sum(d.get('color') == color for d in items) == 1 and
            any(d.get('color') == color and d.get('valid') and d.get('confirmed')
                and self.tracker.tracks.get(color, {}).get('source_time') == frame for d in items)
            for color in hold['colors'])
        hold['frames'] = hold['frames']+1 if resolved else 0
        if hold['frames'] >= 2:
            self.camera_hold = None

    def check_pipeline(self):
        if not self.allow_contact:
            return
        def names(endpoints):
            return sorted(ep.node_name for ep in endpoints)
        self.pipeline_ok = (
            names(self.get_publishers_info_by_topic('/cmd_vel')) == [self.get_name()]
            and 'core_bridge' in names(self.get_subscriptions_info_by_topic('/model/pusher_robot/cmd_vel'))
            and names(self.get_publishers_info_by_topic('/model/pusher_robot/cmd_vel')) == ['cmd_vel_guard']
            and 'cmd_vel_guard' in names(self.get_subscriptions_info_by_topic('/cmd_vel'))
            and {'cmd_vel_guard', self.get_name()} <=
                set(names(self.get_subscriptions_info_by_topic('/emergency_stop'))))

    def on_guard(self, msg):
        self.guard_seen = time.monotonic() if msg.data else -math.inf

    def on_contact(self, msg):
        token = None
        try:
            req = json.loads(msg.data)
            token = req['token']
            color, index = req['color'], req['segment']
            geometry = segment_geometry(color, index)
            now = time.monotonic()
            if (not self.allow_contact or not self.enable_motion or self.contact or self.camera_hold or self.input_failures()
                    or self.reobservation or self.costmap_refresh_futures
                    or now < self.costmap_refresh_until or now-self.guard_seen > .3
                    or self.nav_command_wall and now-self.nav_command_wall < .3
                    or any(self.last_command)):
                raise ValueError('contact_not_ready')
            age = self.get_clock().now().nanoseconds*1e-9 - req['stamp']
            if not self.pipeline_ok or not 0 <= age <= .5:
                raise ValueError('pipeline_or_request_invalid')
            if not isinstance(token, str) or not 1 <= len(token) <= 64 or token in self.used_tokens:
                raise ValueError('invalid_contact_token')
            if req['action'] == 'withdraw' and self.last_advance != (color,index):
                raise ValueError('withdraw_without_push')
            if req['action'] not in ('advance', 'withdraw'):
                raise ValueError('unknown_contact_action')
            if color in self.protected and req['action'] == 'advance':
                raise ValueError('delivered_cube_protected')
            if self.next_segment[color] != index:
                raise ValueError('unexpected_route_segment')
            self.used_tokens.add(token)
            self.contact = dict(token=token, color=color, geometry=geometry, index=index,
                                reverse=req['action']=='withdraw', short_test=req.get('short_test') is True,
                                started=now, origin=None)
        except (KeyError, TypeError, ValueError) as exc:
            self.send_contact_result(token, False, str(exc))

    def send_contact_result(self, token, ok, reason):
        self.contact_result.publish(String(data=json.dumps(dict(token=token, ok=ok, reason=reason))))

    def finish_contact(self, ok, reason):
        token = self.contact['token']
        key = self.contact['color'], self.contact['index']
        if ok and reason in ('contained','waypoint'):
            self.reached_segments.add(key)
        if ok and reason == 'withdrawn' and key in self.reached_segments:
            self.next_segment[key[0]] += 1
        self.contact = None
        self.nav_command_wall = None
        self.stop(reason)
        self.send_contact_result(token, ok, reason)

    def contact_tick(self, map_odom, pose, now):
        req = self.contact
        color = req['color']
        try:
            if not self.pipeline_ok or now-self.guard_seen > .3 or now-req['started'] > 4:
                raise ValueError('guard_or_pulse_timeout')
            if self.nav_command_wall and now-self.nav_command_wall < .3:
                raise ValueError('conflicting_motion_request')
            status = self.camera_status
            if not status.get('stamp'):
                raise ValueError('camera_stamp_missing')
            stamp = status['stamp']['sec'] + status['stamp']['nanosec']*1e-9
            covariance = self.amcl_pose.pose.covariance
            if max(covariance[0],covariance[7]) > .08**2 or covariance[35] > .12**2:
                raise ValueError('contact_localization_uncertain')
            age = self.get_clock().now().nanoseconds*1e-9 - stamp
            items = [d for d in status['detections'] if d['color'] == color]
            track = self.tracker.tracks.get(color)
            if (len(items) == 1 and items[0].get('valid') and age <= .25 and
                    (not track or track['source_time'] != stamp)):
                # The image can precede its bracketing odometry message.
                # Retry the original stamp; never substitute latest TF.
                self.track_camera_frame(status, TimeMsg(**status['stamp']))
                track = self.tracker.tracks.get(color)
            if (len(items) != 1 or not self.tracker.fresh(color, now)
                    or track['source_time'] != stamp or not items[0].get('valid')
                    or not items[0].get('confirmed') or (items[0].get('partial_view') and not items[0].get('contact_edge'))
                    or items[0].get('track_id') != track['track_id']):
                raise ValueError('selected_cube_unconfirmed')
            key = (color, req['index'])
            if self.segment_tracks.get(key, track['track_id']) != track['track_id']:
                raise ValueError('selected_track_changed')
            cube = transform_xy(*track['odom_xy'], map_odom)
            u = track['uncertainty'] + SPEED*max(0.,age)
            along, gap, yaw = check_envelope(req['geometry'], pose, cube, u, age,
                                              items[0]['confidence'])
            if key not in self.segment_tracks and abs(along) > .12:
                raise ValueError('selected_cube_not_at_segment_start')
            odom_pose = inverse_transform_xy(*pose[:2], map_odom)
            ux, uy = req['geometry'][1]
            odom_heading = math.atan2(uy, ux)-yaw_of(map_odom.transform.rotation)
            odom_unit = (math.cos(odom_heading), math.sin(odom_heading))
            if not req['origin']:
                req.update(origin=odom_pose, cube0=track['odom_xy'], unit=odom_unit, gap0=gap, track=track['track_id'])
            moved, lateral = project(track['odom_xy'], req['cube0'], req['unit'])
            travel, drift = project(odom_pose, req['origin'], req['unit'])
            signed = -travel if req['reverse'] else travel
            if (req['track'] != track['track_id'] or abs(lateral) > .035 or moved < -.025
                    or moved > max(0., travel)+.04 or abs(drift) > .025 or signed < -.015
                    or (req['gap0'] < CONTACT+.035 and travel-moved > .035)):
                raise ValueError('unexpected_displacement')
            if not req['reverse']:
                if req['short_test'] and moved >= .045 and travel >= .045 and abs(gap-CONTACT) < .04:
                    self.finish_contact(True, 'short_push_observed')
                    return
                if (req['index'] == len(ROUTES[color][2])
                        and contained(color, cube, self.delivery_uncertainty(track))):
                    self.protected.add(color)
                    self.delivery_status[color] = 'contained'
                    self.finish_contact(True, 'contained')
                    return
                if along >= req['geometry'][2]-.02:
                    if req['index'] == len(ROUTES[color][2]):
                        raise ValueError('target_containment_unconfirmed')
                    self.finish_contact(True, 'waypoint')
                    return
            elif gap >= .87 and path_clear(self.grid(map_odom), [pose[:2]]):
                self.finish_contact(True, 'withdrawn')
                return
            if signed >= PULSE:
                self.finish_contact(True, 'pulse_complete')
                return
            # Only the identified target is represented by the blade/cube envelope.
            # Every other cube and all static exclusions still use the normal grid.
            grid = self.grid(map_odom, selected=color)
            unit = req['geometry'][1]
            v = -SPEED if req['reverse'] else SPEED
            w = max(-.12, min(.12, yaw if not req['reverse'] else math.remainder(math.atan2(uy,ux)-pose[2], math.tau)))
            clear, _, reason = swept_clearance(grid, self.scan, pose, v, w)
            look = PULSE + stopping_distance(SPEED, 1.)
            robot_end = tuple(pose[i]+math.copysign(look,v)*unit[i] for i in range(2))
            cube_end = tuple(cube[i]+(0 if req['reverse'] else look)*unit[i] for i in range(2))
            if not clear:
                raise ValueError(reason)
            if not path_clear(grid, [pose[:2],robot_end]):
                raise ValueError('robot_corridor_obstructed')
            if not path_clear(grid, [cube,cube_end]):
                raise ValueError('payload_map_obstructed')
            if not payload_scan_clear(self.scan, pose, cube, cube_end,
                                      math.sqrt(2)*.09 + u + SAFETY_MARGIN_M):
                raise ValueError('payload_scan_obstructed')
            if camera_candidate_blocks(status, gap+u+look, self.tracker.tracks, now):
                raise ValueError('unranged_obstacle_in_corridor')
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = rate_limit_command(self.last_command, (v,w), now-self.last_tick)
            self.last_tick, self.last_command = now, (cmd.linear.x,cmd.angular.z)
            self.segment_tracks[key] = track['track_id']
            if not req['reverse']:
                self.last_advance = (color, req['index'])
                if gap <= CONTACT+.05 and moved > .015:
                    self.moved_colors.add(color)
            self.cmd_pub.publish(cmd)
            self.reason = 'controlled_push_'+color
        except (ValueError, TypeError, KeyError) as exc:
            self.get_logger().info(f'Contact stop {color}: {exc}; pose={pose}, '
                                   f'observation={self.camera_status.get("detections", [])}')
            self.finish_contact(False, str(exc))

    def delivery_uncertainty(self, track):
        covariance = self.amcl_pose.pose.covariance
        return track['uncertainty'] + 2*math.sqrt(max(covariance[0], covariance[7]))

    def update_deliveries(self, map_odom, now):
        for color in self.protected:
            track = self.tracker.tracks[color]
            if not self.tracker.fresh(color, now) or now-track['seen'] > .25:
                self.delivery_status[color] = 'awaiting_observation'
                continue
            cube = transform_xy(*track['odom_xy'], map_odom)
            ok = contained(color, cube, self.delivery_uncertainty(track))
            self.delivery_status[color] = 'contained' if ok else 'containment_unconfirmed'
            if not ok:
                return False
        return True

    def stop(self, reason):
        self.last_command = (0.,0.)
        self.last_tick = time.monotonic()
        self.reason = reason
        self.cmd_pub.publish(Twist())

    def control_tick(self):
        now = time.monotonic()
        if not self.enable_motion:
            self.stop('motion_opt_in_required')
            return
        if self.safety_halt_latched:
            self.cmd_pub.publish(Twist())
            return
        if self.refresh_tick():
            return
        if now < self.costmap_refresh_until:
            self.stop('costmap_refresh_hold')
            return
        failures = self.input_failures()
        map_odom = self.map_transform()
        pose = self.robot_pose(map_odom) if map_odom is not None else None
        if map_odom is None:
            failures.append('map_to_odom_tf_invalid')
        if pose is None:
            failures.append('robot_tf_invalid')
        moving = any(abs(v)>1e-5 for v in self.last_command)
        if failures:
            if moving:
                self.safety_halt_latched = True
            if self.contact:
                self.finish_contact(False, failures[0])
            self.stop(failures[0])
            return
        if self.camera_hold is not None:
            self.camera_hold_tick(now)
            return
        if not self.update_deliveries(map_odom, now):
            self.safety_halt_latched = True
            if self.contact:
                self.finish_contact(False, 'delivery_containment_lost')
            self.stop('delivery_containment_lost')
            return
        if self.contact is not None:
            self.contact_tick(map_odom, pose, now)
            return
        if self.reobservation is not None:
            request = self.reobservation
            track = self.tracker.tracks.get(request['color'])
            if (track is not None and track['confirmed'] and
                    not track['inconsistent'] and
                    track['seen'] > request['track_seen']+.05 and
                    self.tracker.fresh(request['color'],now)):
                self.reobservation = None
                self.start_costmap_refresh()
                return
            if now-request['started'] > 18.:
                self.reobservation = None
                self.reobservation_state = 'reobservation_timed_out'
                self.stop('reobservation_timed_out')
                return
            base = self.odom_transform_at(self.odom.header.stamp)
            if base is None:
                self.safety_halt_latched = True
                self.stop('reobservation_odom_tf_invalid')
                return
            turned = abs(math.atan2(
                math.sin(yaw_of(base.transform.rotation)-request['start_yaw']),
                math.cos(yaw_of(base.transform.rotation)-request['start_yaw'])))
            if turned >= request['max_angle']:
                self.reobservation = None
                self.reobservation_state = 'cube_not_reacquired'
                self.stop('cube_not_reacquired')
                return
            angular = request['direction']*.15
            grid = self.grid(map_odom)
            clear,margin,reason = swept_clearance(grid,self.scan,pose,0.,angular)
            if not clear or camera_candidate_blocks(
                    self.camera_status,ROBOT_SWEEP_RADIUS_M+.10,
                    self.tracker.tracks,now):
                self.safety_halt_latched = any(abs(v)>1e-5
                                               for v in self.last_command)
                self.reobservation = None
                self.reobservation_state = 'rotation_stopped_unsafe'
                self.stop(reason or 'camera_nearfield_unvalidated')
                return
            self.min_scan_margin = (margin if self.min_scan_margin is None else
                                    min(self.min_scan_margin,margin))
            limited = rate_limit_command(self.last_command,(0.,angular),
                                         now-self.last_tick)
            self.last_tick = now
            cmd = Twist()
            cmd.angular.z = limited[1]
            self.cmd_pub.publish(cmd)
            self.last_command = limited
            self.reason = 'reobserving_'+request['color']
            return
        if self.nav_command_wall is None or now-self.nav_command_wall>.3:
            self.stop('nav2_command_idle')
            return
        requested = (self.nav_command.linear.x,self.nav_command.angular.z)
        if abs(requested[0])<1e-5 and abs(requested[1])<1e-5:
            self.stop('nav2_command_zero')
            return
        if self.plan is None:
            self.stop('nav2_plan_unavailable')
            return
        if (not all(math.isfinite(v) for v in requested) or
                abs(requested[0]) > self.max_linear+1e-3 or
                abs(requested[1]) > self.max_angular+1e-3 or
                any(abs(v)>1e-8 for v in (self.nav_command.linear.y,
                                          self.nav_command.linear.z,
                                          self.nav_command.angular.x,
                                          self.nav_command.angular.y))):
            self.safety_halt_latched = True
            self.stop('nav2_command_out_of_range')
            return
        grid = self.grid(map_odom)
        # Nav2 Spin has no translation plan. A previous NavigateToPose
        # path can pass behind the robot after arrival. Test the actual
        # rotation including the offset axle below; any translation still
        # requires the checked Nav2 path and stopping tail.
        rotating = abs(requested[0]) < 1e-6 and abs(self.last_command[0]) < 1e-6
        check_path = [pose[:2]] if rotating else [pose[:2], *self.plan]
        if not path_clear(grid, check_path):
            self.safety_halt_latched = moving
            self.stop('nav2_path_unsafe')
            if moving:
                point = pose[:2] if rotating else first_unsafe_path_point(grid, check_path)
                if point is not None:
                    col, row = grid.world_to_cell(*point)
                    cause = 'outside_map'
                    if grid.contains(col, row):
                        cause = ('static_clearance' if grid.clearance[row, col] <
                                 ROBOT_SWEEP_RADIUS_M + SAFETY_MARGIN_M else 'cube_exclusion')
                    self.get_logger().warn(
                        f'Path halt at map ({point[0]:.3f}, {point[1]:.3f}), '
                        f'cell ({col}, {row}), {cause}; goal {self.plan[-1]}')
            return
        check_linear = (requested[0] if abs(requested[0])>=abs(self.last_command[0])
                        else self.last_command[0])
        check_angular = (requested[1] if abs(requested[1])>=abs(self.last_command[1])
                         else self.last_command[1])
        reach = (ROBOT_SWEEP_RADIUS_M+.10+abs(check_linear)*.5+
                 stopping_distance(check_linear,1.))
        if camera_candidate_blocks(self.camera_status,reach,
                                   self.tracker.tracks,now):
            uncertain = [d for d in self.camera_status['detections'] if not d.get('valid')]
            if (self.allow_contact and rotating and uncertain
                    and all(d.get('reason') == 'contact_or_outline_clipped' for d in uncertain)):
                self.camera_hold = dict(start=now, last=self.stamps.get('camera'), frames=0,
                                        colors={d['color'] for d in uncertain})
                self.stop('awaiting_stationary_camera_confirmation')
            else:
                self.safety_halt_latched = moving
                self.stop('visible_cube_nearfield_unvalidated')
            self.get_logger().info(f'Navigation camera stop: {uncertain}')
            return
        clear, margin, reason = swept_clearance(
            grid,self.scan,pose,check_linear,check_angular)
        if not clear:
            self.safety_halt_latched = moving
            self.stop(reason)
            return
        self.min_scan_margin = (margin if self.min_scan_margin is None else
                                min(self.min_scan_margin,margin))
        limited = rate_limit_command(self.last_command,requested,now-self.last_tick)
        self.last_tick = now
        cmd = Twist()
        cmd.linear.x,cmd.angular.z = limited
        self.cmd_pub.publish(cmd)
        self.last_command = limited
        if abs(limited[0])>1e-5 or abs(limited[1])>1e-5:
            self.motion_ever_commanded = True
        self.reason = 'moving' if self.motion_ever_commanded else 'ready'
        if not self.trajectory or math.dist(pose[:2],
            (self.trajectory[-1].pose.position.x,
             self.trajectory[-1].pose.position.y))>.02:
            waypoint = PoseStamped()
            waypoint.header.frame_id = 'map'
            waypoint.header.stamp = self.get_clock().now().to_msg()
            waypoint.pose.position.x,waypoint.pose.position.y = pose[:2]
            waypoint.pose.orientation.z = math.sin(pose[2]/2)
            waypoint.pose.orientation.w = math.cos(pose[2]/2)
            self.trajectory.append(waypoint)
            path = Path()
            path.header = waypoint.header
            path.poses = self.trajectory[-1000:]
            self.trajectory_pub.publish(path)

    def publish_cube_cloud(self):
        points = []
        map_odom = self.map_transform()
        if map_odom is not None:
            for x, y, uncertainty in self.fixed_obstacles():
                points.extend(disk_points(*inverse_transform_xy(x,y,map_odom),
                                          CUBE_RADIUS_M+uncertainty))
        for xy,uncertainty,_ in self.tracker.obstacles(time.monotonic()):
            points.extend(disk_points(*xy,CUBE_RADIUS_M+uncertainty))
        header = Header()
        header.frame_id = 'odom'
        header.stamp = self.get_clock().now().to_msg()
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header,points))

    def report_tick(self):
        report = {'mode':'CONTROLLED_PUSHING' if self.contact and self.contact.get('origin') else 'NORMAL_NAVIGATION',
                  'motion_requested':self.enable_motion,
                  'protected_targets':dict(self.delivery_status),
                  'guarded_pipeline': self.pipeline_ok,
                  'safety_halt_latched':self.safety_halt_latched,
                  'emergency_latched':self.emergency_latched,
                  'reason':self.reason,
                  'last_command':self.last_command,
                  'minimum_scan_margin_m':self.min_scan_margin,
                  'cube_tracks':sorted(self.tracker.tracks),
                  'camera_tracking_interruptions':self.tracker.interruptions,
                  'cube_track_rejections':self.tracker.rejections,
                  'cube_obstacles':{
                      color:{'odom_xy':track['odom_xy'],
                             'age_s':self.tracker.age(color,time.monotonic()),
                             'position_uncertainty_m':track['uncertainty']+
                                 self.tracker.growth_mps*self.tracker.age(color,time.monotonic()),
                             'confirmed':track['confirmed'],
                             'inconsistent':track['inconsistent']}
                      for color,track in self.tracker.tracks.items()},
                  'reobservation_state':self.reobservation_state,
                  'reobservation_color':self.reobservation_color,
                  'plan_points':0 if self.plan is None else len(self.plan)}
        self.status_pub.publish(String(data=json.dumps(report,allow_nan=False)))
        markers = []
        for index,(x,y) in enumerate(self.layout_odom()):
            marker = Marker()
            marker.header.frame_id = 'odom'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'layout_cube_exclusions'
            marker.id = index
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.position.x,marker.pose.position.y = x,y
            marker.pose.orientation.w = 1.
            marker.scale.x = marker.scale.y = 2*(CUBE_RADIUS_M+ZONE_UNCERTAINTY_M)
            marker.scale.z = .01
            marker.color.r,marker.color.g,marker.color.b,marker.color.a = 1.,.45,.1,.25
            markers.append(marker)
        label = Marker()
        label.header.frame_id = 'base_footprint'
        label.header.stamp = self.get_clock().now().to_msg()
        label.ns = 'nav2_safety_state'
        label.id = 0
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.z = .55
        label.pose.orientation.w = 1.
        label.scale.z = .12
        label.color.r = 1. if self.reason != 'moving' else .2
        label.color.g = .35 if self.reason != 'moving' else 1.
        label.color.b = .2
        label.color.a = 1.
        label.text = 'Nav2 safety: '+self.reason
        markers.append(label)
        self.marker_pub.publish(MarkerArray(markers=markers))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Nav2SafetySupervisor()
    stopping = False
    def stop(_signal,_frame):
        nonlocal stopping
        stopping = True
    signal.signal(signal.SIGINT,stop)
    signal.signal(signal.SIGTERM,stop)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node,timeout_sec=.05)
    finally:
        node.stop('shutdown')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
