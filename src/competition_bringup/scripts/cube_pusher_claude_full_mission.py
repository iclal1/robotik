#!/usr/bin/env python3
"""Full three-cube mission for the guarded, controlled-contact architecture.

This node NEVER publishes /cmd_vel. The only velocity path is
    mission node -> /competition/task_command -> nav2_safety_supervisor
    -> /cmd_vel -> cmd_vel_guard -> drive,
and pushing/withdrawing is requested through the supervisor's contact
protocol (all verified from nav2_safety_supervisor.py):
    /competition/contact_request  (String JSON: token, color, segment,
                                   action advance|withdraw, stamp [sim s],
                                   short_test)
    /competition/contact_result   (String JSON: token, ok, reason)
    /nav2/safety_status           (String JSON, 1 Hz)
    /competition/guard_ready      (Bool)

Sequence per route segment (push_routes.ROUTES, unchanged):
    Nav2 to an approach pose -> check alignment -> repeated 'advance' pulses
    (next request is sent the moment the previous result arrives) until the
    supervisor answers 'waypoint' / 'contained' -> 'withdraw' pulses until
    'withdrawn' (the supervisor only releases the next segment after that).
Delivery is confirmed only by the supervisor's camera- and uncertainty-based
'contained' result (+ its protected_targets status); reaching a waypoint or a
finished pulse is never treated as delivery.

States: INITIALIZING, NAVIGATING, ALIGNING, PUSHING, WITHDRAWING,
VERIFYING_DELIVERY, COMPLETED, FAILED, EMERGENCY_STOPPED.
"""
import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from contact_control import MAX_GAP, MAX_YAW
from push_routes import CONTACT, ROUTES, START

COMPETITION_LIMIT_S = 480.0
# Mirrors the supervisor's validated Nav2 caps; the relay only scales DOWN to
# them (a larger request would latch a safety halt). Do not raise.
NAV_MAX_V, NAV_MAX_W = 0.10, 0.25
RELAY_QUIET_S = 0.45          # supervisor needs >0.3 s without nav commands
CONTROL_DT = 0.02
POSE_MAX_AGE_S = 1.0
NAV_ARRIVE_TOL = 0.30
ALIGN_CROSS_M = 0.12          # supervisor limit 0.14
ALIGN_YAW_RAD = MAX_YAW - 0.02
MAX_TRANSIENT = 6             # consecutive retries of a transient refusal
REOBS_MIN_LEG_M = 2.0         # ask for camera re-observation on long legs

# Refusals that can clear by themselves (camera frame sync, localization...).
TRANSIENT = {
    'contact_not_ready', 'selected_cube_unconfirmed', 'camera_stamp_missing',
    'unreliable_camera', 'pipeline_or_request_invalid', 'guard_or_pulse_timeout',
    'awaiting_stationary_camera_confirmation', 'contact_localization_uncertain',
    'localization_uncertain', 'cube_perception_invalid', 'scan_stale',
    'camera_stale', 'odom_stale', 'scan_stamp_invalid', 'camera_stamp_invalid',
    'odom_stamp_invalid', 'costmap_refresh_hold'}
# Refusals caused by the robot pose relative to the segment line.
ALIGN_ERRORS = {'wrong_heading', 'outside_cube_corridor', 'outside_robot_corridor',
                'outside_pusher_face', 'selected_cube_not_at_segment_start'}
PHASE = {'INITIALIZING': 'initialization', 'NAVIGATING': 'navigation',
         'ALIGNING': 'alignment', 'PUSHING': 'pushing', 'WITHDRAWING': 'withdrawing',
         'VERIFYING_DELIVERY': 'verification'}


class Aborted(Exception):
    """/emergency_stop received."""


class SafetyHalt(Exception):
    """The supervisor latched a safety halt; nothing may be forced."""


class MissionFailed(Exception):
    """Mission cannot continue safely."""


class AlignRefused(Exception):
    """First pulse of a segment refused because of the robot pose."""


class ShortTestDone(Exception):
    """short_push_test finished (never a mission success)."""


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Deadline:
    """Sim-time deadline with a wall-clock backstop (paused or missing /clock)."""

    def __init__(self, node, seconds):
        self.node, self.seconds = node, seconds
        self.sim0, self.wall0 = node.sim, time.monotonic()

    def expired(self):
        return (self.node.sim - self.sim0 > self.seconds or
                time.monotonic() - self.wall0 > 10.0 * self.seconds + 10.0)


def approach_gaps(dapp):
    """Approach distances to try (centre-to-cube). The supervisor accepts a
    contact start up to MAX_GAP, so farther, more open poses are fallbacks."""
    return [dapp] + [g for g in (0.75, 0.95) if g > dapp + 0.04]


class FullMission(Node):
    def __init__(self):
        super().__init__('cube_pusher_full_mission')
        self.declare_parameter('order', 'green,red,blue')
        self.declare_parameter('short_push_test', False)
        self.declare_parameter('nav_timeout_sec', 90.0)
        self.declare_parameter('nav_stall_sec', 25.0)          # 0 disables
        self.declare_parameter('abort_at_deadline', False)
        self.order = [c.strip() for c in str(self.get_parameter('order').value).split(',')
                      if c.strip()]
        bad = [c for c in self.order if c not in ROUTES]
        if bad or not self.order:
            raise ValueError('unknown colour in order: %s' % bad)
        self.short_test = bool(self.get_parameter('short_push_test').value)
        self.nav_timeout = max(30.0, float(self.get_parameter('nav_timeout_sec').value))
        self.nav_stall = float(self.get_parameter('nav_stall_sec').value)
        self.abort_deadline = bool(self.get_parameter('abort_at_deadline').value)
        reliable = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.navp = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        # Deliberately no /cmd_vel publisher: the supervisor must stay its only publisher.
        self.task_pub = self.create_publisher(Twist, '/competition/task_command', reliable)
        self.req_pub = self.create_publisher(String, '/competition/contact_request', reliable)
        self.reobs_pub = self.create_publisher(String, '/nav2/reobservation_request', reliable)
        self.status_pub = self.create_publisher(String, '/cube_pusher/status', 10)
        self.create_subscription(Twist, '/nav2_cmd_vel', self.on_nav_cmd, 10)
        self.create_subscription(String, '/competition/contact_result', self.on_result, 10)
        self.create_subscription(String, '/nav2/safety_status', self.on_sup_status, 10)
        self.create_subscription(Bool, '/competition/guard_ready', self.on_guard, 10)
        self.create_subscription(Bool, '/emergency_stop', self.on_estop, 10)
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.sim = 0.0
        self.estop = False
        self.nav_active = False
        self.goal_handle = None
        self.have_navp = False
        self.last_relay = -math.inf
        self.results = {}
        self.sup = None
        self.sup_wall = -math.inf
        self.guard_wall = -math.inf
        self.pose_ok_sim = 0.0
        self.token_n = 0
        self.state = 'INITIALIZING'
        self.phase, self.phase_t = 'initialization', 0.0
        self.times = {}
        self.t0 = None
        self.delivered = {c: None for c in ROUTES}    # None | 'contained (detail)'
        self.failure = {}

    # ---------- callbacks ----------
    def on_clock(self, msg):
        self.sim = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_guard(self, msg):
        if msg.data:
            self.guard_wall = time.monotonic()

    def on_sup_status(self, msg):
        try:
            self.sup = json.loads(msg.data)
            self.sup_wall = time.monotonic()
        except ValueError:
            pass

    def on_result(self, msg):
        try:
            res = json.loads(msg.data)
            self.results[res['token']] = res
        except (ValueError, KeyError, TypeError):
            pass

    def on_estop(self, msg):
        if msg.data and not self.estop:
            self.estop = True
            self.nav_active = False
            self.log('ACIL DURDURMA (/emergency_stop)')
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()

    def on_nav_cmd(self, msg):
        """Arbitration: Nav2 commands reach the supervisor only while a Nav2
        goal of this node is active; they are scaled down to its caps."""
        if not self.nav_active or self.estop:
            return
        v, w = msg.linear.x, msg.angular.z
        if not (math.isfinite(v) and math.isfinite(w)):
            v = w = 0.0
        scale = min(1.0, NAV_MAX_V / abs(v) if v else 1.0, NAV_MAX_W / abs(w) if w else 1.0)
        t = Twist()
        t.linear.x, t.angular.z = v * scale, w * scale
        self.task_pub.publish(t)
        self.last_relay = self.sim

    # ---------- helpers ----------
    def log(self, text):
        self.get_logger().info('[%s] %s' % (self.state, text))

    def enter(self, state):
        """Switch state and account the elapsed sim time to the previous phase."""
        if state != self.state:
            self.log('-> %s' % state)
        self.times[self.phase] = self.times.get(self.phase, 0.0) + self.sim - self.phase_t
        self.state = state
        self.phase, self.phase_t = PHASE.get(state, 'other'), self.sim
        self.status_pub.publish(String(data=state))

    def elapsed(self):
        return 0.0 if self.t0 is None else self.sim - self.t0

    def tick(self, dt=CONTROL_DT):
        """Spin until dt sim seconds passed; raise on e-stop or supervisor halt."""
        s0, w0 = self.sim, time.monotonic()
        while True:
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.estop:
                raise Aborted()
            sup = self.sup or {}
            if sup.get('emergency_latched'):
                raise Aborted()
            if sup.get('safety_halt_latched'):
                raise SafetyHalt('supervisor safety halt: %s' % sup.get('reason'))
            if self.sim - s0 >= dt or time.monotonic() - w0 >= 0.05:
                return

    def wait(self, seconds):
        dl = Deadline(self, seconds)
        while not dl.expired():
            self.tick()

    def pose(self):
        """Arena pose (x, y, yaw) from AMCL TF; None if missing or stale."""
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return None
        s = t.header.stamp
        stamp = s.sec + s.nanosec * 1e-9
        if stamp > 0 and self.sim > 0 and self.sim - stamp > POSE_MAX_AGE_S:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x + START[0], t.transform.translation.y + START[1],
                wrap(2 * math.atan2(q.z, q.w)))

    def wait_pose(self, timeout=5.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self.tick()
            p = self.pose()
            if p:
                return p
        raise MissionFailed('localization_unavailable (TF map->base_footprint)')

    # ---------- readiness ----------
    def guard_ok(self):
        return time.monotonic() - self.guard_wall <= 0.25

    def supervisor_problem(self):
        """Reason the supervisor/guard path is not ready, or None."""
        sup = self.sup
        if sup is None or time.monotonic() - self.sup_wall > 3.0:
            return 'supervisor_status_missing'
        if not sup.get('motion_requested'):
            return 'supervisor_motion_not_enabled'
        if not sup.get('guarded_pipeline'):
            return 'guarded_pipeline_not_verified'
        if not self.guard_ok():
            return 'guard_not_ready'
        return None

    def wait_ready(self, timeout=8.0):
        """Robot idle for the supervisor (no nav commands) and the guarded path verified."""
        dl = Deadline(self, timeout)
        problem = None
        while not dl.expired():
            self.tick()
            problem = self.supervisor_problem()
            if problem is None and self.sim - self.last_relay >= RELAY_QUIET_S:
                return
        raise MissionFailed(problem or 'robot_not_idle')

    def conflicts(self):
        """Other publishers on the command path (the supervisor must be the only /cmd_vel one)."""
        me = self.get_name()
        found = []
        for topic, allowed in (('/cmd_vel', {'nav2_safety_supervisor'}),
                               ('/competition/contact_request', {me}),
                               ('/competition/task_command', {me})):
            names = {i.node_name for i in self.get_publishers_info_by_topic(topic)}
            if names - allowed:
                found.append('%s: %s' % (topic, ', '.join(sorted(names - allowed))))
        return found

    def initialize(self):
        self.enter('INITIALIZING')
        t0 = time.monotonic()
        while not self.nav.wait_for_server(timeout_sec=1.0):
            self.tick()
            if time.monotonic() - t0 > 180:
                raise MissionFailed('navigate_to_pose unavailable')
        self.have_navp = self.navp.wait_for_server(timeout_sec=5.0)
        self.wait_pose(timeout=120)
        t0 = time.monotonic()
        while self.sim == 0.0:
            self.tick()
            if time.monotonic() - t0 > 30:
                raise MissionFailed('/clock not received')
        t0 = time.monotonic()
        while self.supervisor_problem() is not None:
            self.tick()
            if time.monotonic() - t0 > 40:
                raise MissionFailed(self.supervisor_problem())
        found = self.conflicts()
        if found:
            raise MissionFailed('conflicting publishers: ' + '; '.join(found))
        self.pose_ok_sim = self.sim
        self.log('guarded pipeline verified; order=%s' % ','.join(self.order))

    # ---------- Nav2 ----------
    def pose_msg(self, x, y, yaw):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = x - START[0]
        ps.pose.position.y = y - START[1]
        ps.pose.orientation.z = math.sin(yaw / 2)
        ps.pose.orientation.w = math.cos(yaw / 2)
        return ps

    def cancel_goal(self, handle):
        try:
            f = handle.cancel_goal_async()
            t0 = time.monotonic()
            while not f.done() and time.monotonic() - t0 < 2.0:
                rclpy.spin_once(self, timeout_sec=0.05)
        except Exception:
            pass

    def cancel_late(self, fut):
        try:
            h = fut.result()
            if h is not None and h.accepted:
                h.cancel_goal_async()
        except Exception:
            pass

    def run_goal(self, client, goal):
        f = client.send_goal_async(goal)
        h = None
        try:
            dl = Deadline(self, 30.0)
            while not f.done() and not dl.expired():
                self.tick()
            if not f.done():
                f.add_done_callback(self.cancel_late)
                return False
            h = f.result()
            if h is None or not h.accepted:
                return False
            self.goal_handle, self.nav_active = h, True
            res = h.get_result_async()
            dl = Deadline(self, self.nav_timeout)
            ref, ref_t = self.pose(), self.sim
            while not res.done():
                self.tick()
                if dl.expired():
                    self.log('Nav2 timeout, goal cancelled')
                    self.cancel_goal(h)
                    return False
                p = self.pose()
                if self.nav_stall > 0 and p:
                    if ref is None or math.hypot(p[0] - ref[0], p[1] - ref[1]) > 0.10:
                        ref, ref_t = p, self.sim
                    elif self.sim - ref_t > self.nav_stall:
                        self.log('Nav2 made no progress for %.0f s, goal cancelled' % self.nav_stall)
                        self.cancel_goal(h)
                        return False
            return res.result().status == GoalStatus.STATUS_SUCCEEDED
        except BaseException:
            if h is not None:
                self.cancel_goal(h)
            raise
        finally:
            self.nav_active = False
            self.goal_handle = None

    def navigate(self, pts):
        """Nav2 through pts (x, y, yaw). One attempt; the caller owns the retry policy."""
        ok = False
        if len(pts) > 1 and self.have_navp:
            g = NavigateThroughPoses.Goal()
            g.poses = [self.pose_msg(*p) for p in pts]
            ok = self.run_goal(self.navp, g)
        else:
            ok = True
            for p in pts:
                g = NavigateToPose.Goal()
                g.pose = self.pose_msg(*p)
                if not self.run_goal(self.nav, g):
                    ok = False
                    break
        if not ok:
            q = self.wait_pose()
            near = math.hypot(pts[-1][0] - q[0], pts[-1][1] - q[1])
            if near <= NAV_ARRIVE_TOL:
                self.log('Nav2 reported failure but robot is %.2f m from the goal' % near)
                return True
        return ok

    def reobserve(self, goal):
        """Let the supervisor turn to re-observe stale cube tracks before a long
        leg (it does nothing if no stale track intersects the route)."""
        self.wait_ready()
        self.reobs_pub.publish(String(data=json.dumps(
            {'blocked_goal_map_xy': [goal[0] - START[0], goal[1] - START[1]]})))
        self.wait(1.4)                       # the supervisor reports at 1 Hz
        dl = Deadline(self, 35.0)
        while (self.sup or {}).get('reobservation_state') in (
                'rotating_to_observe', 'refreshing_costmaps') and not dl.expired():
            self.tick()
        self.log('re-observation state: %s' % (self.sup or {}).get('reobservation_state'))

    # ---------- alignment ----------
    def alignment(self, P, Q):
        p = self.wait_pose()
        h = math.atan2(Q[1] - P[1], Q[0] - P[0])
        ux, uy = math.cos(h), math.sin(h)
        gap = -((p[0] - P[0]) * ux + (p[1] - P[1]) * uy)
        cross = -(p[0] - P[0]) * uy + (p[1] - P[1]) * ux
        yaw = abs(wrap(h - p[2]))
        ok = (abs(cross) <= ALIGN_CROSS_M and yaw <= ALIGN_YAW_RAD and
              CONTACT - 0.02 <= gap <= MAX_GAP - 0.05)
        return ok, 'gap %.2f m, cross %.1f cm, yaw %.1f deg' % (gap, 100 * cross, math.degrees(yaw))

    def approach_points(self, wps, mode, P, h, gap):
        pts = [(x, y, math.radians(d)) for (x, y, d) in wps]
        if isinstance(mode, list):
            pts += [(mx, my, None) for (mx, my) in mode]
        pts.append((P[0] - gap * math.cos(h), P[1] - gap * math.sin(h), h))
        out = []
        for i, (x, y, yaw) in enumerate(pts):
            if yaw is None:
                yaw = math.atan2(pts[i + 1][1] - y, pts[i + 1][0] - x)
            out.append((x, y, yaw))
        return out

    def reposition(self, color, idx, seg, k):
        """Bring the robot onto the segment line; returns the gap index used."""
        P, Q, dapp, wps, mode = seg
        h = math.atan2(Q[1] - P[1], Q[0] - P[0])
        gaps = approach_gaps(dapp)
        while k < len(gaps):
            self.enter('ALIGNING')
            ok, detail = self.alignment(P, Q)
            if ok:
                self.log('already on the push line (%s); no navigation needed' % detail)
                self.wait_ready()
                return k
            pts = self.approach_points(wps, mode, P, h, gaps[k])
            self.enter('NAVIGATING')
            length, cur = 0.0, self.wait_pose()
            for x, y, _ in pts:
                length += math.hypot(x - cur[0], y - cur[1])
                cur = (x, y)
            self.log('%s segment %d: Nav2 to approach gap %.2f m (%.1f m)' % (color, idx, gaps[k], length))
            if length >= REOBS_MIN_LEG_M:
                self.reobserve(pts[-1])
            reached = self.navigate(pts)
            self.enter('ALIGNING')
            self.wait_ready()
            ok, detail = self.alignment(P, Q)
            if reached and ok:
                self.log('aligned: %s' % detail)
                return k
            self.log('approach gap %.2f m not usable (reached=%s, %s)' % (gaps[k], reached, detail))
            k += 1
        raise MissionFailed('approach_unreachable: %s segment %d' % (color, idx))

    # ---------- contact protocol ----------
    def contact(self, color, seg, action):
        """One contact request; returns (ok, reason) as soon as the result arrives."""
        self.token_n += 1
        token = 'fm%d-%s%d%s-%d' % (self.token_n, color[0], seg, action[0],
                                    int(time.time() * 1000) % 10**9)
        req = dict(token=token, color=color, segment=seg, action=action,
                   stamp=self.get_clock().now().nanoseconds * 1e-9,
                   short_test=bool(self.short_test and action == 'advance'))
        self.req_pub.publish(String(data=json.dumps(req)))
        dl = Deadline(self, 8.0)
        while token not in self.results:
            self.tick()
            if dl.expired():
                return False, 'result_timeout'
        res = self.results.pop(token)
        return bool(res.get('ok')), str(res.get('reason'))

    def push(self, color, idx, n):
        self.enter('PUSHING')
        pulses = transient = 0
        want = 'contained' if idx == n else 'waypoint'
        while True:
            ok, reason = self.contact(color, idx, 'advance')
            if ok:
                transient = 0
                if reason == 'pulse_complete':
                    pulses += 1
                    continue                 # next request immediately
                if reason == 'short_push_observed' and self.short_test:
                    return reason
                if reason == want:
                    self.log('%s segment %d: %s after %d pulses' % (color, idx, reason, pulses))
                    return reason
                raise MissionFailed('unexpected contact result %r (wanted %s)' % (reason, want))
            if reason in ALIGN_ERRORS and pulses == 0:
                raise AlignRefused(reason)
            if reason in TRANSIENT and transient < MAX_TRANSIENT:
                transient += 1
                self.wait(0.35)
                continue
            raise MissionFailed('contact refused: %s (segment %d, %d pulses done)' % (reason, idx, pulses))

    def withdraw(self, color, idx):
        self.enter('WITHDRAWING')
        transient = 0
        while True:
            ok, reason = self.contact(color, idx, 'withdraw')
            if ok:
                transient = 0
                if reason == 'withdrawn':
                    return
                if reason == 'pulse_complete':
                    continue
                raise MissionFailed('unexpected withdraw result %r' % reason)
            if reason in TRANSIENT and transient < MAX_TRANSIENT:
                transient += 1
                self.wait(0.35)
                continue
            raise MissionFailed('withdraw refused: %s' % reason)

    def verify_delivery(self, color):
        """Supervisor 'contained' (camera + uncertainty) must stand, and its
        protected-target status must not report lost containment."""
        self.enter('VERIFYING_DELIVERY')
        dl, state = Deadline(self, 3.0), None
        while not dl.expired():
            self.tick()
            state = ((self.sup or {}).get('protected_targets') or {}).get(color)
            if state == 'contained':
                break
            if state == 'containment_unconfirmed':
                raise MissionFailed('%s containment unconfirmed' % color)
        if state != 'contained':
            raise MissionFailed(
                '%s delivery not confirmed (status: %s)' % (color, state))
        self.delivered[color] = 'contained (status: %s)' % state
        self.log('%s DELIVERED at %.0f s: supervisor containment confirmed (%s)'
                 % (color, self.elapsed(), state))

    # ---------- mission ----------
    def run_segment(self, color, idx, seg, n):
        self.log('%s segment %d/%d: (%.2f, %.2f) -> (%.2f, %.2f)'
                 % (color, idx, n, seg[0][0], seg[0][1], seg[1][0], seg[1][1]))
        k = 0
        while True:
            k = self.reposition(color, idx, seg, k)
            try:
                reason = self.push(color, idx, n)
                break
            except AlignRefused as exc:
                self.log('contact refused for pose (%s); trying another approach' % exc)
                k += 1
                if k >= len(approach_gaps(seg[2])):
                    raise MissionFailed('alignment refused by supervisor: %s (%s segment %d)'
                                        % (exc, color, idx))
        if reason == 'short_push_observed':
            self.withdraw(color, idx)
            raise ShortTestDone()
        if idx == n:
            self.verify_delivery(color)
        self.withdraw(color, idx)

    def deliver(self, color):
        route = ROUTES[color][2]
        for idx, seg in enumerate(route, 1):
            self.run_segment(color, idx, seg, len(route))
            if self.abort_deadline and self.elapsed() > COMPETITION_LIMIT_S:
                raise MissionFailed('deadline exceeded during %s' % color)

    def final_check(self):
        """Success needs all three confirmed deliveries and no lost containment."""
        self.enter('VERIFYING_DELIVERY')
        self.wait(1.4)
        targets = (self.sup or {}).get('protected_targets') or {}
        for color in ROUTES:
            if self.delivered[color] is None:
                raise MissionFailed('%s not delivered' % color)
            if targets.get(color) == 'containment_unconfirmed':
                raise MissionFailed('%s containment lost' % color)

    def run(self):
        self.initialize()
        self.t0 = self.sim
        self.phase_t = self.sim
        self.log('MISSION START (sim %.1f s)' % self.sim)
        for color in self.order:
            self.deliver(color)
        self.final_check()

    def report(self, state, reason=None):
        self.enter(state)
        total = self.elapsed()
        ok = state == 'COMPLETED'
        names = {'green': 'Green', 'red': 'Red', 'blue': 'Blue'}
        deadline = ('MET' if total <= COMPETITION_LIMIT_S else 'EXCEEDED') + \
            ' (limit %.0f s)' % COMPETITION_LIMIT_S
        if ok and total > COMPETITION_LIMIT_S:
            ok, reason = False, 'deadline exceeded; all three deliveries were confirmed'
        lines = ['MISSION RESULT: ' + ('SUCCESS' if ok else
                 'EMERGENCY_STOPPED' if state == 'EMERGENCY_STOPPED' else 'FAILED')]
        if not ok:
            lines.append('Reason: %s' % reason)
        for color in ROUTES:
            d = self.delivered[color]
            lines.append('%s: %s' % (names[color], 'DELIVERED' if d else 'NOT CONFIRMED'))
        lines.append('Total simulated time since mission start: %.1f s (clock now %.1f s); deadline %s'
                     % (total, self.sim, deadline))
        lines.append('Time by phase (sim s): ' + ', '.join(
            '%s %.0f' % (k, v) for k, v in sorted(self.times.items(), key=lambda kv: -kv[1])))
        for line in lines:
            self.get_logger().info(line)
        self.status_pub.publish(String(data=lines[0]))
        self.get_logger().info('GOREV BITTI')


def main():
    rclpy.init()
    node = FullMission()
    try:
        node.run()
        node.report('COMPLETED')
    except Aborted:
        node.report('EMERGENCY_STOPPED', 'emergency stop')
    except ShortTestDone:
        node.get_logger().info('SHORT PUSH TEST COMPLETE - this is NOT a mission result')
        node.report('FAILED', 'short_push_test is not a competition run')
    except (MissionFailed, SafetyHalt) as exc:
        node.report('FAILED', str(exc))
    except KeyboardInterrupt:
        node.report('FAILED', 'interrupted')
    except Exception as exc:              # keep the report path alive on any bug
        node.report('FAILED', 'unexpected error: %r' % exc)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
