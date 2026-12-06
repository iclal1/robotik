#!/usr/bin/env python3
"""Full three-cube autonomous competition mission, guarded ROS 2 Humble.

Derived from the existing guarded pusher and its demonstrated short-push run.
The safety supervisor exclusively owns /cmd_vel and authorizes all contacts.
This is not a short-push demo. One authoritative 'contained' response is
required for each colour before another delivery is attempted.
"""
import json
import uuid
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose, Spin
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Detection3DArray

from push_routes import CONTACT, HALF, MAX_V, MAX_W, ROUTES, START
ALIASES = {'yesil': 'green', 'kirmizi': 'red', 'mavi': 'blue'}
TR = {'green': 'yesil', 'red': 'kirmizi', 'blue': 'mavi'}


class Aborted(Exception):
    pass


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class CubePusher(Node):
    def __init__(self):
        super().__init__('cube_pusher_race_full')
        self.declare_parameter('order', 'green,red,blue')
        self.declare_parameter('start_delay_sec', 0.5)
        self.order = [ALIASES.get(c.strip(), c.strip())
                      for c in str(self.get_parameter('order').value).split(',') if c.strip()]
        bad = [c for c in self.order if c not in ROUTES]
        if bad:
            raise ValueError('order icinde bilinmeyen renk: %s' % bad)
        self.declare_parameter('short_push_test', False)  # full mission only
        self.declare_parameter('nav_stall_sec', 25.0)
        self.short_test = False
        if bool(self.get_parameter('short_push_test').value):
            raise ValueError('This is a FULL-MISSION executable: short_push_test must be false')
        if self.order != ['green', 'red', 'blue']:
            raise ValueError('Full competition requires order:=green,red,blue')
        self.request = self.create_publisher(String, '/competition/contact_request', 1)
        self.reply = None
        self._pending_token = None
        self.good_frames = []
        self.create_subscription(String, '/cube_detector/status', self.on_frame, 2)
        self.create_subscription(String, '/competition/contact_result', self.on_reply, 4)
        self.create_subscription(String, '/nav2/safety_status', self.on_safety, 2)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.spin_action = ActionClient(self, Spin, 'spin')
        self.navp = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self.cmd = self.create_publisher(Twist, '/competition/task_command', 10)
        self.status_pub = self.create_publisher(String, '/cube_pusher/status', 10)
        self.result_pub = self.create_publisher(String, '/competition/mission_result', 10)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.create_subscription(Detection3DArray, '/cube_detector/detections_3d', self.on_det, 5)
        self.create_subscription(Twist, '/nav2_cmd_vel', self.on_nav_cmd, 10)
        self.create_subscription(Bool, '/emergency_stop', self.on_estop, 10)
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.color = None
        self.det = None
        self.det_time = 0.0
        self.nav_active = False
        self.goal_handle = None
        self.estop = False
        self.last_safety_reason = None
        self._nav_failure_kind = None
        self.sim = 0.0
        self.times = []          # (colour, segment, step, wall seconds)
        self.label = ''
        self.state = 'INITIALIZING'
        self.mission_start_sim = None
        self.verified = {}
        self.safety_report = None
        self.safety_failure = None
        self.finished = False

    # ---------- callbacks ----------
    def on_reply(self, msg):
        # Old ROS replies must not replace the current contact pulse result.
        try:
            result = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if isinstance(result, dict) and result.get('token') == self._pending_token:
            self.reply = result

    def on_safety(self, msg):
        try:
            state = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(state, dict):
            return
        reason = str(state.get('reason', 'unknown'))
        if reason != self.last_safety_reason:
            # Debug the prior green-cube stop without weakening the supervisor.
            self.log('SUPERVISOR: '+reason)
            self.last_safety_reason = reason
        self.safety_report = state
        if state.get('safety_halt_latched') and not self.estop:
            self.safety_failure = reason
            self.log('Safety halt: '+reason)
            self.on_estop(Bool(data=True))
        if state.get('emergency_latched') and not self.estop:
            self.log('Emergency latch: '+reason)
            self.on_estop(Bool(data=True))

    def on_frame(self, msg):
        data = json.loads(msg.data)
        candidates = [d for d in data['detections'] if d.get('color') == self.color]
        if (not data.get('stamp') or len(candidates) != 1 or not candidates[0].get('valid')
                or not candidates[0].get('confirmed') or candidates[0].get('confidence', 0) < .65):
            self.good_frames.clear()
            return
        frame = (data['stamp'], candidates[0]['track_id'])
        if not self.good_frames or self.good_frames[-1] != frame:
            self.good_frames = (self.good_frames + [frame])[-2:]

    def on_clock(self, msg):
        self.sim = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_det(self, msg):
        for d in msg.detections:
            if self.color and d.results and d.results[0].hypothesis.class_id == self.color + '_cube':
                p = d.bbox.center.position
                self.det = (p.x, p.y)
                self.det_time = time.time()

    def on_nav_cmd(self, msg):
        if self.nav_active and not self.estop:
            self.send(msg.linear.x, msg.angular.z)

    def on_estop(self, msg):
        if msg.data and not self.estop:
            self.estop = True
            self.log('ACIL DURDURMA geldi, gorev durduruluyor')
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            self.cmd.publish(Twist())

    # ---------- helpers ----------
    def log(self, text):
        self.get_logger().info(text)

    def status(self, text):
        self.status_pub.publish(String(data=text))

    def transition(self, name, detail=''):
        self.state = name
        value = name + (': ' + detail if detail else '')
        self.log('STATE ' + value)
        self.status(value)

    def emit_result(self, outcome, reason):
        if self.finished:
            return
        self.finished = True
        elapsed = (None if self.mission_start_sim is None else
                   max(0.0, self.sim - self.mission_start_sim))
        report = {
            'result': outcome,
            'reason': reason,
            'verified_deliveries': {c: self.verified[c] for c in self.verified},
            'delivered_count': len(self.verified),
            'total_required': 3,
            'simulated_seconds': elapsed,
            'state': self.state,
        }
        payload = json.dumps(report, ensure_ascii=False)
        self.log('MISSION RESULT: ' + payload)
        self.result_pub.publish(String(data=payload))
        self.status(outcome + ' ' + str(len(self.verified)) + '/3 ' + str(reason))

    def tick(self):
        rclpy.spin_once(self, timeout_sec=0.02)
        if self.estop:
            raise Aborted(self.safety_failure or 'emergency_stop')
        if self.mission_start_sim is not None:
            elapsed = self.sim - self.mission_start_sim
            if elapsed < -0.2:
                raise RuntimeError('Simulation clock reset during competition')
            if elapsed >= 480.0:
                raise RuntimeError('480-second competition deadline exceeded')

    def send(self, v, w):
        t = Twist()
        t.linear.x = float(max(-MAX_V, min(MAX_V, v)))
        t.angular.z = float(max(-MAX_W, min(MAX_W, w)))
        self.cmd.publish(t)

    def stop(self):
        for _ in range(5):
            self.cmd.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.02)

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x + START[0], t.transform.translation.y + START[1],
                2 * math.atan2(q.z, q.w))

    def wait_pose(self, timeout=5.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self.tick()
            p = self.pose()
            if p:
                return p
        raise RuntimeError('TF map->base_footprint yok (AMCL calisiyor mu?)')

    def step(self, seg, name, fn, *a, **k):
        t0 = time.monotonic()
        r = fn(*a, **k)
        dt = time.monotonic() - t0
        self.times.append((self.label, seg, name, dt))
        self.log('      [%5.1f sn] %s' % (dt, name))
        return r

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

    def _cancel_nav_goal(self, handle):
        """Cancel and keep draining callbacks; never send motion to bypass a hold."""
        try:
            fut = handle.cancel_goal_async()
            started = time.monotonic()
            while not fut.done() and time.monotonic() - started < 2.0:
                self.tick()
        except Aborted:
            raise
        except Exception:
            pass

    def _cancel_late_goal(self, future):
        """Reject an asynchronous acceptance arriving after our timeout."""
        try:
            handle = future.result()
            if handle and handle.accepted:
                handle.cancel_goal_async()
        except Exception:
            pass

    def run_goal(self, client, goal, timeout):
        """Claude-inspired stall detection; safety supervisor remains authoritative.

        Navigation failures are never silently counted as reaching a goal.
        The default stall threshold avoids an indefinitely blocked Nav2 action.
        """
        self._nav_failure_kind = None
        future = client.send_goal_async(goal)
        wall_started = time.monotonic()
        while not future.done() and time.monotonic() - wall_started < 30:
            self.tick()
        if not future.done():
            self._nav_failure_kind = 'goal_response_timeout'
            future.add_done_callback(self._cancel_late_goal)
            return False
        handle = future.result()
        if handle is None or not handle.accepted:
            self._nav_failure_kind = 'goal_rejected'
            return False
        self.goal_handle = handle
        self.nav_active = True
        try:
            result = handle.get_result_async()
            wall_started = time.monotonic()
            ref = self.pose()
            progress_sim, progress_wall = self.sim, time.monotonic()
            stall = max(0.0, float(self.get_parameter('nav_stall_sec').value))
            while not result.done():
                self.tick()
                if time.monotonic() - wall_started > timeout:
                    self._nav_failure_kind = 'navigation_timeout'
                    self.log('NAV2: goal timeout; cancelling safely')
                    self._cancel_nav_goal(handle)
                    return False
                current = self.pose()
                if current is not None:
                    if ref is None or math.dist(current[:2], ref[:2]) > .10:
                        ref = current
                        progress_sim, progress_wall = self.sim, time.monotonic()
                    elif stall > 0 and (self.sim - progress_sim > stall and
                                        time.monotonic() - progress_wall > 2.0):
                        self._nav_failure_kind = 'navigation_stalled'
                        self.log(f'NAV2: less than 10 cm of progress for {stall:.0f} sim sec; cancelling')
                        self._cancel_nav_goal(handle)
                        return False
            ok = result.result().status == GoalStatus.STATUS_SUCCEEDED
            if not ok:
                self._nav_failure_kind = 'navigation_result_not_success'
            return ok
        except BaseException:
            self._cancel_nav_goal(handle)
            raise
        finally:
            self.nav_active = False
            self.goal_handle = None
            self.stop()

    def _at_goal_with_fresh_localization(self, goal):
        """Only omit a redundant Nav2 goal when a *fresh* TF proves we are there.

        This is an optimization, NOT an alternative obstacle/clearance check.
        Uncertain or stale localization always means send the regular Nav2 goal.
        """
        try:
            transform = self.tf.lookup_transform('map', 'base_footprint', Time())
            stamp = Time.from_msg(transform.header.stamp)
            age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
            if not -0.05 <= age <= 0.25:
                return False
            q = transform.transform.rotation
            xy = (transform.transform.translation.x + START[0],
                  transform.transform.translation.y + START[1])
            yaw = 2 * math.atan2(q.z, q.w)
            # Conservative tolerances: never skip an alignment just because
            # the robot is in the same general location.
            return (math.dist(xy, goal[:2]) <= .025 and
                    abs(wrap(yaw-goal[2])) <= .05)
        except Exception:
            return False

    def _remaining_waypoints(self, points):
        """Skip already achieved LEADING checkpoints, never future ones."""
        remaining = list(points)
        while remaining and self._at_goal_with_fresh_localization(remaining[0]):
            self.log('      Nav2 leading checkpoint already reached; skipped')
            remaining.pop(0)
        return remaining

    def nav2_go(self, points, timeout=240):
        """Use the existing route, prune only verified reached leading checkpoints.

        Unlike the original Claude file, an unconfirmed near-goal pose never
        passes as success and a supervisor hold never triggers a forced retry.
        """
        for attempt in (1, 2):
            remaining = self._remaining_waypoints(points)
            if not remaining:
                return True
            if len(remaining) > 1 and self.navp.wait_for_server(timeout_sec=2):
                g = NavigateThroughPoses.Goal()
                g.poses = [self.pose_msg(*p) for p in remaining]
                if self.run_goal(self.navp, g, timeout):
                    return True
                self.log(f'Nav2 through-poses failed ({self._nav_failure_kind})')
                remaining = self._remaining_waypoints(remaining)
            failed = False
            for p in remaining:
                g = NavigateToPose.Goal()
                g.pose = self.pose_msg(*p)
                if not self.run_goal(self.nav, g, timeout):
                    failed = True
                    self.log(f'Nav2 waypoint failed ({self._nav_failure_kind})')
                    break
            if not failed:
                return True
            if self.estop:
                return False
            # Do not try to fight a supervisor refusal with repeated goals.
            if self.last_safety_reason and any(
                    tag in self.last_safety_reason for tag in
                    ('unsafe','unvalidated','obstructed','out_of_range','halt',
                     'collision','invalid','uncertain','stale','emergency')):
                self.log('Nav2 retry disabled: supervisor reason='+self.last_safety_reason)
                return False
            if attempt == 1:
                self.log('Nav2 recoverable failure: one bounded retry')
        return False

    def pulse(self, color, index, action):
        for attempt in range(3):
            reply = self.request_pulse(color,index,action)
            if reply['ok']:
                return reply['reason']
            if reply['reason'] != 'selected_cube_unconfirmed' or attempt == 2:
                raise RuntimeError('Contact refused: '+reply['reason'])
            # The supervisor has revoked the previous segment and sent zero.
            # Require two distinct new camera frames before requesting again.
            self.good_frames.clear()
            deadline = time.monotonic()+1.2
            while time.monotonic() < deadline:
                self.tick()
                if len(self.good_frames) == 2 and self.good_frames[0][1] == self.good_frames[1][1]:
                    break
            else:
                raise RuntimeError('Selected cube could not be reacquired at rest')

    def request_pulse(self, color, index, action):
        token = uuid.uuid4().hex
        self.reply = None
        self._pending_token = token
        started = time.monotonic()
        try:
            self.request.publish(String(data=json.dumps(dict(
                token=token, color=color, segment=index,
                stamp=self.get_clock().now().nanoseconds*1e-9,
                action=action, short_test=self.short_test))))
            while time.monotonic() - started < 5:
                self.tick()
                if self.reply is not None:
                    result = self.reply
                    if not isinstance(result.get('ok'), bool) or not isinstance(result.get('reason'), str):
                        raise RuntimeError('Malformed contact supervisor response')
                    return result
            raise RuntimeError('Contact supervisor response timed out')
        finally:
            self._pending_token = None

    def ensure_guard(self):
        # The supervisor reports its real publisher/subscriber topology.
        start = time.monotonic()
        while time.monotonic() - start < 20.0:
            self.tick()
            state = self.safety_report
            if state is None:
                continue
            if state.get('safety_halt_latched') or state.get('emergency_latched'):
                raise RuntimeError('Safety supervisor latched a stop: ' +
                                   str(state.get('reason')))
            if state.get('guarded_pipeline') and state.get('motion_requested'):
                return
        raise RuntimeError('Guarded command pipeline not confirmed; no motion permitted')

    def wait_nav_idle(self):
        # Navigation lease lasts 0.3s; do not send contact while Nav2 is active.
        started = time.monotonic()
        while time.monotonic() - started < 0.37:
            self.tick()

    def align_with_safe_spin(self, heading):
        p = self.wait_pose()
        error = wrap(heading - p[2])
        if abs(error) <= 0.085:
            return
        turn = Spin.Goal()
        turn.target_yaw = error
        turn.time_allowance.sec = 23
        if not self.run_goal(self.spin_action, turn, 27):
            raise RuntimeError('Safe Nav2 alignment failed')
        p = self.wait_pose()
        if abs(wrap(heading-p[2])) > 0.14:
            raise RuntimeError('Heading outside controlled-contact alignment envelope')

    def verify_delivery(self, color, response):
        if response != 'contained':
            raise RuntimeError(color + ': destination not sensor-verified (' + response + ')')
        # 'contained' is emitted *only* by the supervisor once the observed
        # cube, its uncertainty and AMCL covariance satisfy contained(). The
        # supervisor protects the goal thereafter. No guessed odometric score.
        self.verified[color] = round(self.sim - self.mission_start_sim, 3)
        self.transition('VERIFYING_DELIVERY', color + ' sensor-contained')
        self.log('VERIFIED ' + color + ' target at sim t=' +
                 str(self.verified[color]))

    def deliver(self, colour):
        self.color = self.label = colour
        segments = ROUTES[colour][2]
        for i, (p, q, distance, waypoints, mode) in enumerate(segments, 1):
            self.transition('NAVIGATING', f'{colour} segment {i}/{len(segments)}')
            heading = math.atan2(q[1]-p[1], q[0]-p[0])
            # The current safety supervisor validates contact only within
            # MAX_GAP=1.05m. Keep this existing guarded staging strategy.
            distance = .92 if colour == 'green' else max(distance, .86)
            approach = (p[0]-distance*math.cos(heading),
                        p[1]-distance*math.sin(heading), heading)
            points = [(x, y, math.radians(deg)) for x, y, deg in waypoints]
            green_first = colour == 'green' and i == 1
            if green_first:
                # This green observation / side-on staging pattern already
                # reached the cube in the uploaded successful short-push log.
                vantage = (approach[0]+.04, p[1]-.55, .52)
                if not self.step(i, 'Nav2 observation', self.nav2_go, [vantage]):
                    raise RuntimeError('Green observation navigation failed')
                approach = (approach[0]+.025, approach[1]+.095, math.pi/2)
            if not self.step(i, 'Nav2 approach', self.nav2_go, points + [approach]):
                raise RuntimeError(f'{colour} segment {i}: staging navigation failed')
            self.transition('ALIGNING', f'{colour} segment {i}')
            # The spin action operates through Nav2 and its safety supervisor.
            if green_first or abs(wrap(heading-self.wait_pose()[2])) > .085:
                self.step(i, 'Nav2 alignment', self.align_with_safe_spin, heading)
            self.wait_nav_idle()
            self.transition('PUSHING', f'{colour} segment {i}')
            advance_start = self.sim
            result = None
            pulses = 0
            for pulses in range(1, 141):
                result = self.pulse(colour, i, 'advance')
                if result == 'pulse_complete':
                    continue
                if result == 'short_push_observed':
                    raise RuntimeError('Unexpected short-push result in full-mission mode')
                if result not in ('waypoint', 'contained'):
                    raise RuntimeError('Unexpected contact completion: ' + str(result))
                break
            else:
                raise RuntimeError(f'{colour} segment {i}: 140-pulse budget exhausted')
            self.log(f'{colour} segment {i}: {pulses} verified push requests, '
                     f'{self.sim - advance_start:.1f} simulated seconds, finish={result}')
            if i == len(segments):
                self.verify_delivery(colour, result)
            elif result != 'waypoint':
                raise RuntimeError('Premature containment at non-final segment')
            # For the VERY LAST cube, the supervisor has already stopped on
            # sensor-confirmed containment. There is no next route, so do not
            # spend extra competition seconds retreating from the final zone.
            if colour == self.order[-1] and i == len(segments):
                self.stop()
                self.log('FINAL DELIVERY VERIFIED: robot stopped; no extra retreat')
                break
            # Earlier segments/cubes still need a verified withdrawal to
            # clear the robot and advance the supervisor's segment state.
            withdraw_start = self.sim
            for retreats in range(1, 21):
                response = self.pulse(colour, i, 'withdraw')
                if response == 'withdrawn':
                    self.log(f'{colour} segment {i}: withdrawn in {retreats} pulses '
                             f'({self.sim-withdraw_start:.1f} sim s)')
                    break
                if response != 'pulse_complete':
                    raise RuntimeError('Unexpected retreat result: ' + response)
            else:
                raise RuntimeError(f'{colour} segment {i}: withdrawal not completed')
        if colour not in self.verified:
            raise RuntimeError(colour + ': delivery never confirmed')
        self.log(f'COMPETITION DELIVERY: {colour} CONFIRMED')

    def wait_nav2_lifecycle_active(self, timeout=120.0):
        """Wait until ALL Nav2 managed nodes are ACTIVE, not merely discoverable.

        An action server can appear in DDS while its lifecycle node is still
        INACTIVE. Sending goals during activation yields goal_rejected even
        though wait_for_server() reports success. Never send motion in that state.
        """
        names = ('map_server', 'amcl', 'planner_server',
                 'controller_server', 'behavior_server', 'bt_navigator')
        clients = {name: self.create_client(GetState, '/' + name + '/get_state')
                   for name in names}
        active = set()
        inflight = {}
        last_poll = {}
        deadline = time.monotonic() + timeout
        last_message = time.monotonic()
        while time.monotonic() < deadline:
            self.tick()
            now = time.monotonic()
            for name in names:
                if name in active:
                    continue
                future = inflight.get(name)
                if future is not None and future.done():
                    try:
                        response = future.result()
                        if (response is not None and
                                response.current_state.id == State.PRIMARY_STATE_ACTIVE):
                            active.add(name)
                            self.log('Nav2 lifecycle ACTIVE: ' + name)
                    except Exception as exc:
                        self.log('Nav2 lifecycle check pending ' + name + ': ' + str(exc))
                    finally:
                        inflight.pop(name, None)
                if (name not in active and name not in inflight and
                        now - last_poll.get(name, -1e9) >= .5 and
                        clients[name].service_is_ready()):
                    inflight[name] = clients[name].call_async(GetState.Request())
                    last_poll[name] = now
            if len(active) == len(names):
                self.log('All Nav2 lifecycle nodes ACTIVE; navigation goals permitted')
                return
            if now - last_message > 10.0:
                self.log('Waiting for Nav2 ACTIVE: ' + ', '.join(
                    name for name in names if name not in active))
                last_message = now
        raise RuntimeError('Nav2 activation timeout; not ACTIVE: ' + ', '.join(
            name for name in names if name not in active))

    def wait_ready(self):
        self.transition('INITIALIZING', 'Nav2, AMCL and safety graph')
        t0 = time.monotonic()
        while not self.nav.wait_for_server(timeout_sec=1.0):
            self.tick()
            if time.monotonic() - t0 > 120:
                raise RuntimeError('Nav2 navigate_to_pose server unavailable')
        if not self.spin_action.wait_for_server(timeout_sec=10):
            raise RuntimeError('Nav2 Spin action server unavailable')
        # An available Nav2 action server may still be lifecycle INACTIVE.
        # The prior v1 trial sent its first goal before BT Navigator activation.
        self.wait_nav2_lifecycle_active(timeout=120)
        self.wait_pose(timeout=120)
        t0 = time.monotonic()
        while self.sim <= 0:
            self.tick()
            if time.monotonic()-t0 > 40:
                raise RuntimeError('Simulation clock unavailable')
        self.ensure_guard()
        start = self.sim
        while self.sim-start < float(self.get_parameter('start_delay_sec').value):
            self.tick()

    def run(self):
        self.wait_ready()
        self.mission_start_sim = self.sim
        self.transition('NAVIGATING', 'full mission green -> red -> blue (Nav2 ACTIVE)')
        for color in self.order:
            self.deliver(color)
        if set(self.verified) != {'green','red','blue'}:
            raise RuntimeError('All three verified deliveries not recorded')
        if self.safety_report is None or self.safety_report.get('safety_halt_latched'):
            raise RuntimeError('Safety reporting unavailable or halt latched')
        if self.sim - self.mission_start_sim >= 480.0:
            raise RuntimeError('All deliveries were not completed inside the 480s limit')
        self.transition('COMPLETED', 'all 3/3 cubes sensor-confirmed')
        self.stop()
        self.emit_result('SUCCESS', 'green, red, blue confirmed')


def main():
    rclpy.init()
    node = None
    try:
        node = CubePusher()
        node.run()
    except Aborted as exc:
        if node is not None:
            if node.safety_failure:
                node.transition('FAILED', 'safety halt: ' + node.safety_failure)
                node.emit_result('FAILED', node.safety_failure)
            else:
                node.transition('EMERGENCY_STOPPED', str(exc))
                node.emit_result('EMERGENCY_STOPPED', str(exc))
    except (RuntimeError, ValueError) as exc:
        if node is not None:
            node.transition('FAILED', str(exc))
            node.emit_result('FAILED', str(exc))
    except KeyboardInterrupt:
        if node is not None:
            node.transition('EMERGENCY_STOPPED', 'operator interrupt')
            node.emit_result('EMERGENCY_STOPPED', 'operator interrupt')
    finally:
        if node is not None:
            try:
                node.stop()
                # Allow DDS to publish the final result without moving robot.
                end = time.monotonic() + 0.30
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.01)
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
