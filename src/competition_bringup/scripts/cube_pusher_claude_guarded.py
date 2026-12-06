#!/usr/bin/env python3
"""Claude-inspired trial, adapted to the CURRENT guarded cube-pusher.

Preserves the current supervisor's contact_request/contact_result protocol,
route order, safety thresholds, speed limits, and velocity arbitration.
Installed alongside (never instead of) cube_pusher.py. No direct /cmd_vel output.
Claude optimizations are incorporated selectively; the uploaded Claude node
that directly commands /cmd_vel is deliberately NOT launched.
No performance claims: motion speed is enforced by contact_control.SPEED.
"""
import json
import uuid
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose, Spin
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
        super().__init__('cube_pusher_claude_guarded')
        self.declare_parameter('order', 'green,red,blue')
        self.declare_parameter('start_delay_sec', 2.0)
        self.order = [ALIASES.get(c.strip(), c.strip())
                      for c in str(self.get_parameter('order').value).split(',') if c.strip()]
        bad = [c for c in self.order if c not in ROUTES]
        if bad:
            raise ValueError('order icinde bilinmeyen renk: %s' % bad)
        self.declare_parameter('short_push_test', False)
        self.declare_parameter('nav_stall_sec', 25.0)
        self.short_test = self.get_parameter('short_push_test').value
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
        if state.get('safety_halt_latched') and not self.estop:
            self.log('Safety halt: '+reason)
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

    def tick(self):
        rclpy.spin_once(self, timeout_sec=0.05)
        if self.estop:
            raise Aborted()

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

    def deliver(self, colour):
        self.color = self.label = colour
        for i, (p, q, distance, waypoints, mode) in enumerate(ROUTES[colour][2], 1):
            h = math.atan2(q[1]-p[1], q[0]-p[0])
            distance = .92 if colour == "green" else max(distance, .86)
            approach = (p[0]-distance*math.cos(h), p[1]-distance*math.sin(h), h)
            self.status(f'{colour} parca {i}')
            points = [(x, y, math.radians(deg)) for x, y, deg in waypoints]
            # The wheel axle is 5 cm behind base_footprint. Separate the long
            # side-on staging leg from the final turn so a replan during
            # rotation cannot pull the robot back toward the previous goal.
            side_on = colour == 'green' and i == 1
            if side_on:
                # Face the green cube from outside its full normal exclusion
                # before the last staging leg, refreshing the camera track.
                vantage = (approach[0]+.04, p[1]-.55, .52)
                if not self.step(i, 'Nav2 observation', self.nav2_go, [vantage]):
                    raise RuntimeError('Observation navigation failed')
                approach = (approach[0]+.025, approach[1]+.095, math.pi/2)
            if not self.step(i, 'Nav2 approach', self.nav2_go, points+[approach]):
                raise RuntimeError('Staging navigation failed')
            if side_on:
                turn = Spin.Goal()
                turn.target_yaw = wrap(h-self.wait_pose()[2])
                turn.time_allowance.sec = 20
                if not self.run_goal(self.spin_action, turn, 22):
                    raise RuntimeError('Staging turn failed')
            # Let the last zero velocity and the Nav2 request lease expire.
            end = time.monotonic()+.4
            while time.monotonic() < end:
                self.tick()
            # The supervisor controls *every* movement pulse. No direct push
            # or speed shortcut is permitted. Collect per-segment diagnostics
            # so future speed optimization uses real measurements.
            advance_started = time.monotonic()
            advances = 0
            for _ in range(100):
                reply = self.pulse(colour, i, 'advance')
                advances += 1
                self.log(f'{colour} {i}: {reply}')
                if reply in ('waypoint', 'contained', 'short_push_observed'):
                    break
            else:
                raise RuntimeError('Segment pulse budget exhausted')
            advance_elapsed = time.monotonic() - advance_started
            self.times.append((self.label, i, 'guarded_advances', advance_elapsed))
            self.log(f'      guarded push: {advances} pulses, {advance_elapsed:.1f}s wall')
            if self.short_test:
                if reply != 'short_push_observed':
                    raise RuntimeError('No verified short push')
                self.log('Single push observed; supervisor stopped')
                return
            withdrawn_at = time.monotonic()
            withdraws = 0
            for _ in range(16):
                withdraws += 1
                if self.pulse(colour, i, 'withdraw') == 'withdrawn':
                    break
            else:
                raise RuntimeError('Withdrawal incomplete')
            withdraw_elapsed = time.monotonic() - withdrawn_at
            self.times.append((self.label, i, 'guarded_withdraws', withdraw_elapsed))
            self.log(f'      guarded withdrawal: {withdraws} pulses, {withdraw_elapsed:.1f}s wall')
        self.status(f'{colour} bitti')

    def wait_ready(self):
        self.status('Nav2 bekleniyor')
        self.log('Nav2 ve konumlandirma bekleniyor...')
        t0 = time.monotonic()
        while not self.nav.wait_for_server(timeout_sec=1.0):
            self.tick()
            if time.monotonic() - t0 > 180:
                raise RuntimeError('navigate_to_pose bulunamadi')
        self.wait_pose(timeout=120)
        while self.sim == 0.0:
            self.tick()
        s0 = self.sim
        while self.sim - s0 < float(self.get_parameter('start_delay_sec').value):
            self.tick()

    def run(self):
        self.wait_ready()
        self.status('calisiyor')
        wall0, sim0 = time.monotonic(), self.sim
        done = []
        for c in self.order:
            self.deliver(c)
            if self.short_test:
                return
            done.append((c, self.sim - sim0))
        wall, sim = time.monotonic() - wall0, self.sim - sim0
        self.log('===== OZET =====')
        for c, t in done:
            self.log('  %-8s teslim ani: %.0f sn (simulasyon)' % (TR[c], t))
        self.log('  Toplam: %.0f sn simulasyon saati (sinir 480 sn), %.0f sn duvar saati [hiz orani %%%.0f]'
                 % (sim, wall, 100 * sim / max(wall, 1e-6)))
        kinds = {}
        for _, _, n, dt in self.times:
            k = 'Nav2' if n.startswith('Nav2') else ('dogrudan yaklasma' if n.startswith('dogrudan') else n)
            kinds[k] = kinds.get(k, 0) + dt
        for k, v in sorted(kinds.items(), key=lambda x: -x[1]):
            self.log('  %-18s %5.0f sn duvar saati (%%%.0f)' % (k, v, 100 * v / max(wall, 1e-6)))
        self.status('rota_tamamlandi_son_puan_bekleniyor')
        self.log('Route ended; simultaneous final containment requires independent scoring.')


def main():
    rclpy.init()
    node = CubePusher()
    try:
        node.run()
    except Aborted:
        node.status('durduruldu')
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
