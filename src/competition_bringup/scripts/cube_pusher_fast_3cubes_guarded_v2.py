#!/usr/bin/env python3
"""Run the optimized seven-segment mission with the workspace contact supervisor.

Inherit the optimized task's action handling, timestamped TF, simulation
deadline and stationary camera verification. Only Nav2 supplies candidate
Twists. The supervisor executes and acknowledges every advance and withdrawal.
"""
import json
import math
import signal
import time
import uuid
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import Spin
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

import cube_pusher_fast_3cubes as fast
from contact_control import MAX_GAP, MAX_OBSERVATION_AGE, MAX_YAW, PULSE
from push_routes import ROUTES, START

SUPERVISOR = '/nav2_safety_supervisor'
CANDIDATE = '/competition/task_command'
REQUEST = '/competition/contact_request'
RESULT = '/competition/contact_result'
LIFECYCLE_NODES = ('map_server', 'amcl', 'planner_server', 'controller_server',
                   'behavior_server', 'bt_navigator')
NAV_V, NAV_W = 0.10, 0.25


class GuardedPusher(fast.CubePusher):
    def __init__(self):
        super().__init__()
        self.declare_parameter('short_push_test', False)
        self.spin_action = ActionClient(self, Spin, 'spin')
        self.manager = self.create_client(Trigger, '/lifecycle_manager_nav2/is_active')
        self.states = {name: self.create_client(GetState, '/' + name + '/get_state')
                       for name in LIFECYCLE_NODES}
        self.safety = {}
        self.report_sim = -math.inf
        self.report_count = 0
        self.guard_wall = -math.inf
        self.confirmed_protection = set()
        self.fault = None
        self.token = None
        self.reply = None
        self.last_candidate = -math.inf
        self.scaling_reported = False
        self.create_subscription(String, '/nav2/safety_status', self.on_safety, 2)
        self.create_subscription(Bool, '/competition/guard_ready', self.on_guard, 1)
        self.create_subscription(String, RESULT, self.on_result, 4)
        # Check resolved names before creating any command publisher, including
        # on standalone invocation with arbitrary ROS command-line arguments.
        for topic in (CANDIDATE, REQUEST, RESULT, '/nav2_cmd_vel', '/cmd_vel',
                      fast.DRIVE_TOPIC, '/emergency_stop', '/competition/guard_ready',
                      '/nav2/safety_status'):
            if self.resolve_topic_name(topic) != topic:
                raise fast.MissionError('unexpected command/safety remap: ' + topic)
        self.request = self.create_publisher(String, REQUEST, 1)
        self.abort_contact = self.create_publisher(Bool, '/emergency_stop', 1)
        self.output = self.create_publisher(Twist, CANDIDATE, 1)

    def on_guard(self, msg):
        if msg.data:
            self.guard_wall = time.monotonic()
        else:
            self.on_estop(Bool(data=True))

    def on_result(self, msg):
        data = json.loads(msg.data)
        if self.token is not None and data.get('token') == self.token:
            if type(data.get('ok')) is not bool or not isinstance(data.get('reason'), str):
                self.fault = 'malformed contact acknowledgement'
            else:
                self.reply = data

    def on_safety(self, msg):
        self.safety = json.loads(msg.data)
        self.report_count += 1
        self.report_sim = self.get_clock().now().nanoseconds * 1e-9
        targets = self.safety['protected_targets']
        if self.safety['safety_halt_latched'] or self.safety['emergency_latched']:
            self.fault = 'supervisor stopped: ' + self.safety['reason']
        elif any(state == 'containment_unconfirmed' for state in targets.values()):
            self.fault = 'supervisor lost delivery containment'
        elif not self.confirmed_protection.issubset(targets):
            self.fault = 'supervisor lost a previously protected target'

    def tick(self):
        super().tick()
        if self.fault:
            raise fast.MissionError(self.fault)

    def pipeline_ready(self):
        own = self.get_fully_qualified_name()
        publishers = self.get_publishers_info_by_topic
        subscribers = self.get_subscriptions_info_by_topic
        return (self.safety.get('motion_requested') is True
                and self.safety.get('guarded_pipeline') is True
                and self.sim - self.report_sim <= 2.5
                and time.monotonic() - self.guard_wall <= 0.3
                and fast.endpoint_names(publishers('/cmd_vel')) == [SUPERVISOR]
                and all(fast.endpoint_names(publishers(topic)) == ['/cube_detector_contact_v2']
                        for topic in ('/cube_detector/detections_3d', '/cube_detector/status'))
                and fast.endpoint_names(publishers(fast.DRIVE_TOPIC)) == ['/cmd_vel_guard']
                and fast.endpoint_names(publishers(CANDIDATE)) == [own]
                and SUPERVISOR in fast.endpoint_names(subscribers(CANDIDATE))
                and fast.endpoint_names(publishers(REQUEST)) == [own]
                and fast.endpoint_names(subscribers(REQUEST)) == [SUPERVISOR]
                and fast.endpoint_names(publishers(RESULT)) == [SUPERVISOR]
                and self.request.get_subscription_count() == 1
                and self.output.get_subscription_count() > 0)

    def await_future(self, future, deadline):
        while not future.done():
            self.tick()
            if time.monotonic() >= deadline:
                raise fast.MissionError('lifecycle query timed out')
        return future.result()

    def lifecycle_active(self, deadline):
        clients = (self.manager, *self.states.values())
        if not all(c.service_is_ready() for c in clients):
            return False
        # One existing manager performs all transitions. Query its aggregate
        # state and all six actual managed nodes before dispatching a goal.
        managed = self.manager.call_async(Trigger.Request())
        if not self.await_future(managed, deadline).success:
            return False
        futures = [client.call_async(GetState.Request()) for client in self.states.values()]
        active = True
        for future in futures:
            state = self.await_future(future, deadline).current_state
            active = (state.id == State.PRIMARY_STATE_ACTIVE) and active
        return active

    def ready(self):
        if self.get_parameter('short_push_test').value:
            raise fast.MissionError('full mission requires short_push_test:=false')
        if not self.get_parameter('use_sim_time').value:
            raise fast.MissionError('use_sim_time:=true required')
        if self.get_parameter('order').value != ','.join(fast.ORDER):
            raise fast.MissionError('full mission requires green,red,blue')
        if ROUTES != fast.ROUTES or START != fast.START:
            raise fast.MissionError('task and supervisor route geometry differ')
        delay = float(self.get_parameter('start_delay_sec').value)
        if not math.isfinite(delay) or not 0 <= delay < fast.LIMIT_SEC:
            raise fast.MissionError('invalid start_delay_sec')
        self.status('Waiting for Nav2 lifecycle manager, six active nodes and guarded inputs')
        deadline = time.monotonic() + 150.0
        next_poll = 0.0
        while time.monotonic() < deadline:
            self.tick()
            if time.monotonic() < next_poll:
                continue
            next_poll = time.monotonic() + 0.25
            if not self.pipeline_ready() or self.safety.get('reason') != 'nav2_command_idle':
                continue
            if self.safety['protected_targets']:
                raise fast.MissionError('competition supervisor already has delivered cubes')
            if (self.pose() is None or self.last_frame <= 0
                    or not 0 <= self.sim-self.last_frame <= 0.5):
                continue
            if (self.nav.server_is_ready() and self.spin_action.server_is_ready()
                    and self.lifecycle_active(deadline)):
                self.armed = True
                break
        else:
            raise fast.MissionError('readiness timeout; supervisor: %s' % self.safety.get('reason'))
        self.status('Nav2 ACTIVE; guarded full mission green,red,blue')
        until = self.sim + delay
        while self.sim < until:
            self.tick()

    def send(self, p, v, w, pushing=False):
        # Only run_goal's accepted Nav2 action can use this relay. Limit both
        # components by the same factor to preserve Nav2's requested curvature.
        if (not self.armed or not self.nav_active or self.estop or self.token is not None
                or pushing or not all(math.isfinite(a) for a in (v, w))):
            raise fast.MissionError('invalid Nav2 candidate or concurrent contact')
        if abs(v) > 0.8 or abs(w) > 1.5:
            raise fast.MissionError('Nav2 candidate exceeds competition limits')
        scale = max(1.0, abs(v)/NAV_V, abs(w)/NAV_W)
        if scale > 1 and not self.scaling_reported:
            self.get_logger().info('Scaling Nav2 candidates to 0.10 m/s and 0.25 rad/s')
            self.scaling_reported = True
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v/scale, w/scale
        self.output.publish(cmd)
        self.last_candidate = time.monotonic()

    def stop(self):
        super().stop()
        self.last_candidate = time.monotonic()

    def run_goal(self, client, goal, endpoint):
        if (self.token is not None or not client.server_is_ready()
                or not self.lifecycle_active(time.monotonic() + 3.0)):
            raise fast.MissionError('Nav2 goal unavailable or contact still active')
        super().run_goal(client, goal, endpoint)

    def stage_segment(self, index, spec):
        p, q, original_distance, waypoints, mode = spec
        heading = math.atan2(q[1]-p[1], q[0]-p[0])
        green = self.color == 'green' and index == 1
        distance = 0.92 if green else max(original_distance, 0.86)
        x = p[0] - distance*math.cos(heading)
        y = p[1] - distance*math.sin(heading)
        points = [(wx, wy, math.radians(deg)) for wx, wy, deg in waypoints]
        if isinstance(mode, list):
            # This close-in via was an open-loop move in the original. Submit
            # it to the planner with the same coordinates and obstacle layers.
            points.extend((wx, wy, math.atan2(y-wy, x-wx)) for wx, wy in mode)
        if green:
            # Current task's camera vantage and side-on staging leg.
            self.navigate([(x+0.04, p[1]-0.55, 0.52)])
            points.append((x+0.025, y+0.095, math.pi/2))
        else:
            points.append((x, y, heading))
        self.navigate(points)
        pose = self.wait_pose()
        delta = fast.wrap(heading-pose[2])
        if abs(delta) > MAX_YAW/2:
            turn = Spin.Goal()
            turn.target_yaw = delta
            turn.time_allowance.sec = 20
            self.run_goal(self.spin_action, turn, pose)
        if abs(fast.wrap(heading-self.wait_pose()[2])) > MAX_YAW:
            raise fast.MissionError('Nav2 staging heading outside contact envelope')
        # Even a zero Twist renews the supervisor's 0.30 wall-second Nav2
        # lease. Do not publish heartbeat zeros while a pulse is in progress.
        while time.monotonic()-self.last_candidate < 0.35:
            self.tick()

    def reacquire(self):
        # No motion request is outstanding. Require the original segment ID
        # on two distinct fresh images, including after a recovery withdrawal.
        self.camera.clear()
        after = self.get_clock().now().nanoseconds * 1e-9
        seen = deque(maxlen=2)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            self.tick()
            while self.camera:
                frame = self.camera.popleft()
                stamp = fast.seconds(frame.header.stamp)
                if stamp <= after or not 0 <= self.sim-stamp <= MAX_OBSERVATION_AGE:
                    continue
                identity = self.frame_identity(frame)
                after = stamp
                if identity:
                    if self.segment_track and identity != self.segment_track:
                        raise fast.MissionError('selected cube track changed during reacquisition')
                    seen.append((stamp, identity))
                    if (len(seen) == 2 and seen[0][1] == seen[1][1]
                            and seen[1][0]-seen[0][0] <= MAX_OBSERVATION_AGE):
                        self.segment_track = identity
                        return
                else:
                    seen.clear()
        raise fast.MissionError('cube could not be reacquired at rest')

    def frame_identity(self, frame):
        matches = [d for d in frame.detections if d.results
                   and d.results[0].hypothesis.class_id == self.color + '_cube']
        if len(matches) == 1 and .65 <= matches[0].results[0].hypothesis.score <= 1.0:
            return matches[0].id
        return None

    def request_pulse(self, index, action):
        if self.nav_active or self.token is not None:
            raise fast.MissionError('overlapping navigation/contact requests')
        self.tick()
        self.token = uuid.uuid4().hex
        self.reply = None
        payload = dict(token=self.token, color=self.color, segment=index, action=action,
                       short_test=False, stamp=self.get_clock().now().nanoseconds * 1e-9)
        self.request.publish(String(data=json.dumps(payload)))
        deadline = time.monotonic() + 5.0
        while self.reply is None:
            self.tick()
            if time.monotonic() >= deadline:
                # An absent result can mean the supervisor is still driving.
                # Keep the token live for halt(); never replay ambiguous motion.
                raise fast.MissionError('no contact acknowledgement for ' + action)
        reply = self.reply
        self.token = self.reply = None
        return reply

    def pulses_until(self, index, action, terminal, budget):
        for _ in range(budget):
            for attempt in range(3):
                reply = self.request_pulse(index, action)
                if reply['ok']:
                    break
                reason = reply['reason']
                if reason not in ('selected_cube_unconfirmed', 'contact_not_ready') or attempt == 2:
                    raise fast.MissionError(f'{action} refused: {reason}')
                if reason == 'selected_cube_unconfirmed':
                    self.track_losses += 1
                    if self.track_losses > 3:
                        raise fast.MissionError('segment camera recovery budget exhausted')
                self.reacquire()
                if (reason == 'selected_cube_unconfirmed' and self.track_losses >= 2
                        and action == 'advance' and self.advanced and not self.recovery_withdrawal):
                    # Repeated loss at the same contact segment. Only after
                    # measured identity returns, request ONE normal withdrawal
                    # pulse; the supervisor can still veto it on each tick.
                    self.recovery_withdrawal = True
                    self.status(self.stage + ' requesting one guarded camera withdrawal')
                    back = self.request_pulse(index, 'withdraw')
                    if not back['ok'] or back['reason'] not in ('pulse_complete', 'withdrawn'):
                        raise fast.MissionError('recovery withdrawal refused: ' + back['reason'])
                    self.reacquire()
            reason = reply['reason']
            if reason == terminal:
                return
            if reason != 'pulse_complete':
                raise fast.MissionError(f'unexpected {action} result {reason}; expected {terminal}')
            if action == 'advance':
                self.advanced = True
        raise fast.MissionError(f'{action} pulse budget exhausted before {terminal}')

    def segment(self, index, spec):
        self.stage = f'{self.color} segment {index}'
        self.status(self.stage + ' staging')
        self.stage_segment(index, spec)
        self.track_losses = 0
        self.advanced = self.recovery_withdrawal = False
        self.segment_track = None
        if self.camera:
            last = self.camera[-1]
            if 0 <= self.sim-fast.seconds(last.header.stamp) <= MAX_OBSERVATION_AGE:
                self.segment_track = self.frame_identity(last)
        if not self.segment_track:
            self.reacquire()
        terminal = 'contained' if index == len(ROUTES[self.color][2]) else 'waypoint'
        self.status(f'{self.stage} advancing to {terminal}')
        travel_budget = math.ceil((math.dist(spec[0], spec[1])+MAX_GAP)/PULSE) + 4
        self.pulses_until(index, 'advance', terminal, travel_budget)
        self.status(f'{self.stage} {terminal}; withdrawing')
        self.pulses_until(index, 'withdraw', 'withdrawn', math.ceil(MAX_GAP/PULSE) + 4)

    def verify_delivery(self, zone):
        # Called only after terminal 'contained' AND completed 'withdrawn'.
        # Require the optimized task's independent, post-withdrawal camera fix.
        previous_report = self.report_count
        fix = super().verify_delivery(zone)
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            self.tick()
            targets = self.safety.get('protected_targets', {})
            if (self.report_count > previous_report and self.color in targets
                    and targets[self.color] in ('contained', 'awaiting_observation')
                    and set(self.delivered).issubset(targets)):
                self.confirmed_protection.add(self.color)
                return fix
        raise fast.MissionError('supervisor did not retain the verified target')

    def halt(self):
        # This protocol has no per-token cancel. Revoke any pulse whose result
        # is unknown using the existing latched E-stop accepted by both nodes.
        if self.token is not None and rclpy.ok():
            self.abort_contact.publish(Bool(data=True))
            self.get_logger().error('E-stop sent for outstanding contact ' + self.token)
            deadline = time.monotonic() + 0.6
            while self.reply is None and rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.025)
        super().halt()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = GuardedPusher()

        def interrupt(signum, _frame):
            node.fault = f'interrupted by signal {signum}'

        signal.signal(signal.SIGINT, interrupt)
        signal.signal(signal.SIGTERM, interrupt)
        node.run()
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        if node is not None and rclpy.ok():
            node.stop()
            elapsed = node.sim-node.start_sim if node.start_sim is not None else 0.0
            node.status(f'ABORT {node.stage}: {exc}; {len(node.delivered)}/3 verified; '
                        f'{elapsed:.1f} simulated seconds')
        else:
            print(f'Guarded mission initialization failed: {exc}', flush=True)
        return 1
    finally:
        try:
            if node is not None and rclpy.ok():
                node.halt()
        except ExternalShutdownException:
            pass
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
