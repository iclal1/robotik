#!/usr/bin/env python3
"""Three-color task using supervisor-acknowledged motion and measured containment."""
import json
import math
import signal
import time
import uuid

import rclpy
from nav2_msgs.action import Spin
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

import cube_pusher_fast_3cubes as fast
from cube_pusher_fast_3cubes import CUBE_RADIUS, ZONE_HALF, MissionError
from cube_pusher_fast_3cubes_guarded_v2 import (CANDIDATE, REQUEST, RESULT, SUPERVISOR,
                                                GuardedPusher as GuardedV2)
from contact_control import MAX_GAP, MAX_OBSERVATION_AGE, MAX_YAW, PULSE
from push_routes_guarded_v3 import ORDER, ORIGINAL, ROUTES, STANDOFF


class GuardedPusher(GuardedV2):
    def pipeline_ready(self):
        own = self.get_fully_qualified_name()
        publishers = self.get_publishers_info_by_topic
        subscribers = self.get_subscriptions_info_by_topic
        return (self.safety.get('motion_requested') is True
                and self.safety.get('guarded_pipeline') is True
                and self.sim - self.report_sim <= 2.5
                and time.monotonic() - self.guard_wall <= 0.3
                and fast.endpoint_names(publishers('/cmd_vel')) == [SUPERVISOR]
                and all(fast.endpoint_names(publishers(topic)) == ['/cube_detector_contact_v3']
                        for topic in ('/cube_detector/detections_3d', '/cube_detector/status'))
                and fast.endpoint_names(publishers(fast.DRIVE_TOPIC)) == ['/cmd_vel_guard']
                and fast.endpoint_names(publishers(CANDIDATE)) == [own]
                and SUPERVISOR in fast.endpoint_names(subscribers(CANDIDATE))
                and fast.endpoint_names(publishers(REQUEST)) == [own]
                and fast.endpoint_names(subscribers(REQUEST)) == [SUPERVISOR]
                and fast.endpoint_names(publishers(RESULT)) == [SUPERVISOR]
                and self.request.get_subscription_count() == 1
                and self.output.get_subscription_count() > 0)

    def stage_segment(self, index, spec):
        p, q = spec
        heading = math.atan2(q[1]-p[1], q[0]-p[0])
        points = []
        if index == 1:
            points.extend((wx,wy,math.radians(deg)) for wx,wy,deg in
                          ORIGINAL[self.color][2][0][3])
        if self.color == 'green' and index == 1:
            # Keep both proven V2 camera/staging goals, then align with the
            # corrected push line through the second wall opening.
            a,b = ORIGINAL['green'][2][0][:2]
            old_heading = math.atan2(b[1]-a[1],b[0]-a[0])
            x,y = a[0]-.92*math.cos(old_heading),a[1]-.92*math.sin(old_heading)
            self.navigate([(x+.04,a[1]-.55,.52)])
            points.append((x+.025,y+.095,math.pi/2))
        else:
            points.append((p[0]-STANDOFF*math.cos(heading),p[1]-STANDOFF*math.sin(heading),heading))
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

    def request_pulse(self, index, action):
        if self.nav_active or self.token is not None:
            raise fast.MissionError('overlapping navigation/contact requests')
        self.tick()
        self.token = uuid.uuid4().hex
        self.reply = None
        payload = dict(token=self.token, color=self.color, segment=index, action=action,
                       track_id=int(self.segment_track.rsplit('_',1)[1]), short_test=False, stamp=self.get_clock().now().nanoseconds * 1e-9)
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
            reply = self.request_pulse(index,action)
            if not reply['ok'] and reply['reason']=='selected_cube_unconfirmed':
                # Request the guarded retreat while the last measured identity
                # still exists. A stationary acquisition follows every retreat.
                if self.recovery_withdrawal:
                    raise MissionError('second loss of selected cube after recovery')
                self.recovery_withdrawal = True
                recovery = self.request_pulse(index,'recover')
                if not recovery['ok'] and recovery['reason'] != 'recovery_not_authorized':
                    raise MissionError('recovery refused: '+recovery['reason'])
                self.reacquire()
                reply = self.request_pulse(index,action)
            elif not reply['ok'] and reply['reason'] in ('contact_not_ready','track_or_tf_unconfirmed',
                                                       'selected_cube_missing','selected_identity_unobservable'):
                self.reacquire()
                reply = self.request_pulse(index,action)
            if not reply['ok']:
                raise MissionError(action+' refused: '+reply['reason'])
            if reply['reason'] == terminal:
                return
            if reply['reason'] != 'pulse_complete':
                raise MissionError('unexpected supervisor result: '+reply['reason'])
        raise MissionError(action+' pulse budget exhausted')

    def segment(self, index, spec):
        self.stage = f'{self.color} segment {index}'
        self.status(self.stage + ' staging')
        self.stage_segment(index, spec)
        self.recovery_withdrawal = False
        self.segment_track = None
        if self.camera:
            last = self.camera[-1]
            if 0 <= self.sim-fast.seconds(last.header.stamp) <= MAX_OBSERVATION_AGE:
                self.segment_track = self.frame_identity(last)
        if not self.segment_track:
            self.reacquire()
        terminal = 'contained' if index == len(ROUTES[self.color]) else 'waypoint'
        self.status(f'{self.stage} advancing to {terminal}')
        travel_budget = math.ceil((math.dist(spec[0], spec[1])+MAX_GAP)/PULSE) + 4
        self.pulses_until(index, 'advance', terminal, travel_budget)
        self.status(f'{self.stage} {terminal}; withdrawing')
        self.pulses_until(index, 'withdraw', 'withdrawn', math.ceil(MAX_GAP/PULSE) + 4)

    def run(self):
        self.ready()
        for self.color in ORDER:
            self.camera.clear()
            zone, route = ORIGINAL[self.color][1], ROUTES[self.color]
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
