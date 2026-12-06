#!/usr/bin/env python3
"""Three-color task using supervisor-acknowledged motion and measured containment."""
import math
import signal
import time

import rclpy
from nav2_msgs.action import Spin
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions

import cube_pusher_fast_3cubes as fast
from cube_pusher_fast_3cubes import MissionError
from cube_pusher_fast_3cubes_guarded_v2 import CANDIDATE, REQUEST, RESULT, SUPERVISOR
from contact_control import MAX_YAW
from cube_pusher_fast_3cubes_guarded_v3 import GuardedPusher as GuardedV3
from push_routes_guarded_v4 import ORIGINAL, ROUTES, standoff


class GuardedPusher(GuardedV3):
    def pipeline_ready(self):
        own = self.get_fully_qualified_name()
        publishers = self.get_publishers_info_by_topic
        subscribers = self.get_subscriptions_info_by_topic
        return (self.safety.get('motion_requested') is True
                and self.safety.get('guarded_pipeline') is True
                and self.sim - self.report_sim <= 2.5
                and time.monotonic() - self.guard_wall <= 0.3
                and fast.endpoint_names(publishers('/cmd_vel')) == [SUPERVISOR]
                and all(fast.endpoint_names(publishers(topic)) == ['/cube_detector_contact_v4']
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
            points.append((p[0]-standoff(self.color, index)*math.cos(heading),p[1]-standoff(self.color, index)*math.sin(heading),heading))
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

    def segment(self, index, spec):
        # The inherited mission performs independent post-withdrawal containment
        # verification for all three colors. Supply the checked V4 centerline.
        super().segment(index, ROUTES[self.color][index-1])

    def observation(self, frame, final):
        if final and self.frame_identity(frame) != self.segment_track:
            return None
        return super().observation(frame, final)

    def target_image_observation(self, image, info):
        fix = super().target_image_observation(image, info)
        if fix is None:
            return None
        # A saturation-separated silhouette still needs the detector's same
        # ID on this exact exposure. A new same-color ID cannot claim delivery.
        for frame in self.camera:
            if frame.header.stamp == image.header.stamp and self.frame_identity(frame) == self.segment_track:
                return fix
        return None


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
