#!/usr/bin/env python3
"""V3 contact protocol. The original supervisor owns navigation and all interlocks."""
from collections import deque
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.time import Time

from autonomous_core import path_clear, rate_limit_command
from contact_control import MAX_OBSERVATION_AGE, PULSE, check_envelope, contained, project
from contact_motion_v3 import Fix, Scan, displacement, rot, wall_motion, wall_samples
from motion_safety import (SAFETY_MARGIN_M, camera_candidate_blocks, payload_scan_clear,
                           stopping_distance, swept_clearance)
from nav2_safety_supervisor import (Nav2SafetySupervisor, TimeMsg, inverse_transform_xy,
                                    transform_xy, yaw_of)
from push_routes import CONTACT, FRONT
from push_routes_guarded_v3 import ORDER, ROUTES, segment_geometry


def timestamp(stamp):
    return stamp.sec + stamp.nanosec*1e-9


class Supervisor(Nav2SafetySupervisor):
    def __init__(self):
        super().__init__()
        self.scans = deque(maxlen=5)
        self.history = {}
        self.engagement = None
        self.locked = False
        self.phase = None
        self.recovery_used = set()
        self.recovery_key = None

    def on_scan(self, msg):
        super().on_scan(msg)
        self.scans.append(msg)

    def control_tick(self):
        try:
            super().control_tick()
        except Exception as exc:
            # A failure even in a navigation diagnostic must leave the single
            # velocity authority alive at zero and revoke any outstanding pulse.
            reason = f'{self.reason}: {type(exc).__name__} {exc}'
            self.safety_halt_latched = True
            if self.contact:
                self.finish_contact(False,reason)
            self.stop(reason)
            self.get_logger().error(reason)

    def phase_change(self, phase):
        if self.phase != phase:
            self.get_logger().info(f'{self.contact["color"]} segment {self.contact["index"]} {phase}')
            self.phase = phase

    def on_contact(self, msg):
        token = None
        try:
            data = json.loads(msg.data)
            token, color, index, action = (data[k] for k in ('token','color','segment','action'))
            geometry = segment_geometry(color,index)
            key = color,index
            now = time.monotonic()
            if (not self.allow_contact or not self.enable_motion or self.contact or self.camera_hold
                    or self.reobservation or self.costmap_refresh_futures or now < self.costmap_refresh_until
                    or now-self.guard_seen > .3 or (self.nav_command_wall and now-self.nav_command_wall < .3)
                    or any(self.last_command)):
                raise ValueError('contact_not_ready')
            failures = self.input_failures()
            if failures:
                raise ValueError(','.join(failures))
            age = self.get_clock().now().nanoseconds*1e-9 - data['stamp']
            if not self.pipeline_ok or not 0 <= age <= .5:
                raise ValueError('pipeline_or_request_invalid')
            if not isinstance(token,str) or not 1 <= len(token) <= 64 or token in self.used_tokens:
                raise ValueError('invalid_contact_token')
            if (type(data.get('track_id')) is not int or self.next_segment[color] != index
                    or data.get('short_test') is not False):
                raise ValueError('invalid_segment_or_identity')
            if any(self.next_segment[c] <= len(ROUTES[c]) for c in ORDER[:ORDER.index(color)]):
                raise ValueError('unexpected_color_order')
            if action not in ('advance','withdraw','recover'):
                raise ValueError('unknown_contact_action')
            if action == 'advance' and (color in self.protected or key in self.reached_segments):
                raise ValueError('completed_segment_protected')
            if action == 'withdraw' and (key != self.last_advance or key not in self.reached_segments):
                raise ValueError('withdraw_without_terminal')
            if action == 'recover':
                if self.recovery_key != key or key in self.recovery_used or key not in self.history:
                    raise ValueError('recovery_not_authorized')
                self.recovery_used.add(key)
            self.used_tokens.add(token)
            self.contact = dict(token=token,color=color,index=index,geometry=geometry,
                                identity=data['track_id'],reverse=action!='advance',action=action,
                                started=now,origin=None)
        except (KeyError, TypeError, ValueError) as exc:
            self.send_contact_result(token,False,str(exc))

    def get_fix(self, req, status, map_odom, pose, now):
        color = req['color']
        source = TimeMsg(**status['stamp'])
        stamp = timestamp(source)
        age = self.get_clock().now().nanoseconds*1e-9-stamp
        if not 0 <= age <= MAX_OBSERVATION_AGE:
            raise ValueError(f'camera_age_s={age:.3f}')
        candidates = [d for d in status['detections'] if d['color'] == color]
        if not candidates:
            raise ValueError('selected_cube_missing')
        if len(candidates) != 1:
            raise ValueError(f'selected_candidates={len(candidates)}')
        item = candidates[0]
        if item.get('track_id') is None:
            raise ValueError('selected_identity_unobservable')
        if item.get('track_id') != req['identity']:
            raise ValueError('selected_track_changed')
        if not item.get('valid') or not item.get('confirmed'):
            raise ValueError('selected_cube_unconfirmed')
        track = self.tracker.tracks.get(color)
        if not track or track['source_time'] != stamp:
            self.track_camera_frame(status,source)
            track = self.tracker.tracks.get(color)
        tf = self.odom_transform_at(source)
        if (not tf or not self.tracker.fresh(color,now) or track['source_time'] != stamp
                or track['track_id'] != req['identity']
                or (item['partial_view'] and not item.get('contact_edge'))):
            raise ValueError('track_or_tf_unconfirmed')
        raw = item['raw_xy']
        overlap = {method:transform_xy(*xy,tf) for method,xy in item.get('overlap',{}).items()
                   if math.dist(xy,raw) <= .025}
        xy = transform_xy(*raw,tf)
        base = (tf.transform.translation.x,tf.transform.translation.y)
        u = max(track['uncertainty'], item['position_uncertainty_m']+.06)
        cube = transform_xy(*xy,map_odom)
        # Charge for payload motion since exposure at the highest permitted
        # speed in this phase. The envelope is evaluated at the live base pose.
        speed_bound = .16 if self.locked or self.last_command[0] > .10 else .10
        u += speed_bound*age
        along,gap,yaw = check_envelope(req['geometry'],pose,cube,u,age,item['confidence'])
        fix = Fix(stamp,xy,base,raw[0],item['contact_measurement'],
                  item['position_uncertainty_m'],item.get('face_x_m'),overlap)
        return fix, cube, u, along, gap, yaw

    def scan_at(self, fix):
        msg = min(self.scans,key=lambda m:abs(timestamp(m.header.stamp)-fix.stamp),default=None)
        if msg is None or abs(timestamp(msg.header.stamp)-fix.stamp) > .12 or msg.header.frame_id != 'lidar_link':
            raise ValueError('scan_missing_at_exposure')
        transform = self.tf_buffer.lookup_transform('odom','lidar_link',Time.from_msg(msg.header.stamp))
        t = transform.transform
        p = t.translation.x,t.translation.y,yaw_of(t.rotation)
        points,normals = wall_samples(msg)
        return Scan(timestamp(msg.header.stamp),p,points,normals)

    def check_engagement(self, fix, unit):
        # A center can establish proximity; only displacement of the same
        # measured cube AND independently measured chassis motion locks a push.
        face = fix.face
        if face is None:
            # At any cube yaw the forward half-extent is at least 9 cm.
            # Without a resolved face use this only as an upper gap bound.
            face = fix.gap-.09
        if self.engagement and not self.locked:
            anchor,_ = self.engagement
            if math.dist(fix.base,anchor.base) > .145 or fix.stamp-anchor.stamp > 3.5:
                raise ValueError('bounded_engagement_without_verified_contact')
        if self.engagement is None and fix.gap <= FRONT+math.sqrt(2)*.09+.015:
            self.engagement = (fix,self.scan_at(fix))
            self.phase_change('checking blade contact')
        if face-FRONT > .018:
            if self.locked:
                raise ValueError(f'physical_contact_lost face_x_m={face:.4f}')
            return
        if self.engagement is None:
            return
        anchor, scan0 = self.engagement
        moved, travel = displacement(anchor,fix,unit,False,self.locked)
        if travel > .145:
            raise ValueError(f'contact_not_verified travel_m={travel:.3f} payload_m={moved:.3f}')
        anchor_face = anchor.face if anchor.face is not None else anchor.gap-.09
        if anchor_face-FRONT > .018:
            self.engagement = fix,self.scan_at(fix)
            return
        if moved < max(.045,anchor.uncertainty+fix.uncertainty+.005) or travel < .055:
            if fix.stamp-anchor.stamp > 3.5:
                raise ValueError('physical_contact_evidence_expired')
            return
        scan = self.scan_at(fix)
        delta, _ = wall_motion(scan0,scan)
        # Reconcile scan and image exposure epochs via short odometry offsets.
        world_delta = (rot(scan0.pose[2]) @ delta + np.array(fix.base)-scan.pose[:2]
                       - (np.array(anchor.base)-scan0.pose[:2]))
        wall_travel = float(world_delta @ unit)
        if wall_travel < .045 or abs(wall_travel-moved) > .035:
            raise ValueError(f'contact_co_motion_failed wall_m={wall_travel:.4f} cube_m={moved:.4f}')
        self.engagement = fix,scan
        self.locked = True
        self.moved_colors.add(self.contact['color'])
        self.phase_change('verified blade contact; controlled push')

    def command_checked(self, req, map_odom, pose, cube, u, gap, speed, turn, look, now):
        grid = self.grid(map_odom,selected=req['color'])
        check_speed = max((speed,self.last_command[0]),key=abs)
        check_turn = max((turn,self.last_command[1]),key=abs)
        clear, _, reason = swept_clearance(grid,self.scan,pose,check_speed,check_turn)
        if not clear:
            raise ValueError(reason)
        unit = req['geometry'][1]
        robot_end = tuple(pose[i]+math.copysign(look,speed)*unit[i] for i in range(2))
        cube_end = tuple(cube[i]+(look if speed>0 else 0)*unit[i] for i in range(2))
        if not path_clear(grid,[pose[:2],robot_end]):
            raise ValueError(f'robot_corridor_obstructed end={robot_end}')
        if not path_clear(grid,[cube,cube_end]):
            raise ValueError(f'payload_map_obstructed end={cube_end}')
        if not payload_scan_clear(self.scan,pose,cube,cube_end,math.sqrt(2)*.09+u+SAFETY_MARGIN_M):
            raise ValueError('payload_scan_obstructed')
        if camera_candidate_blocks(self.camera_status,gap+u+look,self.tracker.tracks,now):
            raise ValueError('unranged_obstacle_in_corridor')
        cmd = Twist()
        cmd.linear.x,cmd.angular.z = rate_limit_command(self.last_command,(speed,turn),now-self.last_tick)
        self.last_command,self.last_tick = (cmd.linear.x,cmd.angular.z),now
        self.cmd_pub.publish(cmd)

    def recover(self, req, key, map_odom, pose, base, unit, now):
        # Withdrawing straight opens the blade gap. Never create a valid track
        # from the projected prior. Keep its uncertainty growing throughout.
        anchor = self.history[key]
        sim = self.get_clock().now().nanoseconds*1e-9
        age = sim-anchor.stamp
        status = self.camera_status
        items = [d for d in status['detections'] if d['color']==key[0]]
        track = self.tracker.tracks[key[0]]
        if (len(items)!=1 or items[0].get('track_id') != req['identity']
                or track['track_id'] != req['identity'] or track['inconsistent']
                or not 0 <= age <= .95 or sim-timestamp(TimeMsg(**status['stamp'])) > .25):
            raise ValueError(f'recovery_identity_or_age age_s={age:.3f}')
        if req['origin'] is None:
            # First wait for the stop to reach the chassis; authorize once.
            if age > .32 or math.dist(base,anchor.base) > .035:
                raise ValueError('recovery_anchor_expired')
            if abs(self.odom.twist.twist.linear.x) > .012 or abs(self.odom.twist.twist.angular.z) > .035:
                self.stop('settling_for_withdrawal')
                return
            req['origin'] = base
        travel,drift = project(base,req['origin'],unit)
        if abs(drift) > .012 or travel > .008 or -travel > .060:
            raise ValueError(f'recovery_displacement travel_m={travel:.4f} drift_m={drift:.4f}')
        if items[0].get('valid') and items[0].get('confirmed'):
            fix,*_ = self.get_fix(req,status,map_odom,pose,now)
            displacement(anchor,fix,unit,True,False)
            self.history[key] = fix
            self.finish_contact(True,'view_restored')
            return
        if items[0].get('reason') != 'contact_or_outline_clipped':
            raise ValueError('recovery_missing_clipped_selected_outline')
        if -travel >= .045:
            self.finish_contact(True,'recovery_limit')
            return
        coarse = items[0].get('retreat_measurement')
        # An unresolved outline never refreshes the last metric exposure.
        # If its real age/uncertainty budget expires, finish at zero velocity.
        cube_odom = anchor.cube
        measurement_age = age
        u = anchor.uncertainty+.06+.16*age
        score = self.last_score
        if coarse:
            source = TimeMsg(**status['stamp'])
            tf = self.odom_transform_at(source)
            if tf is None:
                raise ValueError('recovery_tf_missing')
            cube_odom = transform_xy(*coarse['retreat_xy'],tf)
            if math.dist(cube_odom,anchor.cube) > .035:
                raise ValueError('recovery_measurement_discontinuity')
            measurement_age = sim-timestamp(source)
            u = coarse['uncertainty_m']+.06+.16*measurement_age
            score = coarse['iou']
        if measurement_age > MAX_OBSERVATION_AGE or u > .13:
            self.finish_contact(True,'recovery_limit')
            return
        cube = transform_xy(*cube_odom,map_odom)
        _,gap,_ = check_envelope(req['geometry'],pose,cube,u,measurement_age,score)
        self.command_checked(req,map_odom,pose,cube,u,gap,-.09,0.,
                             .045+travel+stopping_distance(.09,1.),now)

    def contact_tick(self,map_odom,pose,now):
        req = self.contact
        key = req['color'],req['index']
        try:
            if not self.pipeline_ok or now-self.guard_seen > .3 or now-req['started'] > 4:
                raise ValueError('guard_or_pulse_timeout')
            if self.nav_command_wall and now-self.nav_command_wall < .3:
                raise ValueError('conflicting_motion_request')
            cov = self.amcl_pose.pose.covariance
            if max(cov[0],cov[7]) > .08**2 or cov[35] > .12**2:
                raise ValueError('contact_localization_uncertain')
            base = inverse_transform_xy(*pose[:2],map_odom)
            origin,route_unit,length = req['geometry']
            angle = math.atan2(route_unit[1],route_unit[0])-yaw_of(map_odom.transform.rotation)
            unit = req.setdefault('unit',(math.cos(angle),math.sin(angle)))
            if req['action']=='recover':
                self.engagement,self.locked = None,False
                self.phase_change('bounded straight recovery withdrawal')
                self.recover(req,key,map_odom,pose,base,unit,now)
                return
            fix,cube,u,along,gap,yaw = self.get_fix(req,self.camera_status,map_odom,pose,now)
            if key not in self.segment_tracks and abs(along) > .12:
                raise ValueError('selected_cube_not_at_segment_start')
            if self.segment_tracks.get(key,req['identity']) != req['identity']:
                raise ValueError('selected_track_changed')
            previous = self.history.get(key)
            if previous:
                if fix.stamp < previous.stamp:
                    raise ValueError('observation_time_reversed')
                # Across a recovery retreat the previous accepted image can
                # precede the reverse. Validate that interval as a withdrawal.
                retreat = key in self.recovery_used and self.recovery_key == key and project(fix.base,previous.base,unit)[0]<-.015
                displacement(previous,fix,unit,req['reverse'] or retreat,self.locked)
            if req['origin'] is None:
                req.update(origin=base,first_fix=fix,started_locked=self.locked)
            displacement(req['first_fix'],fix,unit,req['reverse'],req['started_locked'])
            travel, drift = project(base,req['origin'],unit)
            signed = -travel if req['reverse'] else travel
            if abs(drift) > .025 or signed < -.015:
                raise ValueError(f'chassis_displacement travel_m={travel:.4f} drift_m={drift:.4f}')
            if req['reverse']:
                self.phase_change('verified withdrawal')
                self.engagement,self.locked = None,False
                if gap >= .87 and path_clear(self.grid(map_odom),[pose[:2]]):
                    self.history[key] = fix
                    self.finish_contact(True,'withdrawn')
                    return
            else:
                if not self.locked and self.engagement is None:
                    self.phase_change('close approach' if gap < .62 else 'ranged approach')
                self.check_engagement(fix,unit)
                near_end = along >= length-.012
                if near_end and self.locked:
                    self.history[key] = fix
                    if key[1] < len(ROUTES[key[0]]):
                        _, offset = project(cube,origin,route_unit)
                        if abs(offset) > .045:
                            raise ValueError(f'waypoint_cross_track_m={offset:.3f}')
                        self.finish_contact(True,'waypoint')
                        return
                    measured_u = u+2*math.sqrt(max(cov[0],cov[7]))
                    if not contained(key[0],cube,measured_u):
                        raise ValueError(f'target_containment_unconfirmed cube={cube} uncertainty_m={measured_u:.3f}')
                    self.protected.add(key[0])
                    self.delivery_status[key[0]] = 'contained'
                    self.finish_contact(True,'contained')
                    return
                if near_end:
                    raise ValueError('terminal_without_verified_contact')
            self.history[key] = fix
            self.recovery_key = None
            self.last_score = next(d['confidence'] for d in self.camera_status['detections'] if d['color']==key[0])
            if signed >= PULSE:
                self.finish_contact(True,'pulse_complete')
                return
            if req['reverse']:
                speed,turn = -.10, math.remainder(math.atan2(route_unit[1],route_unit[0])-pose[2],math.tau)
                remaining = max(.01,.87-gap) if gap < .87 else PULSE
            else:
                remaining = max(.01,length-along)
                speed = .16 if self.locked else (.05 if gap < .48 else .10)
                if remaining < .16:
                    speed = min(speed,max(.035,.8*remaining))
                _,cross = project(cube,origin,route_unit)
                heading_error = math.remainder(math.atan2(route_unit[1],route_unit[0])-pose[2], math.tau)
                turn = heading_error+max(-.15,min(.15,yaw-heading_error-(cross if self.locked else 0.)))
            look = min(PULSE-signed,remaining)+stopping_distance(max(abs(speed),abs(self.last_command[0])),1.)
            self.command_checked(req,map_odom,pose,cube,u,gap,speed,max(-.12,min(.12,turn)),look,now)
            self.segment_tracks[key] = req['identity']
            if not req['reverse']:
                self.last_advance = key
            self.reason = self.phase
        except Exception as exc:
            why = str(exc)
            if why.startswith(('unexpected_displacement','chassis_displacement','wall_motion_inconsistent')):
                self.safety_halt_latched = True
            if why=='selected_cube_unconfirmed' and self.last_advance==key and key in self.history:
                self.recovery_key = key
            item = [d for d in self.camera_status.get('detections',[]) if d['color']==key[0]]
            self.get_logger().warn(f'{key} {req["action"]} stopped: {why}; pose={pose} selected={item}')
            self.finish_contact(False,why)


if __name__ == '__main__':
    from rclpy.executors import ExternalShutdownException
    rclpy.init()
    node = Supervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop('shutdown')
        node.destroy_node()
        rclpy.try_shutdown()
