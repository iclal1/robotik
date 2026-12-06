#!/usr/bin/env python3
"""Guarded contact with exposure-time displacement and bounded recovery."""
import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.time import Time

from autonomous_core import path_clear
from contact_control import MAX_OBSERVATION_AGE, PULSE, check_envelope, contained, project
from contact_motion_v3 import Scan, displacement, rot, wall_motion, wall_samples
from motion_safety import stopping_distance
from nav2_safety_supervisor import TimeMsg, inverse_transform_xy, transform_xy, yaw_of
from nav2_safety_supervisor_v3 import Supervisor as SupervisorV3, timestamp
from push_routes import CONTACT, FRONT
from push_routes_guarded_v4 import ROUTES, segment_geometry


class MethodTransition(ValueError):
    def __init__(self, reason, anchor):
        super().__init__(reason)
        self.anchor = anchor


def checked_motion(anchor, fix, unit, reverse, engaged):
    travel, drift = project(fix.base, anchor.base, unit)
    if abs(drift) > .025 or (-travel if reverse else travel) < -.015:
        raise ValueError(f'chassis_displacement travel_m={travel:.4f} drift_m={drift:.4f}')
    try:
        return displacement(anchor, fix, unit, reverse, engaged)
    except ValueError as exc:
        if str(exc).startswith('measurement_transition'):
            raise MethodTransition(str(exc), anchor) from exc
        raise


class Supervisor(SupervisorV3):
    def __init__(self):
        super().__init__()
        self.loss_stamp = None
        self.stationary_fix = None
        self.probe_start = None

    def on_contact(self, msg):
        # V4 retains the V3 segment counts, one-use tokens and order checks.
        previous = self.contact
        super().on_contact(msg)
        if previous is None and self.contact:
            req = self.contact
            req['geometry'] = segment_geometry(req['color'], req['index'])

    def scan_at(self, fix):
        # The nearest scan can arrive ahead of its bracketing odometry. Try
        # every scan in the exposure window, always at its own exact stamp.
        for msg in sorted(self.scans, key=lambda m: abs(timestamp(m.header.stamp)-fix.stamp)):
            stamp = Time.from_msg(msg.header.stamp)
            if (abs(timestamp(msg.header.stamp)-fix.stamp) > .12 or msg.header.frame_id != 'lidar_link'
                    or not self.tf_buffer.can_transform('odom', 'lidar_link', stamp)):
                continue
            tf = self.tf_buffer.lookup_transform('odom', 'lidar_link', stamp).transform
            points, normals = wall_samples(msg)
            return Scan(timestamp(msg.header.stamp),
                        (tf.translation.x, tf.translation.y, yaw_of(tf.rotation)), points, normals)
        raise ValueError(f'scan_missing_at_exposure camera_s={fix.stamp:.3f}')

    def finish_contact(self, ok, reason):
        if not ok or reason in ('view_restored', 'recovery_limit', 'withdrawn'):
            self.engagement = self.probe_start = None
            self.locked = False
        if reason in ('selected_cube_unconfirmed', 'selected_cube_missing', 'track_or_tf_unconfirmed',
                      'selected_identity_unobservable', 'view_restored', 'recovery_limit'):
            self.loss_stamp = self.get_clock().now().nanoseconds * 1e-9
            self.stationary_fix = None
        super().finish_contact(ok, reason)

    def settled(self):
        velocity = self.odom.twist.twist
        return abs(velocity.linear.x) <= .012 and abs(velocity.angular.z) <= .035

    def stationary_after_loss(self, fix):
        if self.loss_stamp is None:
            return True
        if fix.stamp <= self.loss_stamp or not self.settled():
            self.stationary_fix = None
        elif self.stationary_fix is None:
            self.stationary_fix = fix
        else:
            first = self.stationary_fix
            dt = fix.stamp-first.stamp
            if 0 < dt <= MAX_OBSERVATION_AGE:
                if math.dist(first.base,fix.base) > .012*dt or math.dist(first.cube,fix.cube) > .010:
                    raise ValueError('stationary_reacquisition_inconsistent')
                self.loss_stamp = self.stationary_fix = None
                return True
            if dt > MAX_OBSERVATION_AGE:
                self.stationary_fix = fix
        self.stop('waiting_for_stationary_exposures')
        return False

    def check_engagement(self, fix, unit):
        face = fix.face if fix.face is not None else fix.gap-.09
        close = face <= FRONT+.018
        if self.probe_start is None:
            if fix.gap > FRONT+math.sqrt(2)*.09+.015:
                return
            self.probe_start = fix
            self.phase_change('measuring blade engagement')

        if not self.locked:
            probe_travel = math.dist(fix.base,self.probe_start.base)
            if probe_travel > .145 or fix.stamp-self.probe_start.stamp > 3.5:
                raise ValueError(f'contact_probe_exhausted travel_m={probe_travel:.4f} face_m={face:.4f}')
        if not close:
            if self.locked:
                raise ValueError(f'physical_contact_lost face_m={face:.4f}')
            return
        if self.engagement is None:
            self.engagement = fix,self.scan_at(fix)
            return
        anchor, reference = self.engagement
        moved, travel = checked_motion(anchor,fix,unit,False,self.locked)
        if travel > .145 or fix.stamp-anchor.stamp > 3.5:
            raise ValueError(f'co_motion_unverified chassis_m={travel:.4f} cube_m={moved:.4f}')
        # A method switch by itself cannot establish physical contact. Use
        # same-image overlap or begin a new measured baseline within the
        # original probe budget. A verified push must re-prove engagement.
        comparable = (fix.method == anchor.method or fix.method in anchor.overlap
                      or anchor.method in fix.overlap)
        if not comparable:
            if self.locked:
                self.probe_start = fix
                self.locked = False
            self.engagement = fix,self.scan_at(fix)
            return
        if moved <= anchor.uncertainty+fix.uncertainty+.005 or travel < .055:
            return
        scan = self.scan_at(fix)
        scan_delta, _ = wall_motion(reference,scan)
        # LiDAR is above the payload. It independently observes chassis
        # displacement against walls. Correct the short scan/image offset.
        delta = (rot(reference.pose[2]) @ scan_delta + np.array(fix.base)-scan.pose[:2]
                 - (np.array(anchor.base)-reference.pose[:2]))
        wall_along, wall_cross = project(delta,(0.,0.),unit)
        if wall_along < .045 or abs(wall_along-moved) > .035 or abs(wall_cross) > .025:
            raise ValueError(f'co_motion_failed wall_m={wall_along:.4f},{wall_cross:.4f} cube_m={moved:.4f}')
        self.engagement = fix,scan
        self.locked = True
        self.moved_colors.add(self.contact['color'])
        self.phase_change('verified blade contact; controlled push')

    def recover(self, req, key, map_odom, pose, base, unit, now):
        """One straight separating pulse. Every motion tick needs a bounded envelope."""
        anchor = self.history[key]
        status = self.camera_status
        source = TimeMsg(**status['stamp'])
        sim = self.get_clock().now().nanoseconds * 1e-9
        age, image_age = sim-anchor.stamp, sim-timestamp(source)
        items = [d for d in status['detections'] if d['color'] == key[0]]
        track = self.tracker.tracks[key[0]]
        if (len(items) != 1 or items[0].get('track_id') != req['identity']
                or track['track_id'] != req['identity'] or track['inconsistent']
                or not 0 <= age <= .95 or not 0 <= image_age <= MAX_OBSERVATION_AGE):
            raise ValueError(f'recovery_identity_or_age anchor_s={age:.3f} exposure_s={image_age:.3f}')
        item = items[0]
        if req['origin'] is None:
            if math.dist(base,anchor.base) > .035:
                raise ValueError('recovery_anchor_displacement')
            if not self.settled():
                self.stop('settling_for_withdrawal')
                return
            req['origin'] = base
        travel, drift = project(base,req['origin'],unit)
        if abs(drift) > .012 or travel > .008 or -travel > .060:
            raise ValueError(f'recovery_displacement travel_m={travel:.4f} drift_m={drift:.4f}')
        if item.get('valid') and item.get('confirmed'):
            fix, *_ = self.get_fix(req,status,map_odom,pose,now)
            checked_motion(anchor,fix,unit,True,False)
            self.history[key] = fix
            self.finish_contact(True,'view_restored')
            return
        if (item.get('reason') != 'contact_or_outline_clipped'
                or 'disagree' in item.get('contact_detail','')):
            raise ValueError('recovery_selected_geometry_unusable')
        if -travel >= .045:
            self.finish_contact(True,'recovery_limit')
            return
        coarse = item.get('retreat_measurement')
        xy, u, score = anchor.cube, anchor.uncertainty+.06+.16*age, self.last_score
        measurement_age = age
        if coarse:
            tf = self.odom_transform_at(source)
            if tf is None:
                raise ValueError('recovery_exposure_tf_missing')
            xy = transform_xy(*coarse['retreat_xy'],tf)
            if math.dist(xy,anchor.cube) > .035:
                raise ValueError('recovery_measurement_discontinuity')
            measurement_age = image_age
            u, score = coarse['uncertainty_m']+.06+.16*image_age, coarse['iou']
        if measurement_age > MAX_OBSERVATION_AGE or u > .13:
            self.get_logger().info(f'recovery stopped at limit age_s={measurement_age:.3f} u_m={u:.4f}')
            self.finish_contact(True,'recovery_limit')
            return
        cube = transform_xy(*xy,map_odom)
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
            transition = req.get('transition')
            if transition is not None:
                anchor, deadline, reason = transition
                if self.get_clock().now().nanoseconds*1e-9 > deadline:
                    raise ValueError('unresolved_' + reason)
                if not (fix.method == anchor.method or anchor.method in fix.overlap
                        or fix.method in anchor.overlap):
                    self.stop('waiting_for_comparable_geometry')
                    return
            if not self.stationary_after_loss(fix):
                return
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
                checked_motion(previous,fix,unit,req['reverse'] or retreat,self.locked)
            if req['origin'] is None:
                req.update(origin=base,first_fix=fix,started_locked=self.locked)
            checked_motion(req['first_fix'],fix,unit,req['reverse'],req['started_locked'])
            travel, drift = project(base,req['origin'],unit)
            signed = -travel if req['reverse'] else travel
            if abs(drift) > .025 or signed < -.015:
                raise ValueError(f'chassis_displacement travel_m={travel:.4f} drift_m={drift:.4f}')
            if req['reverse']:
                self.phase_change('verified withdrawal')
                self.engagement = self.probe_start = None
                self.locked = False
                withdrawal_gap = .87 if key[1] == len(ROUTES[key[0]]) else .75
                if gap >= withdrawal_gap and path_clear(self.grid(map_odom),[pose[:2]]):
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
            req.pop('transition', None)
            self.history[key] = fix
            self.recovery_key = None
            self.last_score = next(d['confidence'] for d in self.camera_status['detections'] if d['color']==key[0])
            if signed >= PULSE:
                self.finish_contact(True,'pulse_complete')
                return
            if req['reverse']:
                speed,turn = -.10, math.remainder(math.atan2(route_unit[1],route_unit[0])-pose[2],math.tau)
                remaining = max(.01,withdrawal_gap-gap) if gap < withdrawal_gap else PULSE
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
        except MethodTransition as exc:
            # Keep the same token, original pulse and displacement baselines.
            # A rest observation can resolve a method switch, but can never
            # reset the distance traveled by the robot or the payload.
            if 'transition' not in req:
                sim = self.get_clock().now().nanoseconds*1e-9
                req['transition'] = (exc.anchor, sim+1., str(exc))
                self.loss_stamp = sim
                self.stationary_fix = None
                self.get_logger().warn(str(exc))
            self.stop('waiting_for_comparable_geometry')
        except Exception as exc:
            why = str(exc)
            if why.startswith(('unexpected_displacement','chassis_displacement','wall_motion_inconsistent')):
                self.safety_halt_latched = True
            if why=='selected_cube_unconfirmed' and self.last_advance==key and key in self.history:
                self.recovery_key = key
            item = [d for d in self.camera_status.get('detections',[]) if d['color']==key[0]]
            evidence = [{k: d.get(k) for k in (
                'track_id', 'bbox', 'contact_measurement', 'raw_xy', 'position_uncertainty_m',
                'reason', 'contact_detail')} for d in item]
            self.get_logger().warn(f'{key} {req["action"]} stopped: {why}; pose={pose} selected={evidence}')
            self.finish_contact(False,why)


if __name__ == '__main__':
    from rclpy.executors import ExternalShutdownException
    cv2.setNumThreads(1)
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
