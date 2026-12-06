#!/usr/bin/env python3
"""Timestamped contact geometry with the V2 detector's identity and output contracts."""
import math
import time
from collections import deque

import cv2
import numpy as np
from rclpy.time import Time

from cube_detector_contact_v2 import CubeDetector as DetectorV2
from cube_geometry import (calibration_from_info, estimate_clipped_top, estimate_cube,
                           plane_intersection, rotation_from_quaternion, side_crop_bounds)
from cube_geometry_contact_v2 import fit_cropped_top
from cube_geometry_contact_v3 import bound_top
from cube_vision import RANGES, detect_cube_candidates
from push_routes import ROUTES, START


class CubeDetector(DetectorV2):
    def __init__(self):
        super().__init__()
        self.pending = deque(maxlen=3)
        self.create_timer(.015, self.drain)

    def on_image(self, message):
        self.pending.append((time.monotonic(), message))
        self.drain()

    def drain(self):
        if not self.pending:
            return
        received, image = self.pending[0]
        if (not self.buffer.can_transform('odom', 'base_footprint', Time.from_msg(image.header.stamp))
                and time.monotonic()-received < .10):
            return
        self.pending.popleft()
        self.process_image(image)

    def separate_target(self, image, candidate, cal, rotation, origin, stamp):
        """Apply the final verifier's saturation split only over measured target pixels."""
        color = candidate['color']
        x,y,w,h = candidate['bbox']
        hsv = cv2.cvtColor(image[y:y+h,x:x+w],cv2.COLOR_BGR2HSV)
        hue = cv2.inRange(hsv,*RANGES[color])
        if color == 'red':
            hue |= cv2.inRange(hsv,(170,90,45),(179,255,255))
        sat = hsv[...,1]
        values = sat[hue != 0]
        if values.size < 1000:
            return image,candidate
        cut,_ = cv2.threshold(values,0,255,cv2.THRESH_BINARY | cv2.THRESH_OTSU)
        low,high = values[values<=cut],values[values>cut]
        if min(len(low),len(high)) < 240 or np.median(high)-np.median(low) < 6:
            return image,candidate
        try:
            tf = self.buffer.lookup_transform('map','base_footprint',Time.from_msg(stamp)).transform
        except Exception:
            return image,candidate
        turn = rotation_from_quaternion(tf.rotation)
        if turn is None:
            return image,candidate
        # Check all extreme pixels of the proposed floor material. A connected
        # target does not supply the cube position or its association.
        rows,cols = np.nonzero((hue != 0) & (sat<=cut))
        hull = cv2.convexHull(np.int32(np.column_stack((cols+x,rows+y)))).reshape(-1,2)
        for col,row in hull:
            ground = plane_intersection(col,row,0.,cal,rotation,origin)
            if ground is None:
                return image,candidate
            arena = (turn @ ground)[:2]+[tf.translation.x+START[0],tf.translation.y+START[1]]
            if np.max(np.abs(arena-ROUTES[color][1])) > .36:
                return image,candidate
        isolated = np.zeros_like(image)
        isolated[y:y+h,x:x+w] = cv2.bitwise_and(image[y:y+h,x:x+w],image[y:y+h,x:x+w],
                                                 mask=np.uint8((hue!=0)&(sat>cut))*255)
        matches = detect_cube_candidates(isolated,cal['k'][0,0],cal['k'][0,2])
        return (isolated,matches[0]) if len(matches)==1 and matches[0]['color']==color else (image,candidate)

    def process_image(self, message):
        start = time.monotonic()
        self.last_image_received = start
        self.received_frames += 1
        if start - self.last_processed < 0.064:
            return
        self.last_processed = start
        self.processed_frames += 1
        self.last_stamp = message.header.stamp
        self.latest = []
        self.assigned_track_ids.clear()
        error = None
        calibration = calibration_from_info(self.info) if self.info is not None else None
        if calibration is None or self.info_received is None or start - self.info_received > 1.0:
            error = 'invalid_or_stale_camera_info'
        elif (message.width != calibration['width'] or
              message.height != calibration['height'] or
              message.header.frame_id != self.info.header.frame_id):
            error = 'camera_info_image_mismatch'
        elif message.encoding not in ('rgb8', 'bgr8') or message.step < message.width * 3:
            error = 'unsupported_image_format'
        elif len(message.data) < message.step * message.height:
            error = 'truncated_image'
        transform = None
        rotation = None
        translation = None
        if error is None:
            try:
                transform = self.buffer.lookup_transform(
                    'base_footprint', message.header.frame_id,
                    Time.from_msg(message.header.stamp))
                rotation = rotation_from_quaternion(transform.transform.rotation)
                translation = np.array([
                    transform.transform.translation.x,
                    transform.transform.translation.y,
                    transform.transform.translation.z], dtype=float)
                if rotation is None or not np.all(np.isfinite(translation)):
                    error = 'invalid_camera_transform'
            except Exception:
                error = 'camera_transform_unavailable_at_stamp'
        image = None
        preview = None
        if error is None:
            pixels = np.frombuffer(message.data, dtype=np.uint8)
            pixels = pixels.reshape((message.height, message.step))[:, :message.width * 3]
            image = pixels.reshape((message.height, message.width, 3))
            if message.encoding == 'rgb8':
                image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            preview = cv2.resize(image, (message.width // 2, message.height // 2),
                                 interpolation=cv2.INTER_AREA)
            candidates = detect_cube_candidates(
                image, calibration['k'][0, 0], calibration['k'][0, 2])
            odom_rotation = odom_translation = None
            try:
                odom_tf = self.buffer.lookup_transform(
                    'odom', 'base_footprint', Time.from_msg(message.header.stamp))
            except Exception:
                odom_tf = None
                error = 'odom_transform_unavailable_at_image_stamp'
            if odom_tf is not None:
                odom_rotation = rotation_from_quaternion(odom_tf.transform.rotation)
                odom_translation = np.array([
                    odom_tf.transform.translation.x,
                    odom_tf.transform.translation.y,
                    odom_tf.transform.translation.z])
            if odom_rotation is None or not np.isfinite(odom_translation).all():
                error = 'invalid_odom_at_image_stamp'
                candidates = []
            for candidate in candidates:
                pixels,candidate = self.separate_target(image,candidate,calibration,rotation,translation,message.header.stamp)
                estimate = estimate_cube(candidate, calibration, rotation, translation)
                if estimate.get('reason') == 'contact_or_outline_clipped':
                    near, detail = bound_top(pixels, candidate, calibration, rotation, translation)
                    if isinstance(detail,dict):
                        estimate['retreat_measurement'] = detail
                        detail = f"ambiguous_metric_center spread_m={detail['spread_m']:.4f}"
                    other = estimate_clipped_top(candidate, calibration, rotation, translation)
                    if other is not None:
                        other['contact_measurement'] = 'silhouette_edge'
                    else:
                        other, legacy = fit_cropped_top(pixels,candidate,calibration,rotation,translation)
                        if near is None and legacy:
                            detail += ' / ' + legacy
                    if near and other:
                        separation = math.dist(near['center_position_base_m'],other['center_position_base_m'])
                        if separation <= .025:
                            near['overlap'] = {other['contact_measurement']:other['center_position_base_m']}
                        else:
                            detail = f'metric_methods_disagree delta_m={separation:.4f}'
                            near = None
                    elif near is None:
                        near = other
                    if near is not None:
                        unique = sum(c['color'] == candidate['color'] for c in candidates) == 1
                        odom_stamp = (Time.from_msg(odom_tf.header.stamp).nanoseconds * 1e-9
                                      if odom_tf is not None else None)
                        detail = self.associate_contact(candidate, near, start, odom_rotation,
                                                        odom_translation, odom_stamp, unique)
                        if detail is None:
                            estimate = near
                    else:
                        self.recovery_samples.pop(candidate['color'], None)
                    if detail is not None:
                        estimate['contact_detail'] = detail
                if estimate.get('reason') == 'flat_target_or_bad_geometry':
                    continue
                estimate['distance_valid'] = estimate['valid']
                # An uncropped vertical silhouette can bound near-field range
                # even when a side crop is too irregular for a 3D center.
                if (estimate.get('reason') == 'contact_or_outline_clipped'
                        and 'tentative_center_range_bounds_m' not in estimate):
                    bounds = side_crop_bounds(candidate, calibration, rotation, translation)
                    if bounds is not None:
                        estimate['tentative_center_range_bounds_m'] = bounds
                # Keep the physical measurement separate from both display and
                # obstacle-track smoothing. Displacement uses this image epoch.
                if estimate['valid']:
                    estimate['raw_xy'] = list(estimate['center_position_base_m'])
                    estimate.setdefault('contact_measurement', 'ground_edge')
                item = self.update_track(
                    candidate, estimate, start, odom_rotation, odom_translation)
                if candidate.get('requires_track') and 'track_id' not in item:
                    continue
                # Confidence is a probability and must be <= 1.0. The
                # contact-edge estimator can round a score of ~1.0009 to
                # 1.001. Normalize ONLY this tiny numerical overshoot.
                # Values below threshold, non-finite values, and larger
                # invalid values remain unchanged for safety rejection.
                score = item.get('confidence')
                if isinstance(score, (int, float)) and 1.0 < score <= 1.0011:
                    item['confidence'] = 1.0
                self.latest.append(item)
        self.last_error = error
        self.publish_detections(message, preview, error)
        self.latency_ms = round((time.monotonic() - start) * 1000, 2)
        self.publish_status(error)


if __name__ == '__main__':
    from rclpy.executors import ExternalShutdownException
    import rclpy
    rclpy.init()
    node = CubeDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
