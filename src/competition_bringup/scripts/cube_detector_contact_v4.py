#!/usr/bin/env python3
"""Image-time ranging and contact geometry for the guarded V4 task."""
import math
import time

import cv2
import numpy as np
from rclpy.time import Time

from cube_detector_contact_v3 import CubeDetector as DetectorV3
from cube_geometry import (calibration_from_info, estimate_clipped_top, estimate_cube,
                           rotation_from_quaternion, side_crop_bounds)
from cube_geometry_contact_v2 import fit_cropped_top
from cube_geometry_contact_v3 import bound_top
from cube_geometry_contact_v4 import fit_three_edges
from cube_vision import detect_cube_candidates


def contact_measurement(image, candidate, cal, rotation, origin):
    """Use current pixels only. Retain same-exposure method overlap for displacement."""
    args = image, candidate, cal, rotation, origin
    joint, detail = fit_three_edges(*args)
    # The four-edge fit also handles one-sided crops at oblique incidence.
    # Both square solves use the same pixels and are never averaged as if
    # statistically independent.
    coarse = None
    if joint is None:
        joint, four = bound_top(*args)
        if isinstance(four, dict):
            coarse = four
            four = 'four_edge_spread_m=%.4f' % coarse['spread_m']
        detail = f'{detail}, {four}'

    other = estimate_clipped_top(candidate, cal, rotation, origin)
    if other is not None:
        other['contact_measurement'] = 'silhouette_edge'
    else:
        other, legacy = fit_cropped_top(*args)
        if other is None:
            detail = f'{detail}, {legacy}'
    if joint is None:
        if other and coarse and math.dist(other['center_position_base_m'], coarse['retreat_xy']) > coarse['spread_m']+.018:
            return None, 'metric_methods_disagree_with_coarse_fit', None
        return other, detail if other is None else None, coarse
    if other is not None:
        separation = math.dist(joint['center_position_base_m'], other['center_position_base_m'])
        if separation > .025:
            return None, f'metric_methods_disagree delta_m={separation:.4f}', None
        joint['overlap'] = {other['contact_measurement']: other['center_position_base_m']}
    return joint, None, None


class CubeDetector(DetectorV3):
    def drain(self):
        if not self.pending:
            return
        received, image = self.pending[0]
        exact = self.buffer.can_transform('odom', 'base_footprint', Time.from_msg(image.header.stamp))
        if not exact and time.monotonic()-received < .20:
            return
        self.pending.popleft()
        self.process_image(image)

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
        elif abs(Time.from_msg(self.info.header.stamp).nanoseconds -
                 Time.from_msg(message.header.stamp).nanoseconds) > 500_000_000:
            error = 'camera_info_exposure_mismatch'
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
                    near, detail, coarse = contact_measurement(
                        pixels, candidate, calibration, rotation, translation)
                    if coarse is not None:
                        estimate['retreat_measurement'] = coarse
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
    cv2.setNumThreads(1)
    rclpy.init()
    node = CubeDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
