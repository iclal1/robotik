"""Fresh single-image pose from three visible top-face edges of a cropped cube."""
import itertools
import math

import cv2
import numpy as np

from cube_geometry import CUBE_RADIUS_M, CUBE_SIZE_M, ROBOT_RADIUS_M, SAFETY_MARGIN_M
from cube_vision import RANGES

# Vary both ends of each of the three measured lines independently. Keep the
# resulting center spread in the reported uncertainty, before tracker margins.
PIXEL_ERRORS = np.array([(0,)*6, *itertools.product((-1.0, 1.0), repeat=6)])
BOX_EDGES = ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4),
             (0, 4), (1, 5), (2, 6), (3, 7))


def measured_edges(image, candidate):
    """Fit the rear top edge and both receding flanks to actual mask pixels."""
    height, width = image.shape[:2]
    x, y, w, h = candidate['bbox']
    if x > 1 or x+w < width-1 or y < 4 or y+h < height-1:
        return None
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    low, high = RANGES[candidate['color']]
    mask = cv2.inRange(hsv, low, high)
    if candidate['color'] == 'red':
        mask |= cv2.inRange(hsv, (170, 90, 45), (179, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    matches = [c for c in contours if cv2.boundingRect(c) == (x, y, w, h)
               and abs(cv2.contourArea(c)-candidate['area_px']) < 1]
    if len(matches) != 1:
        return None
    component = np.zeros_like(mask)
    cv2.drawContours(component, matches, -1, 255, cv2.FILLED)
    component &= mask
    # Ignore the image borders themselves. A featureless full-width band
    # cannot supply these two interior corners and three independently fit lines.
    pixels = component[:, 3:width-3]
    if not np.all(np.any(pixels, axis=0)):
        return None
    u = np.arange(3, width-3)
    v = np.argmax(pixels, axis=0)
    points = np.column_stack((u, v)).astype(np.float32)
    knots = cv2.approxPolyDP(points, 1.5, False).reshape(-1, 2)
    if len(knots) != 4 or np.any(np.diff(knots[:, 0]) < [20, 70, 20]):
        return None
    endpoints = []
    slopes = []
    errors = []
    for start, end in zip(knots[:-1, 0], knots[1:, 0]):
        keep = (u >= start+3) & (u <= end-3)
        col, row = u[keep], v[keep]
        slope, intercept = np.polyfit(col, row, 1)
        residual = np.max(np.abs(row-(slope*col+intercept)))
        if residual > 1.5:
            return None
        cols = np.array([col[0], col[-1]])
        endpoints.extend(zip(cols, slope*cols+intercept))
        errors.extend([max(1., residual+.5)]*2)
        slopes.append(slope)
    if not (slopes[0] < slopes[1] < slopes[2]):
        return None
    return np.array(endpoints), np.array(errors), knots[1:3], component


def visible_overlap(rect, mask, calibration, rotation, translation):
    """Project all twelve physical edges, clipping to the camera near plane."""
    vertices = np.vstack([np.column_stack((rect, np.full(4, z))) for z in (0., CUBE_SIZE_M)])
    optical = (vertices - translation) @ rotation
    near = 0.05  # Actual Fortress camera near clip, as in estimate_clipped_top.
    visible = list(optical[optical[:, 2] >= near])
    for i, j in BOX_EDGES:
        a, b = optical[i], optical[j]
        if (a[2] < near) != (b[2] < near):
            visible.append(a + (b-a)*((near-a[2])/(b[2]-a[2])))
    if len(visible) < 3:
        return 0.0
    homogeneous = np.asarray(visible) @ calibration['k'].T
    xy = homogeneous[:, :2] / homogeneous[:, 2:]
    hull = cv2.convexHull(np.rint(xy).astype(np.int32))
    projected = np.zeros_like(mask)
    cv2.fillConvexPoly(projected, hull, 255)
    return cv2.countNonZero(mask & projected) / max(1, cv2.countNonZero(mask | projected))


def fit_cropped_top(image, candidate, calibration, rotation, translation):
    """Range a visible square top by its metric rear edge and vanishing point.

    The two receding edges are parallel in 3-D. Their image intersection fixes
    the horizontal depth direction; the perpendicular rear edge is 18 cm long.
    Neither a previous pose nor an assumed blade/cube gap enters this solve.
    """
    if np.any(np.abs(calibration['d']) > 1e-12):
        return None, 'nonrectified_camera'
    evidence = measured_edges(image, candidate)
    if evidence is None:
        return None, 'three_top_edges_not_resolved'
    endpoints, errors, corners, mask = evidence
    pixels = np.ones((len(PIXEL_ERRORS), 6, 3))
    pixels[:, :, :2] = endpoints
    pixels[:, :, 1] += PIXEL_ERRORS * errors
    lines = np.cross(pixels[:, ::2], pixels[:, 1::2])
    left, rear, right = lines[:, 0], lines[:, 1], lines[:, 2]
    junctions = np.stack((np.cross(left, rear), np.cross(rear, right),
                          np.cross(left, right)), axis=1)
    if np.any(np.abs(junctions[:, :, 2]) < 1e-6):
        return None, 'edge_intersection_unobservable'
    junctions = junctions / junctions[:, :, 2:]
    if np.any(np.linalg.norm(junctions[0, :2, :2]-corners, axis=1) > 6):
        return None, 'rear_corners_not_supported'
    rays = junctions @ np.linalg.inv(calibration['k']).T @ rotation.T
    a, b, vanishing = rays[:, 0], rays[:, 1], rays[:, 2]
    planar_norm = np.linalg.norm(vanishing[:, :2], axis=1)
    if np.any(planar_norm < 1e-6) or np.any(vanishing[:, 0] <= 0):
        return None, 'top_face_direction_ambiguous'
    if abs(vanishing[0, 2])/planar_norm[0] > 0.012:
        return None, 'top_edges_not_horizontal_in_3d'
    depth_axis = vanishing[:, :2] / planar_norm[:, None]
    edge = CUBE_SIZE_M*np.column_stack((depth_axis[:, 1], -depth_axis[:, 0]))
    # b_depth*b - a_depth*a = known horizontal rear-edge vector.
    matrix = np.stack((-a[:, :2], b[:, :2]), axis=2)
    if np.any(np.abs(np.linalg.det(matrix)) < 1e-4):
        return None, 'metric_edge_unobservable'
    depths = np.linalg.solve(matrix, edge[:, :, None])[:, :, 0]
    if np.any(depths < 0.05):
        return None, 'rear_corners_clipped'
    a3 = translation + depths[:, :1]*a
    b3 = translation + depths[:, 1:]*b
    if max(abs(a3[0, 2]-CUBE_SIZE_M), abs(b3[0, 2]-CUBE_SIZE_M)) > 0.004:
        return None, 'cube_height_mismatch'
    centers = (a3[:, :2] + b3[:, :2] - CUBE_SIZE_M*depth_axis)/2
    center = centers[0]
    if not np.all(np.isfinite(centers)) or not (0.27 < center[0] < 0.64 and abs(center[1]) < 0.18):
        return None, 'outside_contact_view'
    spread = float(np.max(np.linalg.norm(centers-center, axis=1)))
    if spread > 0.018:
        return None, 'ambiguous_metric_center'
    rect = np.array([a3[0, :2], b3[0, :2], b3[0, :2]-CUBE_SIZE_M*depth_axis[0],
                     a3[0, :2]-CUBE_SIZE_M*depth_axis[0]])
    score = visible_overlap(rect, mask, calibration, rotation, translation)
    if score < 0.92:
        return None, 'cuboid_reprojection_mismatch'
    uncertainty = 0.025 + spread
    distance = float(np.linalg.norm(center))
    surface = distance-CUBE_RADIUS_M
    return dict(valid=True, contact_edge=True, geometry_confidence=score,
                contact_measurement='three_top_edges', center_position_base_m=center.tolist(),
                center_range_m=distance, bearing_base_rad=math.atan2(center[1], center[0]),
                position_uncertainty_m=uncertainty, surface_range_m=surface,
                surface_range_bounds_m=[surface-uncertainty, distance+uncertainty],
                clearance_lower_bound_m=max(0., surface-uncertainty-ROBOT_RADIUS_M-SAFETY_MARGIN_M)), None
