"""Bound a square top from measured edge pixels and calibrated gravity.

At unit vertical distance below the camera each measured edge constrains a
line in a horizontal plane. Both pairs of opposing edges have the known
18 cm separation. Intersect their allowed scales, including mounting error.
No previous position, blade constraint, or apparent bbox width enters the fit.
"""
import math

import cv2
import numpy as np

from cube_geometry import CUBE_RADIUS_M, CUBE_SIZE_M, ROBOT_RADIUS_M, SAFETY_MARGIN_M
from cube_geometry_contact_v2 import visible_overlap
from cube_vision import RANGES


def top_edges(image, candidate):
    x, y, w, h = candidate['bbox']
    if w < 80 or y < 3 or y+h < image.shape[0]-1:
        return None
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, *RANGES[candidate['color']])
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
    # Split *this* component by illumination. A uniform color band, or a
    # floor patch alone, supplies no top/vertical-face junction.
    val = hsv[...,2]
    values = val[component != 0]
    cut, _ = cv2.threshold(values, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    upper, lower = values[values > cut], values[values <= cut]
    if min(len(upper),len(lower)) < 240 or np.median(upper)-np.median(lower) < 10:
        return None
    bright = np.uint8((component != 0) & (val > cut))*255
    contours, _ = cv2.findContours(bright,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
    patches = [c for c in contours if cv2.contourArea(c) >= 240]
    if len(patches) != 1:
        return None
    boundary = patches[0].reshape(-1,2)
    corners = cv2.approxPolyDP(patches[0],1.5,True).reshape(-1,2)
    if not cv2.isContourConvex(corners):
        return None
    if cv2.contourArea(corners,oriented=True) < 0:
        corners = corners[::-1]
    samples = []
    height,width = bright.shape
    for a,b in zip(corners,np.roll(corners,-1,axis=0)):
        # The sensor border never counts as a physical cube edge.
        if any(abs(a[k]-v)<=1 and abs(b[k]-v)<=1 for k,v in
               ((0,0),(0,width-1),(1,0),(1,height-1))):
            continue
        tangent = b-a
        length = np.linalg.norm(tangent)
        if length < 12:
            return None
        tangent = tangent/length
        delta = boundary-a
        along = delta @ tangent
        across = delta[:,0]*tangent[1]-delta[:,1]*tangent[0]
        edge = boundary[(along >= 2) & (along <= length-2) & (abs(across)<=1.5)]
        if len(edge) < .58*(length-4):
            return None
        ordered = edge[np.argsort((edge-a) @ tangent)]
        samples.append(ordered[np.linspace(0,len(ordered)-1,6).astype(int)])
    if len(samples) != 4:
        return None
    return np.array(samples), component


def bound_top(image, candidate, cal, rotation, translation):
    evidence = top_edges(image, candidate)
    if evidence is None or np.any(np.abs(cal['d']) > 1e-12):
        return None, 'four_physical_top_edges_required'
    samples, mask = evidence
    # Each of the measured edge pixels is a box, not an exact corner.
    uv = samples[:, :, None, :] + np.array([[-1.5,-1.5], [-1.5,1.5], [1.5,-1.5], [1.5,1.5]])
    optical = np.concatenate((uv, np.ones((*uv.shape[:-1], 1))), axis=-1) @ np.linalg.inv(cal['k']).T
    base = optical @ rotation.T
    # A near-plane cut through the top also draws a straight line. It cannot
    # serve as a physical edge when the entire measured line fits that cut.
    nominal_height = translation[2]-CUBE_SIZE_M
    near_heights = -.05*base[...,2]
    clip_pad = .005 + .05*.0051*np.linalg.norm(base,axis=-1).max()
    if any(np.max(np.abs(edge.mean(axis=1)-nominal_height)) <= clip_pad
           and np.ptp(edge.mean(axis=1)) <= .001 for edge in near_heights):
        return None, 'possible_camera_near_plane_edge' 
    angles = np.deg2rad(np.arange(-179.75, 180., .5))
    forward = np.column_stack((np.cos(angles), np.sin(angles)))
    side = np.column_stack((-np.sin(angles), np.cos(angles)))
    boxes, fits = [], []
    # Enclose continuous pitch and yaw bins. Pitch rotates the x/z rays.
    for pitch in np.linspace(-.004, .004, 5):
        rays = base.copy()
        rays[..., 0] = math.cos(pitch)*base[..., 0]+math.sin(pitch)*base[..., 2]
        rays[..., 2] = -math.sin(pitch)*base[..., 0]+math.cos(pitch)*base[..., 2]
        down = -rays[..., 2:3]
        if np.min(down) <= .002:
            return None, 'top_ray_crosses_horizon'
        xy = rays[..., :2]/down
        ray_norm = np.linalg.norm(rays, axis=-1)
        # Bound quotient and orientation changes throughout the bin.
        ratio = ray_norm / (down[..., 0] - .0011*ray_norm)
        pad = (.0011*ratio*(1+ratio) + math.radians(.25)*ratio).max(axis=2)
        def interval(edge, axes):
            v = xy[edge] @ axes.T
            return ((v.min(axis=1)-pad[edge,:,None]).max(axis=0),
                    (v.max(axis=1)+pad[edge,:,None]).min(axis=0))
        ll, lh = interval(0, side)
        rl, rh = interval(1, forward)
        tl, th = interval(2, side)
        fl, fh = interval(3, forward)
        # left minus right equals 0.18 / camera height above the cube.
        possible = (ll <= lh) & (rl <= rh) & (tl <= th) & (lh > tl) & (fl <= fh) & (rh > fl)
        hmin = np.maximum(translation[2]-CUBE_SIZE_M-.005, CUBE_SIZE_M/np.maximum(lh-tl, 1e-9))
        hmax = np.minimum(translation[2]-CUBE_SIZE_M+.005, CUBE_SIZE_M/np.maximum(ll-th, 1e-9))
        hmin = np.maximum(hmin, CUBE_SIZE_M/np.maximum(rh-fl, 1e-9))
        hmax = np.minimum(hmax, CUBE_SIZE_M/np.maximum(rl-fh, 1e-9))
        idx = np.flatnonzero(possible & (hmin > 0) & (hmin <= hmax))
        if not len(idx):
            continue
        # Tighten center bounds using BOTH sides, at both extreme heights.
        # The side midpoint is left*h-half AND right*h+half.
        half = CUBE_SIZE_M/2
        def extremes(a, b):
            values = np.array([a[idx]*hmin[idx], a[idx]*hmax[idx],
                               b[idx]*hmin[idx], b[idx]*hmax[idx]])
            return values.min(axis=0), values.max(axis=0)
        r0,r1 = extremes(rl,rh)
        f0,f1 = extremes(fl,fh)
        r0,r1 = np.maximum(r0,f0+CUBE_SIZE_M), np.minimum(r1,f1+CUBE_SIZE_M)
        l0,l1 = extremes(ll,lh)
        t0,t1 = extremes(tl,th)
        s0,s1 = np.maximum(l0-half,t0+half),np.minimum(l1-half,t1+half)
        for r in (r0,r1):
            for s in (s0,s1):
                boxes.append(translation[:2]+(r-half)[:,None]*forward[idx]+s[:,None]*side[idx])
        mid = translation[:2]+((r0+r1)/2-half)[:,None]*forward[idx]+((s0+s1)/2)[:,None]*side[idx]
        fits.extend(zip(mid, angles[idx], (hmin[idx]+hmax[idx])/2, [pitch]*len(idx)))
    if not boxes:
        return None, 'no_calibrated_square_fits_edges'
    bounds = np.concatenate(boxes)
    center = (bounds.min(axis=0)+bounds.max(axis=0))/2
    spread = float(np.linalg.norm(bounds-center, axis=1).max()) + .001
    if not (.27 < center[0] < .64 and abs(center[1]) < .18):
        return None, f'top_center_unbounded spread_m={spread:.4f}'
    # Validate the entire clipped cuboid independently of the edge samples.
    mid, angle, height, pitch = min(fits, key=lambda f: math.dist(f[0], center)+abs(f[3]))
    axis = np.array([math.cos(angle), math.sin(angle)])
    perp = np.array([-axis[1], axis[0]])
    rect = mid + .09*np.array([axis+perp,axis-perp,-axis-perp,-axis+perp])
    cp, sp = math.cos(pitch), math.sin(pitch)
    rot = np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]]) @ rotation
    origin = np.array([*translation[:2], height+CUBE_SIZE_M])
    score = visible_overlap(rect, mask, cal, rot, origin)
    if score < .92:
        return None, f'top_reprojection_failed iou={score:.3f}'
    distance = float(np.linalg.norm(center))
    surface = distance-CUBE_RADIUS_M
    u = .025+spread
    result = dict(valid=True, contact_edge=True, contact_measurement='bounded_square_top',
                center_position_base_m=center.tolist(), geometry_confidence=score,
                face_x_m=float(rect[:,0].min()), edge_spread_m=spread,
                center_range_m=distance, bearing_base_rad=math.atan2(center[1], center[0]),
                position_uncertainty_m=u, surface_range_m=surface,
                surface_range_bounds_m=[surface-u,distance+u],
                clearance_lower_bound_m=max(0.,surface-u-ROBOT_RADIUS_M-SAFETY_MARGIN_M))
    if spread > .018:
        return None, dict(reason='ambiguous_metric_center', spread_m=spread,
                          retreat_xy=center.tolist(), uncertainty_m=u, iou=score)
    return result, None
