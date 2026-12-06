"""Metric fit of the visible rear edge and both flanks of a cropped square top."""
import math

import numpy as np

from cube_geometry import CUBE_RADIUS_M, CUBE_SIZE_M, ROBOT_RADIUS_M, SAFETY_MARGIN_M
from cube_geometry_contact_v2 import measured_edges, visible_overlap
from cube_geometry_contact_v3 import top_edges


def fit_three_edges(image, candidate, cal, rotation, origin):
    evidence = measured_edges(image, candidate)
    if evidence is None:
        return None, 'three_physical_edges_required'
    if np.any(cal['d'] != 0):
        return None, 'rectified_image_required'
    endpoints, errors, _, mask = evidence
    # V2 first intersects noisy flanks at a distant vanishing point. Instead
    # intersect ALL three measured lines with one horizontal 18 cm square.
    # A pixel on its top is origin.xy + h * ray.xy / -ray.z. The common
    # scale h is the camera height above the top. Opposing flanks fix h.
    top = top_edges(image, candidate)
    if top is not None:
        # The fourth line, when visible, is the top/front material junction.
        # It must be interior and deeper in the image than the entire rear
        # edge. Reject an apparent seam that could be the optical near clip.
        seam = max(top[0], key=lambda edge: np.min(edge[:,1]))
        optical = np.column_stack([seam, np.ones(len(seam))]) @ np.linalg.inv(cal['k']).T
        clip_height = -.05 * (optical @ rotation.T)[:,2]
        if (min(seam[:,1]) > max(endpoints[2:4,1])+4 and
                np.any(abs(clip_height-(origin[2]-CUBE_SIZE_M)) >
                       .005+.05*(.005*np.linalg.norm(optical,axis=1)+2/cal['k'][1,1]))):
            endpoints = np.vstack([endpoints, seam])
            errors = np.r_[errors, np.full(len(seam), 1.5)]
    corners = np.array([[-1,-1], [-1,1], [1,-1], [1,1]])
    uv = endpoints[:, None] + corners * errors[:, None, None]
    rays = np.concatenate([uv, np.ones((*uv.shape[:2], 1))], axis=2)
    rays = rays @ np.linalg.inv(cal['k']).T @ rotation.T
    half = CUBE_SIZE_M / 2
    angles = np.deg2rad(np.arange(-89.75, 90., .5))
    forward = np.stack([np.cos(angles), np.sin(angles)], axis=1)
    left = np.stack([-np.sin(angles), np.cos(angles)], axis=1)
    # Every continuous yaw and pitch in a bin is enclosed, including
    # raster error on both ends of each physical edge. The camera mounting
    # tolerances are the same 5 mm / 5 mrad as the ground-edge estimator.
    pitch = np.linspace(-.005, .005, 17)[:, None, None]
    x, y, z = np.moveaxis(rays, -1, 0)
    depth = np.cos(pitch)*x + np.sin(pitch)*z
    down = np.sin(pitch)*x - np.cos(pitch)*z
    if np.min(down) <= 0 or np.min(depth) <= 0:
        return None, 'top_crosses_horizon'
    xy = np.stack([depth/down, y/down], axis=-1)
    # For forward rays, x/-z and y/-z are monotone in pitch on each
    # corner. At fixed pitch these linear-fractional maps attain extrema
    # on pixel-box vertices. Axis-aligned intervals enclose their product.
    lo = np.minimum(xy[:-1].min(axis=2), xy[1:].min(axis=2))
    hi = np.maximum(xy[:-1].max(axis=2), xy[1:].max(axis=2))
    mid, radius = (lo+hi)/2, (hi-lo)/2
    yaw_error = math.radians(.25)
    pad = np.linalg.norm(np.maximum(abs(lo), abs(hi)), axis=2) * yaw_error

    def support(pair, normals):
        values = mid[:, pair] @ normals.T
        widths = radius[:, pair] @ abs(normals.T) + pad[:, pair, None]
        return (values-widths).max(axis=1), (values+widths).min(axis=1)

    ll, lh = support(slice(0,2), left)
    bl, bh = support(slice(2,4), forward)
    rl, rh = support(slice(4,6), left)
    possible = (ll <= lh) & (bl <= bh) & (rl <= rh) & (lh > rl)
    hmin = np.maximum(origin[2]-CUBE_SIZE_M-.005, CUBE_SIZE_M/np.maximum(lh-rl, 1e-12))
    hmax = np.minimum(origin[2]-CUBE_SIZE_M+.005, CUBE_SIZE_M/np.maximum(ll-rh, 1e-12))
    has_front = len(endpoints) > 6
    if has_front:
        fl, fh = support(slice(6,None), forward)
        possible &= (fl <= fh) & (bh > fl)
        hmin = np.maximum(hmin, CUBE_SIZE_M/np.maximum(bh-fl, 1e-12))
        hmax = np.minimum(hmax, CUBE_SIZE_M/np.maximum(bl-fh, 1e-12))
    rows, cols = np.where(possible & (hmin > 0) & (hmin <= hmax))
    if not len(cols):
        return None, 'no_square_matches_three_lines'
    idx = rows, cols
    def scaled(a, b):
        products = [v[idx]*h[idx] for v in (a,b) for h in (hmin,hmax)]
        return np.min(products, axis=0), np.max(products, axis=0)
    a, b = scaled(bl,bh)
    a, b = a-half, b-half
    if has_front:
        front_lo, front_hi = scaled(fl,fh)
        a, b = np.maximum(a,front_lo+half), np.minimum(b,front_hi+half)
    l0,l1 = scaled(ll,lh)
    r0,r1 = scaled(rl,rh)
    s0,s1 = np.maximum(l0-half,r0+half), np.minimum(l1-half,r1+half)
    f, s = forward[cols], left[cols]
    bounds = np.concatenate([origin[:2] + d[:,None]*f + w[:,None]*s
                             for d in (a,b) for w in (s0,s1)])
    center = (bounds.min(axis=0)+bounds.max(axis=0))/2
    # Rotation of the square's coordinate axes inside a yaw bin.
    angular_pad = yaw_error * np.max(np.hypot(np.maximum(abs(a),abs(b)),
                                               np.maximum(abs(s0),abs(s1))))
    spread = float(np.linalg.norm(bounds-center, axis=1).max()+angular_pad)
    if not np.isfinite(spread) or spread > .018:
        return None, f'ambiguous_three_edge_center spread_m={spread:.4f}'
    if not (.27 < center[0] < .64 and abs(center[1]) < .18):
        return None, 'outside_contact_view'
    centers = origin[:2] + ((a+b)/2)[:,None]*f + ((s0+s1)/2)[:,None]*s
    best = np.linalg.norm(centers-center, axis=1).argmin()
    rect = centers[best] + half*np.array([f[best]+s[best], f[best]-s[best],
                                          -f[best]-s[best], -f[best]+s[best]])
    # Independently check the full color component, including near-plane
    # clipping. Pixel occupancy at an image border never supplies an edge.
    angle = float(pitch[rows[best],0,0]+.005/16)
    cp, sp = math.cos(angle), math.sin(angle)
    camera = origin.copy()
    camera[2] = CUBE_SIZE_M + (hmin[idx][best]+hmax[idx][best])/2
    iou = visible_overlap(rect, mask, cal, np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]]) @ rotation, camera)
    if iou < .92:
        return None, f'three_edge_reprojection iou={iou:.3f}'
    uncertainty = .025 + spread
    distance = float(np.linalg.norm(center))
    surface = distance-CUBE_RADIUS_M
    return dict(valid=True, contact_edge=True, contact_measurement='square_three_lines',
                center_position_base_m=center.tolist(), face_x_m=float(rect[:,0].min()),
                edge_spread_m=spread, geometry_confidence=iou,
                position_uncertainty_m=uncertainty, center_range_m=distance,
                bearing_base_rad=math.atan2(center[1],center[0]), surface_range_m=surface,
                surface_range_bounds_m=[surface-uncertainty,distance+uncertainty],
                clearance_lower_bound_m=max(0.,surface-uncertainty-ROBOT_RADIUS_M-SAFETY_MARGIN_M)), None


def fit_top_silhouette(image, candidate, cal, rotation, origin):
    """Bound an oblique top using its measured supporting lines.

    For a camera-space square centered at C with corner offsets D, a support
    line (n, h) in normalized image coordinates satisfies
    (n.x, n.y, -h) dot C = -max((n.x, n.y, -h) dot D).
    This uses the known metric square without assigning noisy corner pixels.
    """
    import cv2
    from itertools import combinations
    from cube_vision import RANGES

    x, y, w, h = candidate['bbox']
    if y+h < cal['height']-1 or w < 80 or np.any(cal['d'] != 0):
        return None, 'close_rectified_top_required'
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, *RANGES[candidate['color']])
    if candidate['color'] == 'red':
        mask |= cv2.inRange(hsv,(170,90,45),(179,255,255))
    mask = cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
    contours = cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]
    matches = [c for c in contours if cv2.boundingRect(c)==(x,y,w,h)
               and abs(cv2.contourArea(c)-candidate['area_px']) < 1]
    if len(matches) != 1:
        return None, 'component_mismatch'
    component = np.zeros_like(mask)
    cv2.drawContours(component,matches,-1,255,cv2.FILLED)
    component &= mask
    values = hsv[...,2][component != 0]
    cut,_ = cv2.threshold(values,0,255,cv2.THRESH_BINARY|cv2.THRESH_OTSU)
    high, low = values[values>cut], values[values<=cut]
    if min(len(high),len(low)) < 240 or np.median(high)-np.median(low) < 10:
        return None, 'top_material_unresolved'
    bright = np.uint8((component != 0) & (hsv[...,2] > cut))*255
    patches = cv2.findContours(bright,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]
    patches = [p for p in patches if cv2.contourArea(p) >= 240]
    if len(patches) != 1:
        return None, 'top_patch_not_unique'
    hull = cv2.convexHull(patches[0])
    if any(cv2.pointPolygonTest(hull, (float(p[0]), float(p[1])), True) > 1.5
           for p in patches[0].reshape(-1,2)):
        return None, 'top_patch_not_convex'
    pixels = hull.reshape(-1,2)
    optical = np.column_stack([pixels,np.ones(len(pixels))]) @ np.linalg.inv(cal['k']).T
    down = -(optical @ rotation.T)[:,2]
    ray_error = .005*np.linalg.norm(optical,axis=1)+2/min(cal['k'][0,0],cal['k'][1,1])
    clearance = origin[2]-CUBE_SIZE_M
    # An extremum in the interior of both the view and the near clipping
    # half-space also supports the original convex top. An image/near-plane
    # border cannot supply a physical vertex.
    interior = ((pixels[:,0]>3) & (pixels[:,0]<cal['width']-4) &
                (pixels[:,1]>3) & (pixels[:,1]<cal['height']-4) &
                (clearance-.005 > .05*(down+ray_error)))
    angles = np.linspace(0,2*math.pi,24,endpoint=False)
    normals = np.column_stack([np.cos(angles),np.sin(angles)])
    values = optical[:,:2] @ normals.T
    supports = values.max(axis=0)
    use = ((values >= supports-1e-10) & interior[:,None]).any(axis=0)
    if use.sum() < 4 or max(down-ray_error) <= 0:
        return None, 'insufficient_interior_top_supports'
    planes = np.column_stack([normals[use],-supports[use]])
    # Every visible top point gives an upper optical depth, hence a bound
    # for the center and every other corner on the same 18 cm square.
    depth_max = (clearance+.005)/max(down-ray_error)+2*CUBE_RADIUS_M
    yaw_step = math.radians(.5)
    yaw = np.arange(180)*yaw_step
    forward = np.column_stack([np.cos(yaw),np.sin(yaw),np.zeros_like(yaw)])
    side = np.column_stack([-np.sin(yaw),np.cos(yaw),np.zeros_like(yaw)])
    offsets = .09*np.stack([forward+side, forward-side, -forward-side, -forward+side],axis=1)
    rhs = -((offsets @ rotation) @ planes.T).max(axis=1)
    eps = (2/min(cal['k'][0,0],cal['k'][1,1])*depth_max +
           CUBE_RADIUS_M*(yaw_step/2+.005)*np.linalg.norm(planes,axis=1))
    # Each independent triple bounds all three coordinates. Intersect several
    # well-conditioned triples and then enforce every remaining constraint.
    triples = np.array(list(combinations(range(len(planes)),3)))
    matrices = planes[triples]
    det = np.abs(np.linalg.det(matrices))
    if det.max() < .05:
        return None, 'top_depth_underconstrained'
    good = triples[np.argsort(det)[-min(36, (det>.05).sum()):]]
    inv = np.linalg.inv(planes[good])
    centers = np.einsum('tij,atj->ati',inv,rhs[:,good])
    radii = np.einsum('tij,tj->ti',np.abs(inv),eps[good])
    lo, hi = (centers-radii).max(axis=1), (centers+radii).min(axis=1)
    mid, rad = (lo+hi)/2, (hi-lo)/2
    possible = (rad>=0).all(axis=1) & (lo[:,2]>0)
    possible &= (abs(mid @ planes.T-rhs) <= eps + rad @ abs(planes.T)).all(axis=1)
    base = mid @ rotation.T + origin
    error = rad @ np.abs(rotation.T) + (.005*(np.linalg.norm(mid,axis=1)+np.linalg.norm(rad,axis=1)))[:,None]
    possible &= abs(base[:,2]-CUBE_SIZE_M) <= .005+error[:,2]
    if not np.any(possible):
        return None, 'no_metric_square_matches_top'
    base, error = base[possible], error[possible]
    centers = base[:,:2]
    low = (centers-error[:,:2]).min(axis=0)
    high = (centers+error[:,:2]).max(axis=0)
    center = (low+high)/2
    spread = float(np.linalg.norm(high-low)/2)
    if spread > .018 or not (.27 < center[0] < .64 and abs(center[1]) < .18):
        return None, f'oblique_top_center_unbounded spread_m={spread:.4f}'
    ids = np.flatnonzero(possible)
    # Find one actual reprojection agreeing with both material and silhouette.
    # The certified spread above includes all feasible orientations.
    order = np.argsort(np.linalg.norm(mid[possible] @ planes.T-rhs[possible],axis=1))
    for k in order[:8]:
        rect = centers[k]+offsets[ids[k],:,:2]
        camera = origin.copy()
        camera[2] += CUBE_SIZE_M-base[k,2]
        optical_top = (np.column_stack([rect,np.full(4,CUBE_SIZE_M)])-camera) @ rotation
        if min(optical_top[:,2]) <= 0:
            continue
        uv = optical_top @ cal['k'].T
        polygon = np.rint(uv[:,:2]/uv[:,2:]).astype(np.int32)
        predicted = np.zeros_like(bright)
        cv2.fillConvexPoly(predicted,polygon,255)
        top_iou = cv2.countNonZero(predicted & bright)/max(1,cv2.countNonZero(predicted | bright))
        score = min(top_iou,visible_overlap(rect,component,cal,rotation,camera))
        if score >= .92:
            distance = float(np.linalg.norm(center))
            u = .025+spread
            surface = distance-CUBE_RADIUS_M
            # Upper bound on the nearest face coordinate across surviving poses.
            face = np.max(centers[:,0]+error[:,0]+offsets[possible,:,0].min(axis=1))
            return dict(valid=True, contact_edge=True, contact_measurement='metric_top_support',
                        center_position_base_m=center.tolist(), face_x_m=float(face+CUBE_RADIUS_M*yaw_step/2),
                        edge_spread_m=spread, geometry_confidence=score, position_uncertainty_m=u,
                        center_range_m=distance, bearing_base_rad=math.atan2(center[1],center[0]),
                        surface_range_m=surface,surface_range_bounds_m=[surface-u,distance+u],
                        clearance_lower_bound_m=max(0.,surface-u-ROBOT_RADIUS_M-SAFETY_MARGIN_M)), None
    return None, 'top_material_reprojection_failed'
