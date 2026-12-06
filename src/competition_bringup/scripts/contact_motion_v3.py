"""Image-time displacement and independent chassis motion from arena wall scans."""
from dataclasses import dataclass, field
import math

import numpy as np
import cv2

from contact_control import project
from push_routes import CONTACT


@dataclass(frozen=True)
class Fix:
    stamp: float
    cube: tuple
    base: tuple
    gap: float
    method: str
    uncertainty: float
    face: float | None
    overlap: dict = field(default_factory=dict)


def displacement(a, b, unit, reverse, engaged):
    start,end = a.cube,b.cube
    paired = a.method == b.method
    if not paired and a.method in b.overlap:
        end,paired = b.overlap[a.method],True
    elif not paired and b.method in a.overlap:
        start,paired = a.overlap[b.method],True
    moved, lateral = project(end,start,unit)
    travel, drift = project(b.base, a.base, unit)
    # A robot arriving at the near-field gate can legitimately close its
    # measured free approach distance before cube and blade start co-moving.
    free_gap = 0. if engaged else max(0., a.gap-CONTACT)
    failures = []
    if abs(lateral) > .035:
        failures.append('cube_lateral')
    if moved < -.025 or moved > max(0.,travel)+.04:
        failures.append('cube_longitudinal')
    if abs(drift) > .025 or (-travel if reverse else travel) < -.015:
        failures.append('chassis_travel')
    if not reverse and travel-moved > free_gap+.035:
        failures.append('blade_closed_without_payload')
    if reverse and abs(moved) > .025:
        failures.append('payload_followed_withdrawal')
    if failures:
        kind = 'measurement_transition' if not paired else 'unexpected_displacement'
        raise ValueError(f'{kind} {",".join(failures)} t={a.stamp:.3f}/{b.stamp:.3f} '
                         f'method={a.method}/{b.method} cube_m={moved:.4f},{lateral:.4f} '
                         f'base_m={travel:.4f},{drift:.4f} initial_free_m={free_gap:.4f}')
    return moved, travel


@dataclass
class Scan:
    stamp: float
    pose: tuple
    points: np.ndarray
    normals: np.ndarray


def wall_samples(msg):
    """Local wall normals from neighbouring *contiguous* measured laser beams."""
    ranges = np.asarray(msg.ranges, dtype=float)
    if len(ranges) < 40 or not 0 < msg.angle_increment < .025:
        raise ValueError('scan_geometry_invalid')
    angles = msg.angle_min + np.arange(len(ranges))*msg.angle_increment
    valid = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
    r = np.where(valid, ranges, 0.)
    points = np.column_stack((r*np.cos(angles), r*np.sin(angles)))
    v1, v2 = points[2:-2]-points[:-4], points[4:]-points[2:-2]
    a, b = np.linalg.norm(v1,axis=1), np.linalg.norm(v2,axis=1)
    mask = (valid[2:-2] & valid[:-4] & valid[4:] & (a > .003) & (b > .003)
            & (a < .18) & (b < .18) & ((v1*v2).sum(axis=1) > .98*a*b))
    tangent = (v1+v2)[mask][::2]
    normals = np.column_stack((-tangent[:,1],tangent[:,0]))
    normals /= np.linalg.norm(normals,axis=1)[:,None]
    return points[2:-2][mask][::2], normals


def rot(yaw):
    return np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])


def wall_motion(ref, scan):
    """Point-to-line ICP in the first scan's frame. Wheel motion is only a seed."""
    if not 0 < scan.stamp-ref.stamp <= 4. or min(len(ref.points),len(scan.points)) < 45:
        raise ValueError('wall_motion_insufficient_scans')
    translation = rot(-ref.pose[2]) @ (np.array(scan.pose[:2])-ref.pose[:2])
    yaw = math.remainder(scan.pose[2]-ref.pose[2],math.tau)
    seed, seed_yaw = translation.copy(), yaw
    fixed = ref.points.astype(np.float32)
    for _ in range(5):
        turned = scan.points @ rot(yaw).T
        xy = turned+translation
        distances, ids = cv2.batchDistance(xy.astype(np.float32), fixed, cv2.CV_32F,
                                           normType=cv2.NORM_L2, K=1)
        distances, ids = distances[:,0], ids[:,0]
        normals = ref.normals[ids]
        residuals = np.sum(normals*(xy-ref.points[ids]),axis=1)
        matches = ((distances < .09) & (abs(residuals) < .05)
                   & (abs(np.sum((scan.normals @ rot(yaw).T)*normals,axis=1)) > .95))
        if matches.sum() < max(40,len(xy)*.60):
            raise ValueError(f'wall_motion_overlap n={matches.sum()}/{len(xy)}')
        n, p = normals[matches], turned[matches]
        matrix = np.column_stack((n,p[:,0]*n[:,1]-p[:,1]*n[:,0]))
        correction, _, _, singular = np.linalg.lstsq(matrix,-residuals[matches],rcond=None)
        if singular[-1]/math.sqrt(len(n)) < .16:
            raise ValueError('wall_motion_underconstrained')
        translation += correction[:2]
        yaw += correction[2]
        if np.linalg.norm(correction) < .0003:
            break
    rms = float(np.sqrt(np.mean(residuals[matches]**2)))
    disagreement = float(np.linalg.norm(translation-seed))
    if (np.linalg.norm(correction) > .002 or rms > .012 or disagreement > .018
            or abs(yaw-seed_yaw) > .025):
        raise ValueError(f'wall_motion_inconsistent rms_m={rms:.4f} odom_delta_m={disagreement:.4f}')
    return translation, yaw
