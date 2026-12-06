"""Offline regressions for the guarded mission. No ROS graph or simulator."""
import math
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src/competition_bringup/scripts'))

from autonomous_core import make_grid, path_clear
from contact_motion_v3 import Fix, Scan, wall_motion, wall_samples
from cube_detector_contact_v4 import contact_measurement
from cube_geometry import rotation_from_quaternion
from cube_geometry_contact_v2 import fit_cropped_top
from cube_geometry_contact_v4 import fit_three_edges
from cube_vision import detect_cube_candidates
from nav2_safety_supervisor_v4 import MethodTransition, Supervisor, checked_motion
from push_routes import START
from push_routes_guarded_v4 import ORDER, ORIGINAL, ROUTES, standoff


def camera():
    cal = dict(k=np.array([[381.361,0,320],[0,381.361,240],[0,0,1]]),
               d=np.zeros(5), width=640, height=480)
    rotation = rotation_from_quaternion(SimpleNamespace(x=.547,y=-.547,z=.448,w=-.448))
    return cal, rotation, np.array([.205,0.,.195])


@pytest.mark.parametrize('color,hue', [('blue',115),('red',2),('green',55)])
def test_recorded_full_width_crop(color, hue):
    image = cv2.imread(str(ROOT/'docs/camera_blue_contact.png'))
    if color != 'blue':
        hsv = cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
        hsv[:,:,0][hsv[:,:,1] > 75] = hue
        image = cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR)
    candidate, = detect_cube_candidates(image,381.361,320)
    assert candidate['color'] == color and candidate['bbox'] == [0,190,640,290]
    args = (image,candidate,*camera())
    assert fit_cropped_top(*args)[1] == 'ambiguous_metric_center'
    estimate, reason = fit_three_edges(*args)
    assert reason is None
    assert estimate['edge_spread_m'] < .018
    assert abs(estimate['face_x_m']-.2375) < .01
    assert contact_measurement(*args)[0]['contact_measurement'] == 'square_three_lines'


def test_band_without_physical_edges_cannot_range_or_recover():
    image = np.zeros((480,640,3),np.uint8)
    image[190:] = [0,200,0]
    c, = detect_cube_candidates(image,381,320)
    fix, _, coarse = contact_measurement(image,c,*camera())
    assert fix is None and coarse is None


def fix(t, base, cube, method='top', y=0., overlap=None):
    return Fix(t,(cube,y),(base,0.),cube-base,method,.03,cube-base-.09,overlap or {})


def test_free_approach_method_switch_and_unintended_motion():
    unit = (1.,0.)
    # Closing 3 cm of real free space is legal before engagement.
    a = fix(1.,0.,.358)
    b = fix(1.8,.048,.375)
    checked_motion(a,b,unit,False,False)
    with pytest.raises(ValueError,match='blade_closed_without_payload'):
        checked_motion(a,fix(2.,.060,.371),unit,False,True)
    with pytest.raises(ValueError,match='unexpected_displacement.*cube_lateral'):
        checked_motion(a,fix(2.,.048,.375,y=.05),unit,False,False)
    with pytest.raises(MethodTransition):
        checked_motion(a,fix(2.,.048,.375,'silhouette',y=.05),unit,False,False)
    # Compare both measurements in the common observed method, including
    # when genuinely displaced. A bad rebase would accept the second case.
    switched = fix(2.,.048,.375,'silhouette',overlap={'top':(.375,.003)})
    checked_motion(a,switched,unit,False,False)
    with pytest.raises(ValueError,match='unexpected_displacement'):
        checked_motion(a,fix(2.,.048,.462,'silhouette',overlap={'top':(.459,0.)}),unit,False,False)


def room_scan(t, x, odom_x=None):
    angles = np.linspace(-math.pi,math.pi,720)
    dx, dy = np.cos(angles), np.sin(angles)
    with np.errstate(divide='ignore'):
        ranges = np.minimum(np.where(dx>0,2.-x,-2.-x)/dx,
                            np.where(dy>0,1.5,-1.5)/dy)
    msg = SimpleNamespace(ranges=ranges.tolist(),angle_min=-math.pi,
                          angle_increment=angles[1]-angles[0],range_min=.08,range_max=8.)
    points,normals = wall_samples(msg)
    return Scan(t,(x if odom_x is None else odom_x,0.,0.),points,normals)


def test_contact_requires_independent_wall_motion_and_measured_cube_motion():
    s = object.__new__(Supervisor)
    s.engagement = s.probe_start = None
    s.locked = False
    s.contact = {'color':'red'}
    s.moved_colors = set()
    s.phase_change = Mock()
    s.scan_at = lambda f: room_scan(f.stamp,f.base[0])
    s.check_engagement(fix(1.,0,.328),(1.,0.))
    s.check_engagement(fix(1.1,0,.328),(1.,0.))
    assert not s.locked
    s.check_engagement(fix(2.5,.075,.403),(1.,0.))
    assert s.locked and s.moved_colors == {'red'}
    with pytest.raises(ValueError,match='wall_motion_inconsistent'):
        wall_motion(room_scan(1.,0),room_scan(2.,0,odom_x=.035))


def test_stationary_reacquisition_needs_distinct_post_stop_exposures():
    s = object.__new__(Supervisor)
    s.loss_stamp, s.stationary_fix = 1., None
    s.stop = Mock()
    s.settled = lambda: True
    assert not s.stationary_after_loss(fix(.99,0,.33))
    assert not s.stationary_after_loss(fix(1.1,0,.33))
    assert not s.stationary_after_loss(fix(1.1,0,.33))
    assert s.stationary_after_loss(fix(1.2,0,.33))


def test_saved_map_all_approaches_pushes_and_withdrawals():
    meta = yaml.safe_load((ROOT/'src/competition_bringup/config/phase5b_nav2_map.yaml').read_text())
    image = cv2.imread(meta['image'],cv2.IMREAD_GRAYSCALE)[::-1]
    for i,color in enumerate(ORDER):
        obstacles = []
        for other in ORDER:
            if color == other:
                continue
            delivered = other in ORDER[:i]
            xy = ORIGINAL[other][1] if delivered else ROUTES[other][0][0]
            u = math.sqrt(2)*.21 if delivered else .18
            obstacles.append((*(np.array(xy)-START),u,0.))
        grid = make_grid(np.where(image > 207,0,100),image.shape[1],image.shape[0],
                         meta['resolution'],meta['origin'],obstacles)
        for index,(p,q) in enumerate(ROUTES[color],1):
            p,q = np.array(p)-START,np.array(q)-START
            unit = (q-p)/np.linalg.norm(q-p)
            withdraw = .87 if index == len(ROUTES[color]) else .75
            for a,b in ((p-standoff(color,index)*unit,q-.17*unit),
                        (p,q+.014*unit),(q-.3275*unit,q-(withdraw+.095)*unit)):
                for xy in np.linspace(a,b,1000):
                    assert grid.safe(*grid.world_to_cell(*xy)), (color,index,xy+START)
