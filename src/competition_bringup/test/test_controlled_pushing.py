import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.time import Time
from std_msgs.msg import Bool, String

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src/competition_bringup/scripts'))
from contact_control import contained, segment_geometry
from cube_geometry import calibration_from_info, estimate_clipped_top, rotation_from_quaternion
from cube_tracks import CubeTracks
from cube_vision import detect_cube_candidates
from nav2_safety_supervisor import Nav2SafetySupervisor
from cmd_vel_guard import CmdVelGuard


@pytest.fixture
def scene():
    s = object.__new__(Nav2SafetySupervisor)
    s.allow_contact = s.enable_motion = s.pipeline_ok = True
    s.emergency_latched = s.safety_halt_latched = False
    s.reobservation = s.costmap_refresh_futures = s.contact = s.nav_command_wall = None
    s.last_command = (0., 0.)
    s.last_tick = time.monotonic()-.1
    s.used_tokens, s.protected, s.moved_colors = set(), set(), set()
    s.camera_hold = None
    s.last_advance = None
    s.segment_tracks = {}
    s.reached_segments = set()
    s.next_segment = dict(red=1, green=1, blue=1)
    s.delivery_status = {}
    s.costmap_refresh_until = 0.
    s.guard_seen = time.monotonic()
    s.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=2))
    s.get_logger = Mock()
    s.input_failures = lambda: []
    s.cmd_pub, s.contact_result = Mock(), Mock()
    tf = TransformStamped()
    tf.transform.rotation.w = 1.
    s.odom_transform_at = lambda _: tf
    s.amcl_pose = PoseWithCovarianceStamped()
    for i in (0,7,35):
        s.amcl_pose.pose.covariance[i] = .0001
    s.map_msg = OccupancyGrid()
    m = s.map_msg
    m.info.resolution = .05
    m.info.width = m.info.height = 160
    m.info.origin.position.x = m.info.origin.position.y = -2.
    m.info.origin.orientation.w = 1.
    m.data = [0]*25600
    s.scan = SimpleNamespace(ranges=[math.inf]*721, angle_min=-math.pi,
                             angle_increment=math.pi/360, range_min=.08, range_max=8.)
    origin, unit, _ = segment_geometry('green', 1)
    yaw = math.atan2(unit[1],unit[0])
    pose = (origin[0]-.33*unit[0],origin[1]-.33*unit[1],yaw)
    s.tracker = CubeTracks()
    source = Time(seconds=2).to_msg()
    s.tracker.observe('green',origin,.035,source,time.monotonic(),42)
    s.stamps = {'camera':2.}
    s.camera_status = dict(stamp=dict(sec=2,nanosec=0), perception_state='confirmed_visible_obstacle',
                           detections=[dict(color='green',valid=True,confirmed=True,
                                            track_id=42,confidence=.95,position_uncertainty_m=.035)])
    return s,tf,pose


def request(s, color='green', action='advance'):
    s.on_contact(String(data=json.dumps(dict(token='test-request', color=color,
                                             segment=1, stamp=2., action=action))))


def result(s):
    return json.loads(s.contact_result.publish.call_args.args[0].data)


def test_only_selected_cube_contact_and_normal_mode_restored(scene):
    s, tf, pose = scene
    assert not s.grid(tf).safe(*s.grid(tf).world_to_cell(*pose[:2]))
    request(s)
    s.contact_tick(tf,pose,time.monotonic())
    assert 0 < s.last_command[0] <= .05
    for obstacle in ('red','blue'):
        xy = segment_geometry(obstacle,1)[0]
        grid = s.grid(tf,selected='green')
        assert not grid.safe(*grid.world_to_cell(*xy))
    s.finish_contact(True,'pulse_complete')
    assert s.last_command == (0.,0.) and s.contact is None
    assert not s.grid(tf).safe(*s.grid(tf).world_to_cell(*pose[:2]))


@pytest.mark.parametrize('fault', ['disabled', 'pipeline', 'wrong_color', 'stale',
                                   'unconfirmed', 'heading', 'other_cube', 'scan'])
def test_push_rejected(scene, fault):
    s, tf, pose = scene
    if fault == 'disabled':
        s.enable_motion = False
    elif fault == 'pipeline':
        s.pipeline_ok = False
    elif fault == 'stale':
        s.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=3))
    elif fault == 'unconfirmed':
        s.camera_status['detections'][0]['confirmed'] = False
    elif fault == 'heading':
        pose = (*pose[:2],pose[2]+.4)
    elif fault == 'other_cube':
        s.tracker.observe('red',segment_geometry('green',1)[0],.03,
                          Time(seconds=2).to_msg(),time.monotonic(),43)
    elif fault == 'scan':
        s.scan.ranges[360] = .48
    request(s, 'blue' if fault == 'wrong_color' else 'green')
    if s.contact:
        s.contact_tick(tf,pose,time.monotonic())
    assert not result(s)['ok']
    assert s.last_command == (0.,0.) and s.contact is None


def test_estop_revokes_contact_and_guard_output(scene):
    s,tf,pose = scene
    request(s)
    s.contact_tick(tf,pose,time.monotonic())
    guard = object.__new__(CmdVelGuard)
    guard.publisher = Mock()
    guard.emergency_stop = False
    guard.on_command(s.cmd_pub.publish.call_args.args[0])
    assert guard.last_command.linear.x > 0
    s.on_emergency(Bool(data=True))
    guard.on_emergency_stop(Bool(data=True))
    moving = Twist()
    moving.linear.x = .05
    guard.on_command(moving)
    assert s.emergency_latched and s.contact is None and s.last_command == (0.,0.)
    assert guard.emergency_stop and guard.publisher.publish.call_args.args[0] == Twist()


def test_delivered_cube_stays_obstacle_after_containment_lost(scene):
    s,tf,_ = scene
    target = (4.75,1.4)
    s.protected.add('green')
    s.tracker.tracks['green']['odom_xy'] = target
    assert s.update_deliveries(tf,time.monotonic())
    s.tracker.tracks['green']['odom_xy'] = (target[0]+.27,target[1])
    assert not s.update_deliveries(tf,time.monotonic())
    request(s)
    assert result(s)['reason'] == 'delivered_cube_protected'
    grid = s.grid(tf, selected='red')
    assert not grid.safe(*grid.world_to_cell(*target))
    assert not contained('green',(target[0]+.19,target[1]),0.)


@pytest.mark.parametrize('label,expected', [('precontact',.396),('contact',.325)])
def test_clipped_top_uses_measured_corners(label, expected):
    im = cv2.imread(str(ROOT/'docs'/f'camera_blue_{label}.png'))
    c = detect_cube_candidates(im,381.361,320)[0]
    cal = calibration_from_info(SimpleNamespace(width=640,height=480,
        k=[381.361,0,320,0,381.361,240,0,0,1],d=[0]*5,distortion_model='plumb_bob'))
    rot = rotation_from_quaternion(SimpleNamespace(x=.547,y=-.547,z=.448,w=-.448))
    args = cal, rot, np.array([.205,0.,.195])
    estimate = estimate_clipped_top(c,*args)
    assert estimate['center_position_base_m'][0] == pytest.approx(expected,abs=.01)
    assert estimate_clipped_top({**c,'outline':[]},*args) is None
