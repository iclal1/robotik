"""Experimental 0.10m/s guarded contact profile for simulated competition.

All geometry, observation-age, uncertainty and obstacle constraints are
identical to the original. The higher contact speed is UNVALIDATED; compare
with the original 0.05m/s mode before any official run.
"""
import math

from push_routes import CONTACT, ROUTES, START

SPEED = .10  # EXPERIMENTAL simulation race setting (unchanged: PULSE=.08)
PULSE = .08
# Allow a finite approach, then only a central contact on the 0.24 m blade.
MAX_GAP = 1.05
MAX_YAW = .15
MAX_OBSERVATION_AGE = .25
CUBE_RADIUS = math.sqrt(2) * .09


def segment_geometry(color, index):
    if color not in ROUTES or type(index) is not int or not 1 <= index <= len(ROUTES[color][2]):
        raise ValueError('unknown_route')
    p, q = ROUTES[color][2][index-1][:2]
    length = math.dist(p, q)
    return ((p[0]-START[0], p[1]-START[1]),
            ((q[0]-p[0])/length, (q[1]-p[1])/length), length)


def project(point, origin, unit):
    dx, dy = point[0]-origin[0], point[1]-origin[1]
    return dx*unit[0]+dy*unit[1], dy*unit[0]-dx*unit[1]


def contained(color, cube, uncertainty):
    goal = ROUTES[color][1]
    return max(abs(cube[i]+START[i]-goal[i]) for i in (0, 1)) + CUBE_RADIUS + uncertainty <= .30


def check_envelope(geometry, pose, cube, uncertainty, age, confidence):
    origin, unit, length = geometry
    if not all(math.isfinite(v) for v in (*pose, *cube, uncertainty, age, confidence)):
        raise ValueError('nonfinite_observation')
    if not 0 <= age <= MAX_OBSERVATION_AGE or not 0 <= uncertainty <= .13 or not .65 <= confidence <= 1.:
        raise ValueError('unreliable_camera')
    heading = math.atan2(unit[1], unit[0])
    error = math.remainder(heading-pose[2], math.tau)
    if abs(error) > MAX_YAW:
        raise ValueError('wrong_heading')
    along, cross = project(cube, origin, unit)
    if abs(cross) > .10 or not -.12 <= along <= length+.10:
        raise ValueError('outside_cube_corridor')
    forward, side = project(cube, pose, (math.cos(pose[2]), math.sin(pose[2])))
    _, robot_cross = project(pose, origin, unit)
    if abs(robot_cross) > .14:
        raise ValueError('outside_robot_corridor')
    # At standoff, an aligned approach can converge at up to MAX_YAW.
    # The funnel closes to the central blade at contact.
    taper = max(0., forward-CONTACT-.05)*math.tan(MAX_YAW)
    if not CONTACT-.035 <= forward <= MAX_GAP or abs(side)+uncertainty > .12+taper:
        raise ValueError('outside_pusher_face')
    # Face the observed cube without steering beyond the official push angle.
    bearing = math.atan2(cube[1]-pose[1], cube[0]-pose[0])
    correction = math.remainder(bearing-heading, math.tau)
    return along, forward, error + max(-MAX_YAW, min(MAX_YAW, correction))
