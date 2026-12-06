"""Arena-coordinate centerlines checked against the saved guarded costmap."""
import math

from push_routes import START
from push_routes_guarded_v3 import ORDER, ORIGINAL, ROUTES as V3_ROUTES

# The original long straight green segment cuts inflated wall B. V3's
# intermediate green waypoint retains both V2 staging goals. The red/blue
# approach lines must clear the side walls even with the base behind the
# payload. The late red turns also clear the protected green target.
POINTS = {
    'green': (V3_ROUTES['green'][0][0], *(q for _, q in V3_ROUTES['green'])),
    'red': ((-1.60, 1.20), (-.875, .855), (-.825, .105), (.985, -.335),
            (1.465, .005), (1.50, .253), (1.846, .68), (2.32, 1.17)),
    'blue': ((-1.60, -1.20), (-.88, -.85), (-.77, .24), (2.37, -1.18)),
}
ROUTES = {color: tuple(zip(points, points[1:])) for color, points in POINTS.items()}
# The inherited request protocol indexes these segments and checks color order.
if any(len(ROUTES[c]) != len(V3_ROUTES[c]) for c in ORDER):
    raise RuntimeError('route and contact protocol segment counts differ')


def standoff(color, index):
    if index == 1 or color == 'green':
        return .74
    if color == 'red' and index >= 6:
        return .64
    return .675


def segment_geometry(color, index):
    start, end = ROUTES[color][index-1]
    length = math.dist(start, end)
    return ((start[0]-START[0], start[1]-START[1]),
            ((end[0]-start[0])/length, (end[1]-start[1])/length), length)
