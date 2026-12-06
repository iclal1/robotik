"""Guarded routes in arena coordinates. Target centers are the official ones."""
import math

from push_routes import ROUTES as ORIGINAL, START

ORDER = ('green','red','blue')
ROUTES = {
    'green': [(-1.60,0.), (1.45,-.30), ORIGINAL['green'][1]],
    'red': [(-1.60,1.20), (-1.0421,.9260), (-.5772,.0612), (.9519,-.3463),
            (1.4419,.0288), (1.5884,.3551), (1.9101,.7514), (2.32,1.185)],
    'blue': [(-1.60,-1.20), (-1.137,-.943), (-.437,.107), ORIGINAL['blue'][1]],
}
ROUTES = {k: tuple(zip(points, points[1:])) for k, points in ROUTES.items()}
STANDOFF = .74


def segment_geometry(color,index):
    if color not in ROUTES or type(index) is not int or not 1 <= index <= len(ROUTES[color]):
        raise ValueError('unknown_route_segment')
    p,q = ROUTES[color][index-1]
    length = math.dist(p,q)
    return ((p[0]-START[0],p[1]-START[1]),
            ((q[0]-p[0])/length,(q[1]-p[1])/length),length)
