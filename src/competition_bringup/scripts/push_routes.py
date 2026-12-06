"""Official arena coordinates and teammate push segments."""
START = (-2.40, -1.40)
HALF = 0.09                  # cube half size
FRONT = 0.2375               # base centre -> pusher face
CONTACT = HALF + FRONT       # robot centre - cube centre at contact
MAX_V, MAX_W = 0.30, 1.0     # node-side command limits

# colour: (camera/class name, zone centre,
#          [(cube start, cube end, approach distance, nav2 waypoints, mode), ...])
# mode: False -> Nav2 to the approach pose
#       'ara' -> Nav2 through the waypoints only (last = open staging pose),
#                then a short own move to the approach pose
#       True  -> own move to the approach pose
#       list  -> own moves through these points, then to the approach pose
ROUTES = {
    'green': ('green', (2.35, 0.0), [
        ((-1.60, 0.00), (2.35, -0.10), 0.70, [], False)]),
    'red': ('red', (2.35, 1.2), [
        ((-1.60, 1.20), (-0.40, -0.05), 0.55, [(-2.30, 0.55, 90), (-2.35, 1.40, 90)], 'ara'),
        ((-0.40, -0.05), (1.60, -0.10), 0.60, [], True),
        ((1.60, -0.10), (2.35, 1.20), 0.55, [], [(1.10, -0.10)])]),
    'blue': ('blue', (2.35, -1.2), [
        ((-1.60, -1.20), (-0.45, -0.05), 0.55, [(-2.30, -0.55, -90), (-2.35, -1.40, -90)], 'ara'),
        ((-0.45, -0.05), (1.60, -0.40), 0.60, [], True),
        ((1.60, -0.40), (2.35, -1.20), 0.50, [], False)]),
}
