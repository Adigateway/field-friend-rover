"""Small geodesy helpers: GPS lat/lon <-> local metres (ENU: x = east, y = north)."""
import json
import math
import os

EARTH_RADIUS = 6378137.0  # m (WGS-84 equatorial radius)

WAYPOINT_DIR = '/root/aditya_ws/waypoints'


def to_local(lat, lon, lat0, lon0):
    """Equirectangular projection around (lat0, lon0) – accurate to mm over a few hundred metres."""
    x = math.radians(lon - lon0) * EARTH_RADIUS * math.cos(math.radians(lat0))
    y = math.radians(lat - lat0) * EARTH_RADIUS
    return x, y


def wrap(angle):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def waypoint_path(name):
    """'square' -> /root/aditya_ws/waypoints/square.json (absolute paths are kept as given)."""
    if os.path.isabs(name):
        return name
    if not name.endswith('.json'):
        name += '.json'
    return os.path.join(WAYPOINT_DIR, name)


def load_waypoints(name):
    with open(waypoint_path(name)) as f:
        return json.load(f)['waypoints']


def save_waypoints(name, waypoints):
    path = waypoint_path(name)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        json.dump({'waypoints': waypoints}, f, indent=2)
    return path
