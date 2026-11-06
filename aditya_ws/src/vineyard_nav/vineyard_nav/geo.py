"""GPS lat/lon <-> local metres (ENU: x = east, y = north).

Same projection as gps_waypoints.geo and vineyard_sim.geo; a copy, so that the robot does not
need the simulator installed.
"""
import math

EARTH_RADIUS = 6378137.0  # m (WGS-84 equatorial radius)


def to_local(lat, lon, lat0, lon0):
    """Equirectangular projection around (lat0, lon0): accurate to mm over a few hundred metres."""
    x = math.radians(lon - lon0) * EARTH_RADIUS * math.cos(math.radians(lat0))
    y = math.radians(lat - lat0) * EARTH_RADIUS
    return x, y


def to_latlon(x, y, lat0, lon0):
    """Inverse of to_local."""
    lat = lat0 + math.degrees(y / EARTH_RADIUS)
    lon = lon0 + math.degrees(x / (EARTH_RADIUS * math.cos(math.radians(lat0))))
    return lat, lon


def wrap(angle):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))
