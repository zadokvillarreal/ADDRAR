"""
gps_interface.py — GPS position and bearing module

In REAL mode: polls the Pi's /gps endpoint for lat/lon/track data.
In DEMO mode: simulates a moving vessel starting offset from home.

Key functions:
    record_home()           → save current position as the home waypoint
    get_position()          → returns latest GPS fix dict or None
    bearing_to_home()       → compass bearing (°) from current pos to home
    distance_to_home_m()    → straight-line distance (meters) to home
    heading_error_to_home() → signed turn error (°): + = turn right, - = turn left
"""

import math
import time
import random

import config

# ============================
# HTTP import (real mode only)
# ============================

try:
    import requests as _requests
    _requests_available = True
except ImportError:
    _requests_available = False


# ============================
# Module state
# ============================

_home_lat  = None   # Saved at mission start
_home_lon  = None

_last_fix  = None   # Most recent position dict


# ============================
# Public API
# ============================

def record_home():
    """
    Save the current GPS position as the home waypoint.
    Call once at mission start (before the vessel moves).

    Returns:
        dict with lat/lon if fix acquired, else None
    """
    global _home_lat, _home_lon

    fix = get_position()
    if fix and fix.get("valid"):
        _home_lat = fix["lat"]
        _home_lon = fix["lon"]
        return {"lat": _home_lat, "lon": _home_lon}

    return None


def get_position():
    """
    Fetch the latest GPS fix.

    Returns dict:
        {
            "valid":    bool,
            "lat":      float,      # decimal degrees
            "lon":      float,      # decimal degrees
            "track":    float,      # heading vessel is travelling (°, 0=N)
            "speed_ms": float,      # speed over ground (m/s)
            "age_sec":  float
        }
    or None on failure.
    """
    global _last_fix

    if config.DEMO_MODE:
        _last_fix = _demo_position()
    else:
        _last_fix = _fetch_gps()

    return _last_fix


def bearing_to_home():
    """
    Compass bearing from current position to home (degrees, 0=N, clockwise).
    Returns None if home not recorded or no GPS fix.
    """
    if _home_lat is None or _home_lon is None:
        return None

    fix = _last_fix
    if fix is None or not fix.get("valid"):
        return None

    return _compute_bearing(fix["lat"], fix["lon"], _home_lat, _home_lon)


def distance_to_home_m():
    """
    Haversine distance to home in meters.
    Returns None if home not recorded or no GPS fix.
    """
    if _home_lat is None or _home_lon is None:
        return None

    fix = _last_fix
    if fix is None or not fix.get("valid"):
        return None

    return _haversine_m(fix["lat"], fix["lon"], _home_lat, _home_lon)


def heading_error_to_home():
    """
    Signed heading error to home (degrees).
    Positive  → turn right (clockwise).
    Negative  → turn left  (counter-clockwise).
    Zero      → already pointed at home.

    Uses GPS track (direction of travel) as the vessel's current heading.
    Returns None if insufficient data.
    """
    fix = _last_fix
    if fix is None or not fix.get("valid"):
        return None

    bearing = bearing_to_home()
    if bearing is None:
        return None

    track = fix.get("track")
    if track is None:
        return None

    error = bearing - track
    # Normalise to [-180, +180]
    error = (error + 180) % 360 - 180
    return round(error, 1)


def home_recorded():
    return _home_lat is not None and _home_lon is not None


# ============================
# Real mode — HTTP fetch
# ============================

def _fetch_gps():
    if not _requests_available:
        return None
    try:
        resp = _requests.get(config.GPS_ENDPOINT, timeout=config.HTTP_TIMEOUT_SEC)
        resp.raise_for_status()
        data = resp.json()
        data["age_sec"] = round(time.time() - data.get("updated_at", time.time()), 3)
        return data
    except Exception:
        return None


# ============================
# Demo mode — simulation
# ============================

_demo_start    = time.time()
_demo_home_lat = 34.052235      # Simulated home
_demo_home_lon = -118.243683

# Vessel starts 80 m north-east of home
_demo_offset_lat =  0.00072     # ~80 m north
_demo_offset_lon =  0.00072     # ~80 m east

_demo_track      = 225.0        # Initially heading SW (toward home)


def _demo_position():
    """
    Simulates the vessel drifting toward home over ~60 seconds,
    with small random jitter to mimic real GPS noise.
    """
    elapsed = time.time() - _demo_start
    progress = min(elapsed / 60.0, 1.0)   # Full journey in 60 s

    lat = (_demo_home_lat + _demo_offset_lat * (1.0 - progress)
           + random.gauss(0, 0.000005))
    lon = (_demo_home_lon + _demo_offset_lon * (1.0 - progress)
           + random.gauss(0, 0.000005))

    # Track drifts toward 225° (SW) as vessel homes
    track = (_demo_track + random.gauss(0, 5.0)) % 360

    return {
        "valid":    True,
        "lat":      round(lat, 7),
        "lon":      round(lon, 7),
        "track":    round(track, 1),
        "speed_ms": round(0.4 + random.gauss(0, 0.05), 2),
        "age_sec":  0.0
    }


# ============================
# Geodesy helpers
# ============================

_EARTH_R = 6_371_000.0   # meters


def _haversine_m(lat1, lon1, lat2, lon2):
    lat1, lon1, lat2, lon2 = map(math.radians, [lat1, lon1, lat2, lon2])
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    return round(_EARTH_R * 2 * math.asin(math.sqrt(a)), 2)


def _compute_bearing(lat1, lon1, lat2, lon2):
    lat1, lon1, lat2, lon2 = map(math.radians, [lat1, lon1, lat2, lon2])
    dlon = lon2 - lon1
    x = math.sin(dlon) * math.cos(lat2)
    y = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
    bearing = math.degrees(math.atan2(x, y))
    return round(bearing % 360, 1)
