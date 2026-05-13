"""
vision_interface.py — Perception layer with real Pi HTTP + demo fallback

In REAL mode: fetches detection JSON from Pi's /detections endpoint.
In DEMO mode: realistic simulation with tracking jitter, loss, and RTH marker.

The Pi's stream.py needs the companion pi_patch/detections_endpoint.py
added to it to expose the /detections route.
"""

import random
import time
import requests

from config import (
    DEMO_MODE,
    DETECTIONS_ENDPOINT,
    HTTP_TIMEOUT_SEC,
    IMAGE_WIDTH_PX,
    IMAGE_HEIGHT_PX,
    CONFIDENCE_THRESHOLD
)


# ============================
# REAL MODE — HTTP client
# ============================

def _fetch_real_detection():
    """
    Calls Pi /detections endpoint.

    Returns:
        - dict with detected=True payload when a confirmed track is locked
        - dict with low_confidence=True when the tracker has tentative state
          (raw detections present but not yet confirmed) — the mission brain
          uses this to slow + stare instead of sweeping past
        - None on timeout / no track / no raw detections
    """
    try:
        resp = requests.get(DETECTIONS_ENDPOINT, timeout=HTTP_TIMEOUT_SEC)
        if resp.status_code != 200:
            return None

        data = resp.json()

        if data.get("detected"):
            return {
                "x_centroid":     data["x_centroid"],
                "y_centroid":     data.get("y_centroid"),
                "confidence":     data["confidence"],
                "class_name":     data.get("class_name", "unknown"),
                "tracker_active": data.get("tracker_active", False),
                "track_id":       data.get("track_id", 0),
                "coasting":       data.get("coasting", False),
                "hit_count":      data.get("hit_count", 0),
                "miss_count":     data.get("miss_count", 0),
                "track_age_sec":  data.get("track_age_sec", 0.0),
                "low_confidence": False,
            }

        # No confirmed track. Surface tentative state so main.py slows down.
        if data.get("low_confidence"):
            return {
                "x_centroid":          None,
                "y_centroid":          None,
                "confidence":          None,
                "class_name":          None,
                "track_id":            0,
                "low_confidence":      True,
                "raw_detection_count": data.get("raw_detection_count", 0),
            }

        return None

    except (requests.Timeout, requests.ConnectionError):
        return None


def _fetch_real_home_marker():
    """
    Calls Pi /detections endpoint and checks for AprilTag home marker.
    Returns home marker dict or None.
    """
    try:
        resp = requests.get(DETECTIONS_ENDPOINT, timeout=HTTP_TIMEOUT_SEC)
        if resp.status_code != 200:
            return None

        data = resp.json()
        home = data.get("home_marker")

        if not home:
            return None

        return {
            "x_centroid": home["x_centroid"],
            "confidence": home["confidence"],
            "label":      "APRILTAG"
        }

    except (requests.Timeout, requests.ConnectionError):
        return None


# ============================
# DEMO MODE — Simulation
# ============================

_demo_debris_centroid   = None
_demo_debris_confidence = None
_demo_debris_y          = None

_demo_home_active       = False
_demo_home_start_time   = None
_demo_home_centroid     = None

DEMO_DETECTION_PROB     = 0.65
DEMO_LOSS_PROB          = 0.12
DEMO_CONF_MIN           = 0.50
DEMO_CONF_MAX           = 0.92
DEMO_JITTER_PX          = 18
DEMO_CLASSES            = ["plastic_cup", "plastic_bag", "foam", "glass_bottle"]


def _demo_detect_debris():
    global _demo_debris_centroid, _demo_debris_confidence, _demo_debris_y

    # Random target loss
    if random.random() < DEMO_LOSS_PROB:
        _demo_debris_centroid   = None
        _demo_debris_confidence = None
        _demo_debris_y          = None
        return None

    # New detection
    if _demo_debris_centroid is None:
        if random.random() > DEMO_DETECTION_PROB:
            return None

        _demo_debris_centroid   = random.randint(60, IMAGE_WIDTH_PX - 60)
        _demo_debris_y          = random.randint(IMAGE_HEIGHT_PX // 3, IMAGE_HEIGHT_PX - 40)
        _demo_debris_confidence = round(random.uniform(DEMO_CONF_MIN, DEMO_CONF_MAX), 2)

    else:
        # Jitter existing track
        jitter = random.randint(-DEMO_JITTER_PX, DEMO_JITTER_PX)
        _demo_debris_centroid = max(30, min(IMAGE_WIDTH_PX - 30, _demo_debris_centroid + jitter))
        _demo_debris_y = max(
            IMAGE_HEIGHT_PX // 4,
            min(IMAGE_HEIGHT_PX - 20, _demo_debris_y + random.randint(-5, 5))
        )

    return {
        "x_centroid":    int(_demo_debris_centroid),
        "y_centroid":    int(_demo_debris_y),
        "confidence":    _demo_debris_confidence,
        "class_name":    random.choice(DEMO_CLASSES),
        "tracker_active": False
    }


def _demo_detect_home_marker():
    global _demo_home_active, _demo_home_start_time, _demo_home_centroid

    now = time.time()

    if not _demo_home_active:
        _demo_home_active     = True
        _demo_home_start_time = now
        _demo_home_centroid   = random.choice([180, IMAGE_WIDTH_PX - 180])
        return None

    elapsed = now - _demo_home_start_time

    # Tag not visible yet for first few seconds
    if elapsed < 3.5:
        return None

    # Gradually drift centroid toward image center (simulating vessel alignment)
    center_x  = IMAGE_WIDTH_PX / 2
    direction = 1 if _demo_home_centroid < center_x else -1
    step      = min(22, abs(center_x - _demo_home_centroid))
    _demo_home_centroid += direction * step

    confidence = round(min(0.95, 0.55 + elapsed * 0.06), 2)

    return {
        "x_centroid": int(_demo_home_centroid),
        "confidence": confidence,
        "label":      "APRILTAG_DEMO"
    }


# ============================
# Public Interface
# ============================

def detect_debris():
    """Returns debris detection dict or None."""
    if DEMO_MODE:
        return _demo_detect_debris()
    return _fetch_real_detection()


def detect_home_marker():
    """Returns home marker (AprilTag) detection dict or None."""
    if DEMO_MODE:
        return _demo_detect_home_marker()
    return _fetch_real_home_marker()


def reset_demo_state():
    """Reset demo simulation state — call between mission runs."""
    global _demo_debris_centroid, _demo_debris_confidence, _demo_debris_y
    global _demo_home_active, _demo_home_start_time, _demo_home_centroid

    _demo_debris_centroid   = None
    _demo_debris_confidence = None
    _demo_debris_y          = None
    _demo_home_active       = False
    _demo_home_start_time   = None
    _demo_home_centroid     = None
