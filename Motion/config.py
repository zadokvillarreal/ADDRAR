"""
config.py — ADDRAR Claude unified configuration

Single source of truth for all constants across the mission system.
Toggle DEMO_MODE here to switch between Pi-connected and standalone demo.
"""

# ============================
# Runtime Mode
# ============================

DEMO_MODE = True                # Set False when running connected to Pi
PI_BASE_URL = "http://zvpi.local:5000"
DETECTIONS_ENDPOINT = f"{PI_BASE_URL}/detections"
TELEMETRY_ENDPOINT  = "http://zvpi.local:5050/telemetry"
GPS_ENDPOINT        = f"{PI_BASE_URL}/gps"
HTTP_TIMEOUT_SEC    = 0.5       # Max wait for Pi response per frame


# ============================
# GPS / Return-to-Home
# ============================

# Switch from GPS-guided steering to vision-only once within this distance (meters)
GPS_VISION_HANDOFF_M   = 8.0

# Heading error (°) below which GPS says vessel is aimed at home → go FORWARD
GPS_FORWARD_TOL_DEG    = 15.0

# Minimum speed (m/s) for GPS track heading to be considered reliable
GPS_MIN_SPEED_MS       = 0.05

# If GPS age exceeds this, treat as no fix and fall back to sweep
GPS_MAX_AGE_SEC        = 2.0


# ============================
# Camera / Image Space
# ============================

IMAGE_WIDTH_PX  = 640
IMAGE_HEIGHT_PX = 480


# ============================
# Vessel Geometry
# ============================

VESSEL_WIDTH_IN  = 49.9
BASKET_OFFSET_IN = 15.5

# Derived: basket x-offset in pixels from image center
BASKET_OFFSET_PX = (BASKET_OFFSET_IN / VESSEL_WIDTH_IN) * IMAGE_WIDTH_PX


# ============================
# Steering
# ============================

STEERING_TOLERANCE_PX = 30         # Deadband — FORWARD within this range
LOAD_BIAS_WEIGHT      = 0.15       # How aggressively imbalance shifts basket preference (0–1)


# ============================
# Control Loop
# ============================

CONTROL_LOOP_HZ      = 10.0        # Target loop frequency
MISSION_DURATION_SEC = 120.0       # Time before auto RTH (2 min)


# ============================
# Detection / Confidence
# ============================

CONFIDENCE_THRESHOLD = 0.45        # Matches Pi production stream.py


# ============================
# Docking
# ============================

DOCK_CENTER_TOL_PX   = 25          # Pixel tolerance for aligned dock
DOCK_CONFIDENCE_MIN  = 0.80        # Min AprilTag confidence to count as locked
DOCK_STABLE_FRAMES   = 5           # Consecutive aligned frames before confirming dock


# ============================
# Motor Serial Output
# ============================

SERIAL_PORT = "/dev/ttyUSB0"       # Update to match your ESP32/Arduino port
SERIAL_BAUD = 115200


# ============================
# Search Behavior
# ============================

SEARCH_SWEEP_INTERVAL_SEC  = 4.0   # Used for RTH sweep only
SEARCH_MEMORY_BIAS_FRAMES  = 100   # Frames to bias toward last known debris side (~10s @ 10Hz)


# ============================
# Logging
# ============================

LOG_TO_FILE = True
LOG_PATH    = "logs/addrar_mission.log"
