"""
steering_controller.py — PD steering with symmetric normalization

Computes a high-level motor command from a debris centroid.

Improvements over v2:
  - Proportional + derivative control (damps oscillation around target)
  - Symmetric error normalization (turn authority equal both directions)
  - Flipped Y-axis ramp (slow + precise on close targets, fast on far ones)
  - Hard-turn signal when |error| exceeds HARD_TURN_FRAC (firmware honors via
    TURN_HARD_LEFT / TURN_HARD_RIGHT for tighter pivot without reverse)
  - Confidence weighting kept (low-conf detections soften commands)
"""

import time
from config import (
    STEERING_TOLERANCE_PX,
    IMAGE_WIDTH_PX,
    IMAGE_HEIGHT_PX,
)
from basket_selection import select_best_basket


# ============================
# PD gains + thresholds
# ============================

KP = 1.0           # proportional gain on normalized error
KD = 0.6           # derivative gain on d(error_norm)/dt
HARD_TURN_FRAC = 0.33   # |error_norm| > this triggers HARD turn command

# Y-axis ramp (flipped): far = full strength, close = dialed back for clean scoop
Y_FAR_STRENGTH   = 1.0
Y_CLOSE_STRENGTH = 0.45


# ============================
# State for derivative term
# ============================

_prev_error_norm = 0.0
_prev_time       = None


def reset_state():
    """Call this when target lock changes (new track, mission reset)."""
    global _prev_error_norm, _prev_time
    _prev_error_norm = 0.0
    _prev_time       = None


def compute_steering_command(x_centroid, y_centroid=None, confidence=None,
                             load_bias_factor=0.0):
    """
    Compute a steering command from a detected debris centroid.

    Returns dict with:
        command:           FORWARD | STEER_LEFT | STEER_RIGHT | TURN_HARD_LEFT | TURN_HARD_RIGHT
        steering_strength: 0.0–1.0
        plus debug fields
    """
    global _prev_error_norm, _prev_time

    # Pick basket (load-bias soft nudge)
    target_ref_x, basket_side = select_best_basket(x_centroid, load_bias_factor)
    error_px = x_centroid - target_ref_x

    # Symmetric normalization: error / half-frame-width gives [-1, 1]
    half_w = IMAGE_WIDTH_PX / 2.0
    error_norm = max(-1.0, min(1.0, error_px / half_w))

    # PD term
    now = time.time()
    if _prev_time is None:
        derror = 0.0
    else:
        dt = max(1e-3, now - _prev_time)
        derror = (error_norm - _prev_error_norm) / dt
    _prev_error_norm = error_norm
    _prev_time       = now

    pd_signal = KP * error_norm + KD * derror      # signed: + = right, - = left
    abs_pd    = min(1.0, abs(pd_signal))

    # ============================
    # Direction + hard-turn classification
    # ============================
    if abs(error_px) < STEERING_TOLERANCE_PX:
        command  = "FORWARD"
        strength = 0.0
    elif abs(error_norm) >= HARD_TURN_FRAC:
        command  = "TURN_HARD_RIGHT" if pd_signal > 0 else "TURN_HARD_LEFT"
        strength = abs_pd
    else:
        command  = "STEER_RIGHT" if pd_signal > 0 else "STEER_LEFT"
        strength = abs_pd

    # ============================
    # Y-axis ramp (FLIPPED): far targets need full power, close need finesse
    # ============================
    if y_centroid is not None:
        proximity = max(0.0, min(1.0, y_centroid / IMAGE_HEIGHT_PX))  # 0=top/far, 1=bottom/close
        # Linear lerp: far (proximity 0) → Y_FAR_STRENGTH; close (proximity 1) → Y_CLOSE_STRENGTH
        y_scale = Y_FAR_STRENGTH + (Y_CLOSE_STRENGTH - Y_FAR_STRENGTH) * proximity
        strength *= y_scale

    # ============================
    # Confidence weighting
    # ============================
    if confidence is not None:
        conf_scale = max(0.5, min(confidence, 1.0))
        strength  *= conf_scale

    strength = round(min(strength, 1.0), 3)

    return {
        "command":           command,
        "steering_strength": strength,
        "error_px":          round(error_px, 2),
        "error_norm":        round(error_norm, 3),
        "derror":            round(derror, 3),
        "pd_signal":         round(pd_signal, 3),
        "target_basket":     basket_side,
        "target_ref_px":     round(target_ref_x, 2),
        "x_centroid_px":     round(x_centroid, 2),
        "y_centroid_px":     round(y_centroid, 2) if y_centroid is not None else None,
        "confidence":        confidence,
        "load_bias_factor":  round(load_bias_factor, 3),
    }
