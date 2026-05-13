"""
main.py — ADDRAR Claude Mission Orchestrator

Full mission control loop connecting all subsystems:
  - Vision: real Pi HTTP or demo simulation
  - Steering: load-aware, confidence-weighted, Y-scaled
  - Motors: serial output to ESP32 or demo print
  - Load tracking: debris balance estimation
  - Search: memory-biased sweep with progressive urgency
  - GPS: records home position at start; guides RTH until AprilTag visible
  - AprilTag: real home marker detection — final dock alignment
  - Telemetry: structured logging to console + file

Mission states:
    MISSION         → detect and collect debris
    RETURN_TO_HOME  → GPS-guided navigation toward home, then AprilTag dock
    DOCKED          → aligned and stable — trigger shutdown

RTH behaviour (layered):
    1. GPS available + far from home  → steer by GPS bearing
    2. GPS available + near home      → slow forward, scan for AprilTag
    3. AprilTag visible (any range)   → hand off to vision steering + dock
    4. No GPS and no AprilTag         → fall back to heading-biased sweep

Run:
    python main.py           # Uses DEMO_MODE from config.py
    python main.py --real    # Force real Pi connection (set DEMO_MODE=False)
    python main.py --demo    # Force demo mode
"""

import time
import sys

# ============================
# Mode override from CLI args
# ============================

import config

if "--real" in sys.argv:
    config.DEMO_MODE = False
elif "--demo" in sys.argv:
    config.DEMO_MODE = True

# ============================
# Subsystem imports
# ============================

from vision_interface    import detect_debris, detect_home_marker, reset_demo_state
from steering_controller import compute_steering_command, reset_state as reset_steering_state
from search_controller   import SearchController
from load_estimator      import LoadEstimator
from motor_interface     import initialize as motor_init, send_command, send_stop, close as motor_close
from telemetry           import init_logging, close_logging, log_event, log_warn, log_error
import gps_interface
from config              import (
    CONTROL_LOOP_HZ,
    MISSION_DURATION_SEC,
    DOCK_CENTER_TOL_PX,
    DOCK_CONFIDENCE_MIN,
    DOCK_STABLE_FRAMES,
    IMAGE_WIDTH_PX,
    GPS_VISION_HANDOFF_M,
    GPS_FORWARD_TOL_DEG,
    GPS_MIN_SPEED_MS,
    GPS_MAX_AGE_SEC,
    DEMO_MODE
)


# ============================
# Mission parameters
# ============================

_LOOP_INTERVAL_SEC = 1.0 / CONTROL_LOOP_HZ


def main():
    init_logging()
    motor_init()

    search     = SearchController()
    load       = LoadEstimator()

    # Record home GPS position before the vessel moves
    home_gps = gps_interface.record_home()

    home_base  = {
        "start_time":      time.time(),
        "initial_heading": 0.0,
        "gps":             home_gps     # lat/lon or None if no fix at start
    }

    mode               = "MISSION"
    docked_frame_count = 0
    _last_track_id     = 0     # used to reset PD state when target lock changes

    log_event("SYSTEM_INIT", {
        "demo_mode":          DEMO_MODE,
        "control_hz":         CONTROL_LOOP_HZ,
        "mission_duration_s": MISSION_DURATION_SEC,
        "loop_interval_ms":   round(_LOOP_INTERVAL_SEC * 1000, 1),
        "home_gps":           home_gps
    })

    print(f"\n{'='*60}")
    print(f"  ADDRAR Claude  —  {'DEMO' if DEMO_MODE else 'LIVE'} MODE")
    print(f"  Mission duration: {MISSION_DURATION_SEC:.0f}s   Control: {CONTROL_LOOP_HZ:.0f} Hz")
    print(f"{'='*60}\n")

    try:
        while True:
            loop_start  = time.time()
            runtime_sec = loop_start - home_base["start_time"]

            # ============================
            # Mission timeout → RTH
            # ============================
            if mode == "MISSION" and runtime_sec >= MISSION_DURATION_SEC:
                mode = "RETURN_TO_HOME"
                send_stop()
                log_event("MISSION_TIMEOUT", {
                    "runtime_sec":    round(runtime_sec, 1),
                    "debris_left":    load.left_count,
                    "debris_right":   load.right_count,
                    "load_imbalance": load.get_imbalance()
                })

            # ============================
            # RETURN TO HOME
            # ============================
            if mode == "RETURN_TO_HOME":

                # Always try vision first — AprilTag overrides GPS at any range
                home_det = detect_home_marker()

                if home_det:
                    # ── Vision lock: steer by AprilTag centroid ──────────────
                    cx           = home_det["x_centroid"]
                    conf         = home_det["confidence"]
                    image_center = IMAGE_WIDTH_PX / 2
                    error_px     = abs(cx - image_center)

                    if error_px < DOCK_CENTER_TOL_PX and conf >= DOCK_CONFIDENCE_MIN:
                        docked_frame_count += 1
                        log_event("DOCKING_ALIGNMENT", {
                            "error_px":     round(error_px, 1),
                            "confidence":   conf,
                            "stable_count": docked_frame_count,
                            "need":         DOCK_STABLE_FRAMES
                        })
                    else:
                        docked_frame_count = 0

                    # ── DOCKED ───────────────────────────────────────────────
                    if docked_frame_count >= DOCK_STABLE_FRAMES:
                        send_stop()
                        log_event("DOCKED_SUCCESS", {
                            "runtime_sec":  round(runtime_sec, 1),
                            "load_summary": load.summary()
                        })
                        log_event("SYSTEM_SHUTDOWN", {"reason": "Docking complete"})
                        _print_mission_summary(runtime_sec, load)
                        break

                    # Steer toward home marker using vision
                    steer = compute_steering_command(cx, confidence=conf)
                    send_command(steer["command"], steer["steering_strength"])
                    log_event("HOME_MARKER_LOCK", {
                        "command":   steer["command"],
                        "error_px":  steer["error_px"],
                        "conf":      conf
                    })

                else:
                    # ── No AprilTag — try GPS navigation ─────────────────────
                    docked_frame_count = 0
                    gps_cmd = _gps_rth_command()

                    if gps_cmd:
                        send_command(gps_cmd["command"], gps_cmd["strength"])
                        log_event("RTH_GPS", gps_cmd)
                    else:
                        # ── Fallback: heading-biased sweep ───────────────────
                        rth_cmd = search.get_return_home_command(home_base["initial_heading"])
                        send_command(rth_cmd["search_state"].replace("HOME_", ""), 0.4)
                        log_event("RTH_SWEEP", rth_cmd)

                _sleep_to_next(loop_start)
                continue

            # ============================
            # NORMAL MISSION — detect + collect
            # ============================
            detection = detect_debris()

            if detection and not detection.get("low_confidence"):
                cx        = detection["x_centroid"]
                cy        = detection.get("y_centroid")
                conf      = detection["confidence"]
                track_id  = detection.get("track_id", 0)

                # Reset PD state when the locked target changes
                if track_id != _last_track_id:
                    reset_steering_state()
                    _last_track_id = track_id

                steer = compute_steering_command(
                    x_centroid=cx,
                    y_centroid=cy,
                    confidence=conf,
                    load_bias_factor=load.get_bias_factor()
                )

                send_command(steer["command"], steer["steering_strength"])

                # Notify search controller so it remembers this side
                search.notify_debris_seen(steer["target_basket"])

                log_event("STEERING_TO_DEBRIS", {
                    "command":     steer["command"],
                    "strength":    steer["steering_strength"],
                    "class":       detection.get("class_name"),
                    "conf":        conf,
                    "basket":      steer["target_basket"],
                    "error_px":    steer["error_px"],
                    "error_norm":  steer["error_norm"],
                    "track_id":    track_id,
                    "coasting":    detection.get("coasting", False),
                    "track_age":   detection.get("track_age_sec", 0.0),
                })

            elif detection and detection.get("low_confidence"):
                # Tracker has tentative state — something flickered. Slow down +
                # creep so the tracker can confirm instead of running past it.
                send_command("FORWARD", 0.18)
                search.notify_low_confidence()
                log_event("LOW_CONFIDENCE_HOLD", {
                    "raw_count": detection.get("raw_detection_count", 0),
                })

            else:
                search.notify_no_debris()
                # Reset PD when target is fully lost so we don't carry stale derror
                if _last_track_id != 0:
                    reset_steering_state()
                    _last_track_id = 0
                search_cmd = search.get_search_command()
                state      = search_cmd["search_state"]
                strength   = search_cmd.get("strength", 0.7)
                send_command(state, strength)
                log_event("SEARCH_MODE", search.get_status())

            _sleep_to_next(loop_start)

    except KeyboardInterrupt:
        send_stop()
        runtime_sec = time.time() - home_base["start_time"]
        log_event("SYSTEM_SHUTDOWN_MANUAL", {
            "runtime_sec": round(runtime_sec, 1),
            "final_mode":  mode,
            "load_summary": load.summary()
        })
        _print_mission_summary(runtime_sec, load)

    finally:
        motor_close()
        close_logging()


# ============================
# Helpers
# ============================

def _gps_rth_command():
    """
    Compute a motor command using GPS bearing toward home.

    Returns dict {command, strength, ...} or None if GPS unavailable/unreliable.

    Logic:
        - If distance < GPS_VISION_HANDOFF_M  → creep FORWARD (scan for AprilTag)
        - If heading error > GPS_FORWARD_TOL_DEG right → SEARCH_RIGHT
        - If heading error > GPS_FORWARD_TOL_DEG left  → SEARCH_LEFT
        - Otherwise                                     → FORWARD toward home
    """
    fix = gps_interface.get_position()
    if fix is None or not fix.get("valid"):
        return None
    if fix.get("age_sec", 99) > GPS_MAX_AGE_SEC:
        return None

    dist_m = gps_interface.distance_to_home_m()
    if dist_m is None:
        return None

    # Within handoff range — creep forward; AprilTag should appear soon
    if dist_m < GPS_VISION_HANDOFF_M:
        return {
            "command":    "FORWARD",
            "strength":   0.25,
            "dist_m":     dist_m,
            "strategy":   "GPS_NEAR_CREEP"
        }

    # GPS track unreliable at low speed — can't compute heading error
    speed = fix.get("speed_ms") or 0.0
    if speed < GPS_MIN_SPEED_MS:
        return None

    herr = gps_interface.heading_error_to_home()
    if herr is None:
        return None

    if herr > GPS_FORWARD_TOL_DEG:
        cmd = "SEARCH_RIGHT"
    elif herr < -GPS_FORWARD_TOL_DEG:
        cmd = "SEARCH_LEFT"
    else:
        cmd = "FORWARD"

    return {
        "command":     cmd,
        "strength":    0.4,
        "dist_m":      dist_m,
        "heading_err": herr,
        "strategy":    "GPS_BEARING"
    }


def _sleep_to_next(loop_start: float):
    elapsed = time.time() - loop_start
    sleep_t = max(0.0, _LOOP_INTERVAL_SEC - elapsed)
    if sleep_t > 0:
        time.sleep(sleep_t)


def _print_mission_summary(runtime_sec: float, load: LoadEstimator):
    counts = load.get_counts()
    total  = counts["left"] + counts["right"]
    print(f"\n{'='*60}")
    print(f"  MISSION SUMMARY")
    print(f"  Runtime   : {runtime_sec:.1f}s")
    print(f"  Debris    : {total} total  (L={counts['left']}  R={counts['right']})")
    print(f"  Imbalance : {load.get_imbalance():+d}  bias={load.get_bias_factor():.3f}")
    print(f"  Balanced  : {'YES' if load.is_balanced() else 'NO'}")
    print(f"{'='*60}\n")


if __name__ == "__main__":
    main()
