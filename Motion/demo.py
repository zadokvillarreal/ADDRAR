"""
demo.py — ADDRAR Claude Standalone Demo

Runs a complete simulated mission with no Pi connection required.
Shows all major system features:
  - Debris detection and steering
  - Load-aware basket selection (watch it shift as one side fills up)
  - Memory-biased search after losing a target
  - Progressive search urgency
  - Return-to-home with AprilTag approach
  - Docking confirmation and shutdown

Usage:
    python demo.py              # Full demo (120s mission)
    python demo.py --fast       # Condensed demo (20s mission, 5 Hz)
    python demo.py --silent     # No motor output lines (just events)
"""

import sys
import time

# ============================
# Force demo mode before any imports
# ============================

import config
config.DEMO_MODE = True

# ============================
# Fast mode: shorten mission for quick demo
# ============================

FAST_MODE   = "--fast"   in sys.argv
SILENT_MODE = "--silent" in sys.argv

if FAST_MODE:
    config.MISSION_DURATION_SEC = 5.0
    config.CONTROL_LOOP_HZ      = 5.0
    print("\n  [demo.py] FAST MODE — 5s mission, 5 Hz loop\n")

if SILENT_MODE:
    # Monkey-patch motor_interface to suppress output
    import motor_interface as _mi
    _mi._demo_print = lambda *a, **k: None

# ============================
# Now import main and run
# ============================

from vision_interface import reset_demo_state
from main import main

if __name__ == "__main__":
    reset_demo_state()

    print("\n" + "="*60)
    print("  ADDRAR Claude — DEMO")
    print("  No Pi connection required.")
    print("  Watch: steering, load balancing, search, RTH, docking")
    if FAST_MODE:
        print(f"  Mission: {config.MISSION_DURATION_SEC:.0f}s  |  Loop: {config.CONTROL_LOOP_HZ:.0f} Hz")
    else:
        print(f"  Mission: {config.MISSION_DURATION_SEC:.0f}s  |  Loop: {config.CONTROL_LOOP_HZ:.0f} Hz")
    print("  Press Ctrl+C at any time to end early.")
    print("="*60 + "\n")

    time.sleep(1.0)

    main()
