"""
search_controller.py — search behavior with stop-on-loss, real arc, spiral-out

Behavior phases (driven by frames_since_debris):
    PHASE_HOLD       (1..STOP_FRAMES)          — STOP, let target re-appear
    PHASE_BIAS       (STOP_FRAMES..BIAS_END)   — sweep toward last known side
    PHASE_ARC        (BIAS_END..ARC_END)       — asymmetric L/R arc, real coverage
    PHASE_SPIRAL     (>ARC_END)                — alternating L/R with growing
                                                  intervals; stronger forward bias

Tentative state (low_confidence) resets the loss counter so we don't sweep when
the tracker is on the verge of confirming.
"""

import time
from config import (
    SEARCH_SWEEP_INTERVAL_SEC,
    SEARCH_MEMORY_BIAS_FRAMES,
)


# ============================
# Phase boundaries (in frames at CONTROL_LOOP_HZ)
# ============================

STOP_FRAMES         = 10        # ~1s stop after losing target
BIAS_END_FRAMES     = 100       # ~10s biased toward last side
ARC_END_FRAMES      = 250       # ~25s real sweep arc
# Beyond ARC_END_FRAMES → spiral-out phase

# Strengths
ARC_STRENGTH        = 0.7
BIAS_STRENGTH       = 0.55
SPIRAL_STRENGTH     = 0.75
SPIRAL_FORWARD_BIAS = 0.4       # forward strength interleaved with sweeps


class SearchController:

    def __init__(self):
        self._state               = "SEARCH_LEFT"
        self._last_switch_time    = time.time()
        self._frames_since_debris = 0
        self._last_debris_side    = None         # 'LEFT' or 'RIGHT'
        self._sweep_interval      = SEARCH_SWEEP_INTERVAL_SEC
        # Asymmetric arc: short left → long right → short left repeating
        self._arc_step            = 0
        self._arc_pattern         = [
            ("SEARCH_LEFT",  2.0),
            ("SEARCH_RIGHT", 4.0),
            ("SEARCH_LEFT",  2.0),
            ("SEARCH_RIGHT", 4.0),
        ]

    # ============================
    # Update hooks called from main.py
    # ============================

    def notify_debris_seen(self, basket_side: str):
        self._frames_since_debris = 0
        self._last_debris_side    = basket_side
        self._sweep_interval      = SEARCH_SWEEP_INTERVAL_SEC
        self._arc_step            = 0

    def notify_low_confidence(self):
        """Tracker has tentative state — don't progress the search-phase clock."""
        # Hold the counter where it is; do NOT decrement, do NOT increment.
        # main.py is creeping forward at low strength — that's the right action.
        pass

    def notify_no_debris(self):
        self._frames_since_debris += 1

    # ============================
    # Mission-mode search command
    # ============================

    def get_search_command(self):
        """
        Returns the next search command + strength based on phase.
        Caller sends: send_command(search_state, strength).
        """
        f = self._frames_since_debris

        # PHASE_HOLD: stop briefly, wait for target to re-appear
        if 0 < f <= STOP_FRAMES:
            return {
                "mode":         "SEARCH_HOLD",
                "search_state": "STOP",
                "strength":     0.0,
                "phase":        "HOLD",
                "frames_searching": f,
            }

        # PHASE_BIAS: sweep toward the side we last saw debris on
        if f <= BIAS_END_FRAMES and self._last_debris_side is not None:
            bias_state = ("SEARCH_RIGHT" if self._last_debris_side == "RIGHT"
                          else "SEARCH_LEFT")
            return {
                "mode":         "SEARCH_BIAS",
                "search_state": bias_state,
                "strength":     BIAS_STRENGTH,
                "phase":        "BIAS",
                "biased":       True,
                "frames_searching": f,
            }

        # PHASE_ARC: real asymmetric L/R arc, full sweep coverage
        if f <= ARC_END_FRAMES:
            state = self._tick_arc()
            return {
                "mode":         "SEARCH_ARC",
                "search_state": state,
                "strength":     ARC_STRENGTH,
                "phase":        "ARC",
                "frames_searching": f,
            }

        # PHASE_SPIRAL: aggressive forward + alternating sweeps to cover new water
        state, strength = self._tick_spiral()
        return {
            "mode":         "SEARCH_SPIRAL",
            "search_state": state,
            "strength":     strength,
            "phase":        "SPIRAL",
            "frames_searching": f,
        }

    # ============================
    # Return-to-home sweep (unchanged contract)
    # ============================

    def get_return_home_command(self, home_heading=0.0):
        self._tick_simple(rth=True)
        return {
            "mode":         "RETURN_TO_HOME",
            "strategy":     "HEADING_BIASED_SWEEP",
            "home_heading": home_heading,
            "search_state": self._state,
        }

    # ============================
    # Internal — phase tickers
    # ============================

    def _tick_arc(self):
        """Step through the asymmetric arc pattern."""
        now = time.time()
        state, dwell = self._arc_pattern[self._arc_step % len(self._arc_pattern)]
        if now - self._last_switch_time >= dwell:
            self._arc_step += 1
            self._last_switch_time = now
            state, _ = self._arc_pattern[self._arc_step % len(self._arc_pattern)]
        return state

    def _tick_spiral(self):
        """Alternate forward bursts with growing-interval sweeps."""
        now = time.time()
        # Step counts since spiral started: 0=forward, 1=left, 2=forward, 3=right ...
        # Use _arc_step as a generic step counter
        step  = self._arc_step
        dwell_seq = [2.0, 3.0, 4.0, 5.0, 6.0]
        dwell = dwell_seq[min(step // 2, len(dwell_seq) - 1)]
        if now - self._last_switch_time >= dwell:
            self._arc_step += 1
            self._last_switch_time = now
            step = self._arc_step

        if step % 2 == 0:
            return ("FORWARD", SPIRAL_FORWARD_BIAS)
        else:
            return ("SEARCH_RIGHT" if (step // 2) % 2 == 0 else "SEARCH_LEFT",
                    SPIRAL_STRENGTH)

    def _tick_simple(self, rth=False):
        now = time.time()
        if now - self._last_switch_time >= self._sweep_interval:
            if rth:
                self._state = ("HOME_SWEEP_RIGHT" if self._state != "HOME_SWEEP_RIGHT"
                               else "HOME_SWEEP_LEFT")
            else:
                self._state = ("SEARCH_RIGHT" if self._state == "SEARCH_LEFT"
                               else "SEARCH_LEFT")
            self._last_switch_time = now

    def get_status(self):
        return {
            "search_state":       self._state,
            "sweep_interval_sec": round(self._sweep_interval, 2),
            "frames_no_debris":   self._frames_since_debris,
            "last_debris_side":   self._last_debris_side,
        }
