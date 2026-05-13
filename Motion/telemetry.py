"""
telemetry.py — Structured event logging

Logs to both console and file (if LOG_TO_FILE is True in config).
Format is structured for readability and future LoRa/ESP32 serialization.

Severity levels: DEBUG, INFO, WARN, ERROR
"""

import time
import os
import json
from config import LOG_TO_FILE, LOG_PATH


# ============================
# Init
# ============================

_SYSTEM_START_TIME = time.time()
_log_file          = None


def init_logging():
    """Call once at startup to open the log file."""
    global _log_file
    if not LOG_TO_FILE:
        return

    os.makedirs(os.path.dirname(LOG_PATH), exist_ok=True)

    try:
        _log_file = open(LOG_PATH, "a", buffering=1)   # Line-buffered
        session_header = f"\n{'='*60}\n  ADDRAR SESSION START — {time.strftime('%Y-%m-%d %H:%M:%S')}\n{'='*60}\n"
        _log_file.write(session_header)
    except OSError as e:
        print(f"[TELEMETRY] Could not open log file: {e}")
        _log_file = None


def close_logging():
    global _log_file
    if _log_file:
        _log_file.write(f"  SESSION END — {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        _log_file.close()
        _log_file = None


# ============================
# Core logger
# ============================

def log_event(event_type: str, payload: dict, severity: str = "INFO"):
    """
    Log a system event.

    Args:
        event_type (str): Short uppercase identifier e.g. 'DEBRIS_DETECTED'
        payload (dict):   Event data
        severity (str):   DEBUG | INFO | WARN | ERROR
    """
    wall_ts     = time.strftime("%Y-%m-%d %H:%M:%S")
    runtime_sec = round(time.time() - _SYSTEM_START_TIME, 2)

    # Console output
    _console_print(wall_ts, runtime_sec, severity, event_type, payload)

    # File output
    if _log_file:
        record = {
            "timestamp":   wall_ts,
            "runtime_sec": runtime_sec,
            "severity":    severity,
            "event":       event_type,
            "payload":     payload
        }
        try:
            _log_file.write(json.dumps(record) + "\n")
        except OSError:
            pass


# ============================
# Severity shortcuts
# ============================

def log_info(event_type, payload):
    log_event(event_type, payload, "INFO")

def log_warn(event_type, payload):
    log_event(event_type, payload, "WARN")

def log_error(event_type, payload):
    log_event(event_type, payload, "ERROR")

def log_debug(event_type, payload):
    log_event(event_type, payload, "DEBUG")


# ============================
# Console formatting
# ============================

_SEVERITY_COLORS = {
    "DEBUG": "\033[90m",    # Dark gray
    "INFO":  "\033[0m",     # Default
    "WARN":  "\033[33m",    # Yellow
    "ERROR": "\033[31m",    # Red
}
_RESET = "\033[0m"

_SEVERITY_ICONS = {
    "DEBUG": "·",
    "INFO":  "●",
    "WARN":  "▲",
    "ERROR": "✖"
}


def _console_print(wall_ts, runtime_sec, severity, event_type, payload):
    color  = _SEVERITY_COLORS.get(severity, "")
    icon   = _SEVERITY_ICONS.get(severity, "●")
    prefix = f"{color}[+{runtime_sec:>7.2f}s | {icon} {severity:<5}]{_RESET}"

    if isinstance(payload, dict):
        payload_str = "  ".join(f"{k}={v}" for k, v in payload.items())
    else:
        payload_str = str(payload)

    print(f"{prefix}  {event_type}: {payload_str}")
