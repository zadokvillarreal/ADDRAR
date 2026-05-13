"""
motor_interface.py — Motor command output layer

Translates high-level steering commands into serial packets
sent to the ESP32 / Arduino motor controller.

In DEMO mode: prints formatted commands to console instead of serial.
In REAL mode: opens the serial port defined in config and writes packets.

Command packet format (ASCII over UART):
    CMD,STRENGTH\n
    e.g. "STEER_LEFT,0.720\n"

Supported commands:
    FORWARD       — drive straight ahead
    STEER_LEFT    — turn left (strength 0.0–1.0)
    STEER_RIGHT   — turn right (strength 0.0–1.0)
    STOP          — full stop
    REVERSE       — reverse (short burst, used for docking correction)
"""

import time
from config import DEMO_MODE, SERIAL_PORT, SERIAL_BAUD


# ============================
# Serial Setup (Real Mode)
# ============================

_serial_conn = None


def _init_serial():
    global _serial_conn
    try:
        import serial
        _serial_conn = serial.Serial(SERIAL_PORT, SERIAL_BAUD, timeout=1)
        time.sleep(2.0)     # Allow Arduino/ESP32 to reset after serial open
        print(f"[MOTOR] Serial connected: {SERIAL_PORT} @ {SERIAL_BAUD} baud")
    except Exception as e:
        print(f"[MOTOR] Serial init failed: {e}")
        _serial_conn = None


# ============================
# Command alias translation
# Higher-level controllers emit SEARCH_LEFT, HOME_SWEEP_LEFT, etc. The ESP32
# firmware knows: FORWARD, STEER_LEFT, STEER_RIGHT, TURN_HARD_LEFT,
# TURN_HARD_RIGHT, STOP, REVERSE. Translate aliases here so callers don't have
# to know firmware vocabulary.
# ============================

_COMMAND_ALIASES = {
    "SEARCH_LEFT":      "STEER_LEFT",
    "SEARCH_RIGHT":     "STEER_RIGHT",
    "HOME_SWEEP_LEFT":  "STEER_LEFT",
    "HOME_SWEEP_RIGHT": "STEER_RIGHT",
}

_VALID_FIRMWARE_CMDS = {
    "FORWARD", "STEER_LEFT", "STEER_RIGHT",
    "TURN_HARD_LEFT", "TURN_HARD_RIGHT",
    "STOP", "REVERSE",
}


def _translate(command: str) -> str:
    return _COMMAND_ALIASES.get(command, command)


# ============================
# Command Formatting
# ============================

def _format_packet(command: str, strength: float) -> bytes:
    """Formats a command packet as ASCII bytes."""
    strength = round(max(0.0, min(strength, 1.0)), 3)
    return f"{command},{strength:.3f}\n".encode("utf-8")


# ============================
# Public Interface
# ============================

def initialize():
    """
    Call once at startup.
    In REAL mode: opens the serial port.
    In DEMO mode: no-op.
    """
    if not DEMO_MODE:
        _init_serial()
    else:
        print("[MOTOR] Demo mode — serial output disabled, commands will be printed.")


def send_command(command: str, strength: float = 0.0):
    """
    Send a motor command.

    Args:
        command (str): FORWARD, STEER_LEFT, STEER_RIGHT, TURN_HARD_LEFT,
                       TURN_HARD_RIGHT, STOP, REVERSE — or any alias
                       (SEARCH_LEFT/RIGHT, HOME_SWEEP_LEFT/RIGHT) which is
                       translated to STEER_LEFT/RIGHT here.
        strength (float): 0.0–1.0 — intensity of the command
    """
    fw_command = _translate(command)
    packet     = _format_packet(fw_command, strength)

    if DEMO_MODE:
        _demo_print(command, strength)
        return

    if _serial_conn is None or not _serial_conn.is_open:
        print(f"[MOTOR] Serial not open — dropped: {packet.decode().strip()}")
        return

    if fw_command not in _VALID_FIRMWARE_CMDS:
        print(f"[MOTOR] Unknown command '{command}' (translated '{fw_command}') — dropped")
        return

    try:
        _serial_conn.write(packet)
    except Exception as e:
        print(f"[MOTOR] Write error: {e}")


def send_stop():
    """Emergency stop — bypasses strength calculation."""
    send_command("STOP", 0.0)


def close():
    """Cleanly close the serial connection."""
    global _serial_conn
    if _serial_conn and _serial_conn.is_open:
        send_stop()
        time.sleep(0.1)
        _serial_conn.close()
        print("[MOTOR] Serial closed.")


# ============================
# Demo output formatting
# ============================

_CMD_SYMBOLS = {
    "FORWARD":         "↑",
    "STEER_LEFT":      "←",
    "STEER_RIGHT":     "→",
    "TURN_HARD_LEFT":  "⇐",
    "TURN_HARD_RIGHT": "⇒",
    "STOP":            "■",
    "REVERSE":         "↓",
    "SEARCH_LEFT":     "←*",
    "SEARCH_RIGHT":    "→*",
    "HOME_SWEEP_LEFT":  "←H",
    "HOME_SWEEP_RIGHT": "→H",
}


def _demo_print(command: str, strength: float):
    symbol = _CMD_SYMBOLS.get(command, "?")
    bar    = _strength_bar(strength)
    print(f"  [MOTOR] {symbol}  {command:<14} strength={strength:.3f}  {bar}")


def _strength_bar(strength: float, width: int = 20) -> str:
    filled = int(strength * width)
    return f"[{'█' * filled}{'░' * (width - filled)}]"
