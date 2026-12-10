"""Compatibility import: existing PC UIs share the final Raspberry Pi transport.
Only the implementation moved; the UI still schedules its own polling/heartbeat.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'raspberry_pi'))
from quadralearn_client.robot_link import (  # noqa: E402,F401
    RobotLink, list_ports, time, MAX_LINE_BYTES, REPLY_TIMEOUT_S,
)
