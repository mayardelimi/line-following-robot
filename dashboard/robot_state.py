"""ROS-free, thread-safe store behind the dashboard: latest values, message rates and history.

The ROS thread writes (update / sample / set_publishers), Streamlit reads (snapshot).
"""
import json
import math
import threading
import time
from collections import deque

import numpy as np

# a value older than this (seconds) is treated as "not there any more"
STALE_AFTER = {'odom': 1.0, 'cmd': 1.0, 'status': 2.0, 'overlay': 2.0, 'camera': 2.0}
RATE_WINDOW_S = 2.0
SAMPLE_HZ = 10
HISTORY_SECONDS = 600

COLUMNS = ('t', 'speed', 'cmd_speed', 'turn_rate', 'cmd_turn_rate', 'line_error', 'x', 'y')


class RobotState:
    def __init__(self, history_seconds=HISTORY_SECONDS, sample_hz=SAMPLE_HZ, clock=time.monotonic):
        self._clock = clock
        self._lock = threading.Lock()
        self._values = {}                                   # source -> (value, stamp)
        self._arrivals = {name: deque() for name in STALE_AFTER}
        self._history = deque(maxlen=int(history_seconds * sample_hz))
        self._publishers = {}                               # source -> [node names]

    # ------------------------------------------------------------------ writing
    def update(self, source, value):
        now = self._clock()
        with self._lock:
            self._values[source] = (value, now)
            arrivals = self._arrivals[source]
            arrivals.append(now)
            while arrivals and now - arrivals[0] > RATE_WINDOW_S:
                arrivals.popleft()

    def sample(self):
        """Append one history row from whatever is fresh right now (missing values stay None)."""
        now = self._clock()
        with self._lock:
            odom = self._fresh('odom', now) or {}
            cmd = self._fresh('cmd', now) or {}
            status = self._fresh('status', now) or {}
            if not (odom or cmd or status):
                return
            self._history.append((
                now,
                odom.get('speed'), cmd.get('speed'),
                odom.get('turn_rate'), cmd.get('turn_rate'),
                status.get('line_error'),
                odom.get('x'), odom.get('y'),
            ))

    def set_publishers(self, publishers):
        with self._lock:
            self._publishers = {k: list(v) for k, v in publishers.items()}

    def clear_history(self):
        with self._lock:
            self._history.clear()

    # ------------------------------------------------------------------ reading
    def snapshot(self, window_s=60.0):
        """A consistent copy of everything the page needs. History times become seconds before now."""
        now = self._clock()
        with self._lock:
            sources = {}
            for name in STALE_AFTER:
                stamp = self._values[name][1] if name in self._values else None
                sources[name] = {
                    'value': self._fresh(name, now),
                    'age': None if stamp is None else now - stamp,
                    'rate': self._rate(name, now),
                    'publishers': list(self._publishers.get(name, [])),
                }
            history = [(row[0] - now,) + row[1:] for row in self._history if now - row[0] <= window_s]
        return {'sources': sources, 'history': history}

    def _fresh(self, source, now):
        if source not in self._values:
            return None
        value, stamp = self._values[source]
        return value if now - stamp <= STALE_AFTER[source] else None

    def _rate(self, source, now):
        recent = [t for t in self._arrivals[source] if now - t <= RATE_WINDOW_S]
        if len(recent) < 2 or recent[-1] <= recent[0]:
            return 0.0
        return (len(recent) - 1) / (recent[-1] - recent[0])


def parse_status(data):
    """controller/status JSON -> dict, or None if it is not a usable record."""
    try:
        status = json.loads(data)
    except (ValueError, TypeError):
        return None
    if not isinstance(status, dict):
        return None
    error = status.get('line_error')
    if not isinstance(error, (int, float)) or not math.isfinite(error):
        status['line_error'] = None
    return status


def image_to_rgb(data, height, width, step, encoding):
    """sensor_msgs/Image fields -> RGB (or grayscale) uint8 array, without cv_bridge."""
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(encoding)
    if channels is None:
        raise ValueError(f'unsupported image encoding: {encoding}')
    rows = np.frombuffer(data, dtype=np.uint8, count=height * step).reshape(height, step)
    pixels = rows[:, :width * channels]                     # drop row padding
    if channels == 1:
        return pixels.copy()
    image = pixels.reshape(height, width, channels)[:, :, :3]
    return image[:, :, ::-1].copy() if encoding.startswith('bgr') else image.copy()
