"""Broker side of the dashboard: the robot's telemetry as it arrives over MQTT, not from ROS.

BrokerSource subscribes to the Mosquitto broker (TLS + the dashboard's read-only login) and keeps the
latest records. It does not need ROS, so this view also works on a laptop that is not running the
simulation. Settings come from the same .env file as the robot (see readme.md).
"""
import json
import os
import sys
import threading
import time
import uuid
from collections import deque

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'nodes'))
from telemetry_core import BASE_TOPIC, load_env_file, make_client, missing_settings, mqtt_settings  # noqa: E402

HISTORY = 600                     # records kept (10 min at 1 record/s)
PREFIX = 'DASHBOARD_MQTT'          # the dashboard's own read-only login (see broker/acl)


class BrokerSource:
    def __init__(self, settings=None):
        if settings is None:
            load_env_file()
            settings = mqtt_settings(prefix=PREFIX)
            missing = missing_settings(settings, PREFIX)
            if missing:
                raise ValueError(f'fill in .env: {", ".join(missing)} (see readme.md)')
        self.settings = settings
        self.telemetry_filter = f'{BASE_TOPIC}/+/telemetry'
        self.status_filter = f'{BASE_TOPIC}/+/status'
        self._lock = threading.Lock()
        self._history = deque(maxlen=HISTORY)          # (arrival time, payload)
        self._robot_status = {}                        # robot_id -> "online" / "offline"
        self.connected = False
        self.error = None
        self.client = make_client(f'dashboard-{uuid.uuid4().hex[:8]}', self.settings['username'],
                                  self.settings['password'], self.settings['ca_file'])
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message
        self.client.reconnect_delay_set(min_delay=1, max_delay=30)
        self.client.connect_async(self.settings['host'], int(self.settings['port']), keepalive=30)
        self.client.loop_start()

    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        ok = (reason_code == 0) if isinstance(reason_code, int) else not reason_code.is_failure
        self.connected = ok
        if ok:
            self.error = None
            client.subscribe([(self.telemetry_filter, 1), (self.status_filter, 1)])
        else:
            self.error = f'broker refused the connection: {reason_code} (check DASHBOARD_MQTT_USERNAME / _PASSWORD)'

    def _on_disconnect(self, client, userdata, *args):
        self.connected = False

    def _on_message(self, client, userdata, msg):
        robot_id = msg.topic.split('/')[-2]
        if msg.topic.endswith('/status'):
            with self._lock:
                self._robot_status[robot_id] = msg.payload.decode(errors='replace')
            return
        payload = parse_record(msg.payload)
        if payload is not None:
            with self._lock:
                self._history.append((time.time(), payload))

    def snapshot(self):
        with self._lock:
            return {'history': list(self._history), 'robots': dict(self._robot_status),
                    'connected': self.connected, 'error': self.error}

    def clear(self):
        with self._lock:
            self._history.clear()

    def close(self):
        self.client.loop_stop()
        self.client.disconnect()


def parse_record(raw):
    """MQTT payload bytes -> telemetry dict, or None if it is not one."""
    try:
        record = json.loads(raw)
    except (ValueError, TypeError, UnicodeDecodeError):
        return None
    return record if isinstance(record, dict) and 'ts' in record else None
