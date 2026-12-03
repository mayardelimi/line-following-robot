"""Broker side of the dashboard: the robot's telemetry as it arrives over MQTT, not from ROS.

  CloudSource      subscribes to the Mosquitto broker (TLS + login) and keeps the latest records
  fetch_thingspeak optional: reads the last records stored in a ThingSpeak channel (HTTPS + read API key)

Neither needs ROS, so this view also works on a laptop that is not running the simulation.
Settings come from the same .env file as the robot (see readme.md).
"""
import json
import os
import sys
import threading
import time
import urllib.parse
import urllib.request
import uuid
from collections import deque

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'nodes'))
from telemetry_core import (MODE_CODES, THINGSPEAK_FIELDS, load_env_file, make_client,  # noqa: E402
                            mqtt_settings, setting)

HISTORY = 600                     # records kept (10 min at 1 record/s)
MODE_NAMES = {code: name for name, code in MODE_CODES.items()}


def dashboard_mqtt_settings():
    """Same broker as the robot. DASHBOARD_MQTT_USERNAME / _PASSWORD give the dashboard its own
    read-only login (see broker/acl); otherwise the robot's login is used."""
    settings = mqtt_settings()
    user = setting('DASHBOARD_MQTT_USERNAME')
    if user:
        settings['username'] = user
        settings['password'] = setting('DASHBOARD_MQTT_PASSWORD')
    return settings


class CloudSource:
    def __init__(self, settings=None):
        load_env_file()
        self.settings = settings or dashboard_mqtt_settings()
        base = self.settings['base_topic']
        self.telemetry_filter = f'{base}/+/telemetry'
        self.status_filter = f'{base}/+/status'
        self._lock = threading.Lock()
        self._history = deque(maxlen=HISTORY)          # (arrival time, payload)
        self._robot_status = {}                        # robot_id -> "online" / "offline"
        self.connected = False
        self.error = None
        self.client = make_client(f'dashboard-{uuid.uuid4().hex[:8]}', self.settings['username'],
                                  self.settings['password'], self.settings['use_tls'], self.settings['ca_file'])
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
            self.error = f'broker refused the connection: {reason_code} (check MQTT_USERNAME / MQTT_PASSWORD)'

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


# ------------------------------------------------------------------ ThingSpeak
def thingspeak_settings():
    return {'channel_id': setting('THINGSPEAK_CHANNEL_ID'), 'read_key': setting('THINGSPEAK_READ_API_KEY')}


def thingspeak_url(channel_id, read_key='', results=200):
    query = {'results': int(results)}
    if read_key:
        query['api_key'] = read_key
    return (f'https://api.thingspeak.com/channels/{urllib.parse.quote(str(channel_id))}/feeds.json?'
            + urllib.parse.urlencode(query))


def parse_thingspeak(feed):
    """ThingSpeak feeds.json -> list of dicts with the telemetry key names (see THINGSPEAK_FIELDS)."""
    rows = []
    for entry in feed.get('feeds', []):
        row = {'created_at': entry.get('created_at'), 'entry_id': entry.get('entry_id')}
        for number, key in THINGSPEAK_FIELDS.items():
            raw = entry.get(f'field{number}')
            try:
                value = None if raw in (None, '') else float(raw)
            except ValueError:
                value = None
            row[key] = MODE_NAMES.get(int(value), 'unknown') if key == 'mode' and value is not None else value
        rows.append(row)
    return rows


def fetch_thingspeak(channel_id, read_key='', results=200, timeout=10.0, opener=urllib.request.urlopen):
    with opener(thingspeak_url(channel_id, read_key, results), timeout=timeout) as response:
        feed = json.loads(response.read().decode())
    if not isinstance(feed, dict) or 'feeds' not in feed:
        raise ValueError('ThingSpeak answered without data (check THINGSPEAK_CHANNEL_ID / THINGSPEAK_READ_API_KEY)')
    return parse_thingspeak(feed)
