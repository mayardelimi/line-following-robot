"""ROS-free part of the telemetry publisher: settings, payload format and the cloud sinks.

Kept separate from the ROS node so it can be tested and reused without ROS
(the dashboard imports it too, to read the same .env file).

MqttSink      sends JSON to any MQTT broker (HiveMQ Cloud, local Mosquitto, ...), over TLS with a login.
ThingSpeakSink sends 8 numeric fields to a ThingSpeak channel over HTTPS with the channel's write API key.
Both work in the background: a network failure is logged and the robot keeps driving.

Secrets never live in code or launch files. They come from environment variables, which can be put
in a git-ignored `.env` file at the package root (the keys are listed in readme.md).
"""
import json
import logging
import os
import queue
import ssl
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

try:
    import paho.mqtt.client as mqtt
except ImportError:                     # pip install --user --break-system-packages paho-mqtt
    mqtt = None

SCHEMA_VERSION = 1

log = logging.getLogger('telemetry')

PACKAGE_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..'))
PLACEHOLDER_PREFIX = 'YOUR_'          # values still set to YOUR_..._HERE count as "not filled in"


# ------------------------------------------------------------------------- settings
def parse_env_file(text):
    """KEY=VALUE lines -> dict. Ignores blank lines and # comments, strips optional quotes."""
    values = {}
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith('#') or '=' not in line:
            continue
        key, value = line.split('=', 1)
        key = key.strip()
        if key.startswith('export '):
            key = key[len('export '):].strip()
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in '"\'':
            value = value[1:-1]
        elif ' #' in value:
            value = value.split(' #', 1)[0].rstrip()
        values[key] = value
    return values


def load_env_file(path=None, environ=None):
    """Copy the .env file into the environment (variables already set win). Returns the file used or None.

    Looks at $AIOT_ENV_FILE, then ./.env, then <package root>/.env.
    """
    environ = os.environ if environ is None else environ
    candidates = [path] if path else [environ.get('AIOT_ENV_FILE'), os.path.join(os.getcwd(), '.env'),
                                      os.path.join(PACKAGE_ROOT, '.env')]
    for candidate in candidates:
        if candidate and os.path.isfile(candidate):
            with open(candidate, encoding='utf-8') as handle:
                for key, value in parse_env_file(handle.read()).items():
                    environ.setdefault(key, value)
            return candidate
    return None


def setting(name, default='', environ=None):
    """An environment value, or `default` if it is unset, empty or still a YOUR_..._HERE placeholder."""
    value = (os.environ if environ is None else environ).get(name, '').strip()
    return default if not value or value.startswith(PLACEHOLDER_PREFIX) else value


def as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def mqtt_settings(environ=None):
    """Broker settings from the environment. TLS is on unless MQTT_USE_TLS=false."""
    use_tls = as_bool(setting('MQTT_USE_TLS', 'true', environ))
    return {
        'host': setting('MQTT_HOST', 'localhost', environ),
        'port': int(setting('MQTT_PORT', '8883' if use_tls else '1883', environ)),
        'username': setting('MQTT_USERNAME', '', environ),
        'password': setting('MQTT_PASSWORD', '', environ),
        'use_tls': use_tls,
        'ca_file': setting('MQTT_CA_FILE', '', environ),
        'base_topic': setting('MQTT_BASE_TOPIC', 'aiot/line_robot', environ),
    }


def build_payload(robot_id, odom, cmd, status, now=None):
    """One telemetry record as a flat dict (JSON-serialisable).

    odom   : dict(x, y, linear_speed, turn_rate) or None if no odometry yet
    cmd    : dict(linear, angular) or None if no /cmd_vel yet
    status : dict published by the controller on controller/status, or None
    """
    odom = odom or {}
    cmd = cmd or {}
    status = status or {}
    return {
        'schema': SCHEMA_VERSION,
        'robot_id': robot_id,
        'ts': round(time.time() if now is None else now, 3),
        'mode': status.get('mode', 'unknown'),
        'linear_speed': _round(odom.get('linear_speed')),
        'turn_rate': _round(odom.get('turn_rate')),
        'x': _round(odom.get('x')),
        'y': _round(odom.get('y')),
        'cmd_linear': _round(cmd.get('linear')),
        'cmd_angular': _round(cmd.get('angular')),
        'line_lost': int(bool(status.get('line_lost', False))),
        'lost_frames': int(status.get('lost_frames', 0)),
        'line_error': _round(status.get('line_error')),
        'stopped': int(bool(status.get('stopped', False))),
        'controller_alive': int(bool(status)),
    }


def _round(value, digits=4):
    return None if value is None else round(float(value), digits)


# --------------------------------------------------------------------------- MQTT
def make_client(client_id, username='', password='', use_tls=True, ca_file=''):
    """A paho client with login and TLS (server certificate checked, TLS 1.2 minimum)."""
    if mqtt is None:
        raise RuntimeError('paho-mqtt is not installed: pip install --user --break-system-packages paho-mqtt')
    try:                                                # paho-mqtt >= 2.0
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    except AttributeError:                              # paho-mqtt 1.x
        client = mqtt.Client(client_id=client_id)
    if username:
        client.username_pw_set(username, password or None)
    if use_tls:
        context = ssl.create_default_context(cafile=ca_file or None)    # verifies certificate and host name
        context.minimum_version = ssl.TLSVersion.TLSv1_2
        client.tls_set_context(context)
    return client


class MqttSink:
    """Publishes each payload as JSON on `<base_topic>/<robot_id>/telemetry`.

    Also sets a retained `.../status` message: "online" on connect, "offline" as the
    MQTT last will, so a dashboard can tell when the robot disappears.
    """

    def __init__(self, robot_id, host='localhost', port=8883, base_topic='aiot/line_robot',
                 username='', password='', use_tls=True, ca_file='', qos=0, keepalive=30):
        self.topic = f'{base_topic}/{robot_id}/telemetry'
        self.status_topic = f'{base_topic}/{robot_id}/status'
        self.qos = qos
        self.connected = False
        self.client = make_client(f'{robot_id}-telemetry', username, password, use_tls, ca_file)
        if not use_tls and host not in ('localhost', '127.0.0.1'):
            log.warning('MQTT to %s WITHOUT TLS: login and data travel in clear text', host)
        self.client.will_set(self.status_topic, 'offline', qos=1, retain=True)
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.reconnect_delay_set(min_delay=1, max_delay=30)
        self.client.connect_async(host, int(port), keepalive=keepalive)
        self.client.loop_start()                        # network thread, reconnects on its own

    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        ok = (reason_code == 0) if isinstance(reason_code, int) else not reason_code.is_failure
        self.connected = ok
        if ok:
            client.publish(self.status_topic, 'online', qos=1, retain=True)
            log.info('MQTT connected, publishing on %s', self.topic)
        else:
            log.warning('MQTT connection refused: %s', reason_code)

    def _on_disconnect(self, client, userdata, *args):
        self.connected = False
        log.warning('MQTT disconnected, will retry')

    def send(self, payload):
        if not self.connected:
            return False
        info = self.client.publish(self.topic, json.dumps(payload, separators=(',', ':')), qos=self.qos)
        return info.rc == 0

    def close(self):
        try:
            self.client.publish(self.status_topic, 'offline', qos=1, retain=True).wait_for_publish(1.0)
        except Exception:
            pass
        self.client.loop_stop()
        self.client.disconnect()



# ------------------------------------------------------------------------ ThingSpeak
THINGSPEAK_URL = 'https://api.thingspeak.com/update'
THINGSPEAK_MIN_PERIOD_S = 15.0          # free accounts accept one update every 15 s
MODE_CODES = {'cnn': 1, 'pid': 2}

# ThingSpeak field number -> payload key (set the same names on the channel page)
THINGSPEAK_FIELDS = {
    1: 'linear_speed',
    2: 'turn_rate',
    3: 'cmd_linear',
    4: 'cmd_angular',
    5: 'line_lost',
    6: 'lost_frames',
    7: 'line_error',
    8: 'mode',
}


def thingspeak_fields(payload):
    """payload -> {'field1': ..., ...}; None values are left out (ThingSpeak keeps them empty)."""
    fields = {}
    for number, key in THINGSPEAK_FIELDS.items():
        value = payload.get(key)
        if key == 'mode':
            value = MODE_CODES.get(str(value).lower(), 0)
        if value is not None:
            fields[f'field{number}'] = value
    return fields


class ThingSpeakSink:
    """Posts at most one record every `min_period` s to ThingSpeak over HTTPS, from a background thread."""

    def __init__(self, write_api_key, min_period=THINGSPEAK_MIN_PERIOD_S, url=THINGSPEAK_URL, timeout=10.0,
                 opener=urllib.request.urlopen, clock=time.monotonic):
        if not write_api_key:
            raise ValueError('THINGSPEAK_WRITE_API_KEY is not set')
        if not url.startswith('https://'):
            raise ValueError('ThingSpeak must be reached over https://')
        self.api_key = write_api_key
        self.min_period = max(float(min_period), THINGSPEAK_MIN_PERIOD_S)
        self.url = url
        self.timeout = timeout
        self._open = opener
        self._clock = clock
        self._last_sent = None
        self._queue = queue.Queue(maxsize=1)
        self.last_entry_id = None
        self._thread = threading.Thread(target=self._run, name='thingspeak', daemon=True)
        self._thread.start()

    def send(self, payload):
        """Queues the record if the rate limit allows it. Returns True if it was queued."""
        now = self._clock()
        if self._last_sent is not None and now - self._last_sent < self.min_period:
            return False
        self._last_sent = now
        try:
            self._queue.put_nowait(payload)
        except queue.Full:
            return False
        return True

    def post(self, payload):
        """Sends one record now (blocking). Returns ThingSpeak's entry id, 0 if it refused it."""
        body = urllib.parse.urlencode({'api_key': self.api_key, **thingspeak_fields(payload)}).encode()
        request = urllib.request.Request(self.url, data=body, method='POST',
                                         headers={'Content-Type': 'application/x-www-form-urlencoded'})
        with self._open(request, timeout=self.timeout) as response:
            return int(response.read().decode().strip() or 0)

    def _run(self):
        while True:
            payload = self._queue.get()
            if payload is None:
                return
            try:
                entry = self.post(payload)
                self.last_entry_id = entry
                if entry == 0:
                    log.warning('ThingSpeak refused the update (wrong write key or too frequent)')
            except (urllib.error.URLError, OSError, ValueError) as exc:
                log.warning('ThingSpeak update failed: %s', exc)

    def close(self):
        try:
            self._queue.put_nowait(None)
        except queue.Full:
            pass
