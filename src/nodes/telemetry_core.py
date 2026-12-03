"""ROS-free part of the telemetry publisher: settings, payload format and the MQTT sink.

Kept separate from the ROS node so it can be tested and reused without ROS
(the dashboard imports it too, to read the same .env file).

MqttSink sends JSON to the project's Mosquitto broker (see broker/) over TLS with a login.
It works in the background: a network failure is logged and the robot keeps driving.

Secrets never live in code or launch files. They come from environment variables, which can be put
in a git-ignored `.env` file at the package root (copy `.env.example`, see readme.md).
"""
import json
import logging
import os
import ssl
import time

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


BASE_TOPIC = 'aiot/line_robot'          # must match broker/acl


def mqtt_settings(environ=None, prefix='MQTT'):
    """Broker address and a login from the environment.

    prefix='MQTT' is the robot's login, prefix='DASHBOARD_MQTT' the dashboard's (read-only) login.
    """
    return {
        'host': setting('MQTT_HOST', 'localhost', environ),
        'port': int(setting('MQTT_PORT', '8883', environ)),
        'ca_file': setting('MQTT_CA_FILE', '', environ),
        'username': setting(f'{prefix}_USERNAME', '', environ),
        'password': setting(f'{prefix}_PASSWORD', '', environ),
    }


def missing_settings(settings, prefix='MQTT'):
    """Names of the .env keys that still need a value."""
    names = {'ca_file': 'MQTT_CA_FILE', 'username': f'{prefix}_USERNAME', 'password': f'{prefix}_PASSWORD'}
    return [name for key, name in names.items() if not settings[key]]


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
def make_client(client_id, username, password, ca_file):
    """A paho client with login and TLS (certificate checked against the project CA, TLS 1.2 minimum)."""
    if mqtt is None:
        raise RuntimeError('paho-mqtt is not installed: pip install --user --break-system-packages paho-mqtt')
    try:                                                # paho-mqtt >= 2.0
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    except AttributeError:                              # paho-mqtt 1.x
        client = mqtt.Client(client_id=client_id)
    client.username_pw_set(username, password)
    context = ssl.create_default_context(cafile=ca_file)     # verifies certificate and host name
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    client.tls_set_context(context)
    return client


class MqttSink:
    """Publishes each payload as JSON on `aiot/line_robot/<robot_id>/telemetry`.

    Also sets a retained `.../status` message: "online" on connect, "offline" as the
    MQTT last will, so a dashboard can tell when the robot disappears.
    """

    def __init__(self, robot_id, host, port, username, password, ca_file, qos=1, keepalive=30):
        self.topic = f'{BASE_TOPIC}/{robot_id}/telemetry'
        self.status_topic = f'{BASE_TOPIC}/{robot_id}/status'
        self.qos = qos
        self.connected = False
        self.client = make_client(f'{robot_id}-telemetry', username, password, ca_file)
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
