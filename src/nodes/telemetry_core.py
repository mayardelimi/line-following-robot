"""ROS-free part of the telemetry publisher: payload format and the MQTT sink.

Kept separate from the ROS node so it can be tested and reused without ROS
(for example by a Wokwi/ESP32 simulator script or a unit test).

MqttSink sends JSON to any MQTT broker (local Mosquitto, Node-RED, HiveMQ, ...), with optional TLS and login.
It connects in the background: a network failure is logged and the robot keeps driving.
"""
import json
import logging
import ssl
import time

try:
    import paho.mqtt.client as mqtt
except ImportError:                     # pip install --user --break-system-packages paho-mqtt
    mqtt = None

SCHEMA_VERSION = 1

log = logging.getLogger('telemetry')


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
class MqttSink:
    """Publishes each payload as JSON on `<base_topic>/<robot_id>/telemetry`.

    Also sets a retained `.../status` message: "online" on connect, "offline" as the
    MQTT last will, so a dashboard can tell when the robot disappears.
    """

    def __init__(self, robot_id, host='localhost', port=1883, base_topic='aiot/line_robot',
                 username='', password='', use_tls=False, ca_file='', qos=0, keepalive=30):
        if mqtt is None:
            raise RuntimeError('paho-mqtt is not installed: pip install --user --break-system-packages paho-mqtt')
        self.topic = f'{base_topic}/{robot_id}/telemetry'
        self.status_topic = f'{base_topic}/{robot_id}/status'
        self.qos = qos
        self.connected = False

        try:                                            # paho-mqtt >= 2.0
            self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f'{robot_id}-telemetry')
        except AttributeError:                          # paho-mqtt 1.x
            self.client = mqtt.Client(client_id=f'{robot_id}-telemetry')
        if username:
            self.client.username_pw_set(username, password or None)
        if use_tls:
            self.client.tls_set(ca_certs=ca_file or None, cert_reqs=ssl.CERT_REQUIRED,
                                tls_version=ssl.PROTOCOL_TLS_CLIENT)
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

