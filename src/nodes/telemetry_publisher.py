#!/usr/bin/env python3
import json
import logging
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from telemetry_core import MqttSink, build_payload, load_env_file, missing_settings, mqtt_settings

STATUS_TIMEOUT_S = 2.0    


class TelemetryPublisher(Node):
    def __init__(self):
        super().__init__('telemetry_publisher')

        for name, default in (
            ('robot_id', 'maze_bot_01'),
            ('publish_period', 1.0),            # s between two telemetry records
        ):
            self.declare_parameter(name, default)

        env_file = load_env_file()
        self.get_logger().info(f'Settings from {env_file}' if env_file else
                               'No .env file found, using environment variables only (see readme.md)')
        self.robot_id = self.param('robot_id')
        self.odom = None
        self.cmd = None
        self.status = None
        self.status_stamp = None

        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(String, 'controller/status', self.on_status, 10)
        self.json_pub = self.create_publisher(String, 'telemetry/json', 10)

        self.mqtt = self.make_mqtt_sink()
        self.create_timer(float(self.param('publish_period')), self.publish)
        self.get_logger().info(
            f'Telemetry publisher started (robot_id={self.robot_id}, mqtt={"on" if self.mqtt else "off"})')

    def param(self, name):
        return self.get_parameter(name).value

    def make_mqtt_sink(self):
        """The MQTT connection to the Mosquitto broker, or None if .env is incomplete."""
        settings = mqtt_settings()
        missing = missing_settings(settings)
        if missing:
            self.get_logger().error(f'MQTT off, fill in .env: {", ".join(missing)} (see readme.md)')
            return None
        try:
            sink = MqttSink(self.robot_id, **settings)
        except Exception as exc:
            self.get_logger().error(f'MQTT off: {exc}')
            return None
        self.get_logger().info(f"MQTT broker {settings['host']}:{settings['port']} (TLS, user {settings['username']})")
        return sink

    # ------------------------------------------------------------- callbacks
    def on_odom(self, msg):
        twist = msg.twist.twist
        self.odom = {
            'x': msg.pose.pose.position.x,
            'y': msg.pose.pose.position.y,
            'linear_speed': math.hypot(twist.linear.x, twist.linear.y),
            'turn_rate': twist.angular.z,
        }

    def on_cmd(self, msg):
        self.cmd = {'linear': msg.linear.x, 'angular': msg.angular.z}

    def on_status(self, msg):
        try:
            self.status = json.loads(msg.data)
            self.status_stamp = self.get_clock().now()
        except ValueError:
            self.get_logger().warning('Bad controller/status message (not JSON)', throttle_duration_sec=5.0)

    # --------------------------------------------------------------- publish
    def current_status(self):
        if self.status_stamp is None:
            return None
        age = (self.get_clock().now() - self.status_stamp).nanoseconds / 1e9
        return self.status if age <= STATUS_TIMEOUT_S else None

    def publish(self):
        payload = build_payload(self.robot_id, self.odom, self.cmd, self.current_status())
        self.json_pub.publish(String(data=json.dumps(payload)))
        if self.mqtt:
            self.mqtt.send(payload)
        self.get_logger().info(
            f"v={payload['linear_speed']} w={payload['turn_rate']} mode={payload['mode']} "
            f"lost={payload['line_lost']}", throttle_duration_sec=5.0)

    def close(self):
        if self.mqtt:
            self.mqtt.close()


def main(args=None):
    logging.basicConfig(level=logging.INFO, format='[telemetry] %(message)s')
    rclpy.init(args=args)
    node = TelemetryPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
