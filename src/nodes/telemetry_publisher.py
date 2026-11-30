#!/usr/bin/env python3
"""Telemetry publisher: ROS 2 topics --> JSON --> MQTT broker.

Inputs (ROS)
  /odom               nav_msgs/Odometry   measured speed, turn rate and position (from Gazebo)
  /cmd_vel            geometry_msgs/Twist what the controller asked for
  controller/status   std_msgs/String     JSON from cnn_follower / pid_follower:
                                          {"mode", "line_lost", "lost_frames", "line_error", "stopped"}

Outputs (every `publish_period` seconds)
  MQTT   <mqtt_base_topic>/<robot_id>/telemetry   JSON record (see telemetry_core.build_payload)
         <mqtt_base_topic>/<robot_id>/status      retained "online" / "offline" (last will)
  ROS    telemetry/json  (std_msgs/String) the same record, handy for `ros2 topic echo`

Secrets are read from the environment first so they never end up in a launch file or in git:
  MQTT_USERNAME, MQTT_PASSWORD

Example:
  ros2 run line_maze_solver telemetry_publisher.py --ros-args -p mqtt_host:=localhost
  mosquitto_sub -t 'aiot/line_robot/#' -v
"""
import json
import logging
import math
import os

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from telemetry_core import MqttSink, build_payload

STATUS_TIMEOUT_S = 2.0      # controller status older than this = controller not running


class TelemetryPublisher(Node):
    def __init__(self):
        super().__init__('telemetry_publisher')

        for name, default in (
            ('robot_id', 'maze_bot_01'),
            ('publish_period', 1.0),            # s between two telemetry records
            ('mqtt_enabled', True),
            ('mqtt_host', 'localhost'),
            ('mqtt_port', 1883),                # 8883 with TLS
            ('mqtt_base_topic', 'aiot/line_robot'),
            ('mqtt_use_tls', False),
            ('mqtt_ca_file', ''),               # empty = system CA store
            ('mqtt_qos', 0),
        ):
            self.declare_parameter(name, default)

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
        """The MQTT connection, or None if it is disabled or cannot be set up."""
        if not self.param('mqtt_enabled'):
            return None
        try:
            return MqttSink(
                self.robot_id,
                host=self.param('mqtt_host'),
                port=int(self.param('mqtt_port')),
                base_topic=self.param('mqtt_base_topic'),
                username=os.environ.get('MQTT_USERNAME', ''),
                password=os.environ.get('MQTT_PASSWORD', ''),
                use_tls=bool(self.param('mqtt_use_tls')),
                ca_file=self.param('mqtt_ca_file'),
                qos=int(self.param('mqtt_qos')))
        except Exception as exc:
            self.get_logger().error(f'MQTT disabled: {exc}')
            return None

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
