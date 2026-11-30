"""ROS 2 side of the dashboard: a read-only node spinning in a background thread."""
import math
import os
import threading

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
from std_msgs.msg import String

from robot_state import SAMPLE_HZ, RobotState, parse_status

# dashboard source name -> (topic, message type)
TOPICS = {
    'odom': ('/odom', Odometry),
    'cmd': ('/cmd_vel', Twist),
    'status': ('/controller/status', String),
    'overlay': ('/debug/overlay', Image),
    'camera': ('/camera_sensor/image_raw', Image),
}


class RosSource:
    def __init__(self):
        self.state = RobotState()
        self.context = rclpy.Context()
        # Streamlit builds this outside the main thread and handles Ctrl-C itself
        rclpy.init(context=self.context, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node(f'streamlit_dashboard_{os.getpid()}', context=self.context)

        # best effort accepts both reliable and best-effort publishers
        def qos(depth):
            return QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST, depth=depth)

        handlers = {
            'odom': (self._on_odom, 10),
            'cmd': (self._on_cmd, 10),
            'status': (self._on_status, 10),
            'overlay': (lambda msg: self.state.update('overlay', msg), 1),
            'camera': (lambda msg: self.state.update('camera', msg), 1),   # decoded only when drawn
        }
        for source, (callback, depth) in handlers.items():
            topic, msg_type = TOPICS[source]
            self.node.create_subscription(msg_type, topic, callback, qos(depth))

        self.node.create_timer(1.0 / SAMPLE_HZ, self.state.sample)
        self.node.create_timer(1.0, self._update_publishers)

        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, name='ros-spin', daemon=True)
        self.thread.start()

    @property
    def alive(self):
        return self.thread.is_alive() and self.context.ok()

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=2.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)

    def _on_odom(self, msg):
        twist = msg.twist.twist
        self.state.update('odom', {
            'x': msg.pose.pose.position.x,
            'y': msg.pose.pose.position.y,
            'speed': math.copysign(math.hypot(twist.linear.x, twist.linear.y), twist.linear.x),
            'turn_rate': twist.angular.z,
        })

    def _on_cmd(self, msg):
        self.state.update('cmd', {'speed': msg.linear.x, 'turn_rate': msg.angular.z})

    def _on_status(self, msg):
        status = parse_status(msg.data)
        if status is not None:
            self.state.update('status', status)

    def _update_publishers(self):
        self.state.set_publishers({
            source: [info.node_name for info in self.node.get_publishers_info_by_topic(topic)]
            for source, (topic, _) in TOPICS.items()
        })
