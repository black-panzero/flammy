"""Minimal FWP1 <-> ROS 2 bridge (stub).

ros2 run flamy_bridge bridge --ros-args -p host:=127.0.0.1 -p port:=4211
  /cmd_vel (geometry_msgs/Twist)  -> CLAIM + ARM on start, DRIVE(v, w, ttl 300 ms) at 20 Hz
  STATE                          -> /odom (nav_msgs/Odometry, frame odom->base_link), /flamy/state (std_msgs/String JSON)
Uses the reference protocol implementation in studio/perceptx_studio/protocol.py
(found via $PERCEPTX_ROOT or relative to this source tree).
"""
import json
import math
import os
import socket
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String


def _import_protocol():
    roots = [os.environ.get("PERCEPTX_ROOT", ""),
             os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", ".."))]
    for r in roots:
        p = os.path.join(r, "studio")
        if r and os.path.isfile(os.path.join(p, "perceptx_studio", "protocol.py")):
            sys.path.insert(0, p)
            from perceptx_studio import protocol
            return protocol
    raise ImportError("set PERCEPTX_ROOT to the Perceptx repo")


P = _import_protocol()


class FlamyBridge(Node):
    def __init__(self):
        super().__init__("flamy_bridge")
        self.addr = (self.declare_parameter("host", "127.0.0.1").value, int(self.declare_parameter("port", 4211).value))
        self.arm = bool(self.declare_parameter("arm", True).value)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.seq = 0
        self.v = self.w = 0.0
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.state_pub = self.create_publisher(String, "flamy/state", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.send(P.HELLO, P.hello(P.SRC_STUDIO, "ros2_bridge"))
        self.send(P.CLAIM, P.claim(False))
        if self.arm:
            self.send(P.MODE, P.mode(1))
            self.send(P.ARM, P.arm(True))
        self.create_timer(0.05, self.tick)
        self.create_timer(0.005, self.poll)

    def send(self, t, payload=b""):
        self.seq = (self.seq + 1) & 0xFF
        self.sock.sendto(P.encode(t, payload, self.seq, P.SRC_STUDIO), self.addr)

    def on_cmd(self, msg: Twist):
        self.v, self.w = msg.linear.x, msg.angular.z

    def tick(self):
        self.send(P.HEARTBEAT, P.heartbeat(self.get_clock().now().nanoseconds // 1_000_000))
        self.send(P.DRIVE, P.drive(self.v * 1000.0, self.w * 1000.0, 300))

    def poll(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(512)
            except BlockingIOError:
                return
            try:
                fr = P.decode(data)
            except ValueError:
                continue
            if fr.type != P.STATE:
                continue
            st = P.State.unpack(fr.payload)
            od = Odometry()
            od.header.stamp = self.get_clock().now().to_msg()
            od.header.frame_id, od.child_frame_id = "odom", "base_link"
            od.pose.pose.position.x, od.pose.pose.position.y = st.x_mm / 1000.0, st.y_mm / 1000.0
            h = math.radians(st.heading_deg)
            od.pose.pose.orientation.z, od.pose.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
            od.twist.twist.linear.x = (st.v_left + st.v_right) / 2000.0
            od.twist.twist.angular.z = math.radians(st.yaw_rate_dps)
            self.odom_pub.publish(od)
            self.state_pub.publish(String(data=json.dumps(P.to_dict(fr))))


def main():
    rclpy.init()
    node = FlamyBridge()
    try:
        rclpy.spin(node)
    finally:
        node.send(P.DRIVE, P.drive(0, 0, 0))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
