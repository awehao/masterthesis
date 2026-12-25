#!/usr/bin/env python3
"""
訂閱 /odom_raw（直接從 Gazebo bridge），做兩件事：
1. 發布 odom -> base_footprint 的 TF（覆蓋 Gazebo 的命名）
2. Relay /odom_raw -> /odom（讓 Nav2 拿到正確的 odometry）

原本讓 ros_gz_bridge 直接橋 /odom 會導致 bridge 自動發出
odom -> ammr_base/base_footprint 的 TF，造成 TF 樹汙染。
改由這個節點自己 relay，只發我們想要的 TF。
"""
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

BEST_EFFORT_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


class OdomTfBroadcaster(Node):
    def __init__(self):
        super().__init__('odom_tf_broadcaster')
        self.br = TransformBroadcaster(self)
        self._last_stamp = None
        self.odom_pub = self.create_publisher(Odometry, '/odom', BEST_EFFORT_QOS)
        self.create_subscription(Odometry, '/odom_raw', self.odom_cb, BEST_EFFORT_QOS)
        self._err = None                                              # 12/25 里程計誤差實驗：ODOM_ERR=wheel／wheel_imu 才作用（evaluation/odom_err.py）；未設＝原行為（/odom＝模擬器真值）
        if os.environ.get('ODOM_ERR'):
            import sys
            from pathlib import Path as _P
            from geometry_msgs.msg import PoseStamped
            sys.path.insert(0, os.environ.get('YS_EVAL_DIR') or str(_P(__file__).resolve().parents[6] / 'evaluation'))
            import odom_err
            self._err, self._PS = odom_err.OdomErr(), PoseStamped
            self.true_pub = self.create_publisher(PoseStamped, os.environ.get('ROBOT_POSE_TOPIC', '/model/omni_bot/pose'), 10)   # 真值另外錄，評分用
            self.get_logger().info(f'ODOM_ERR={self._err.mode}：/odom 帶誤差（sx={self._err.sx:.3f} sy={self._err.sy:.3f} sw={self._err.sw:.3f} bias={math.degrees(self._err.bias):.3f}°/s）')

    def odom_cb(self, msg: Odometry):
        stamp = msg.header.stamp
        # Skip backwards timestamps to prevent "jump back in time" TF errors
        if self._last_stamp is not None:
            last_ns = self._last_stamp.sec * 1_000_000_000 + self._last_stamp.nanosec
            curr_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            if curr_ns <= last_ns:
                return
        self._last_stamp = stamp

        if self._err is not None:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            tr = self._PS()
            tr.header.stamp, tr.header.frame_id = stamp, 'map'
            tr.pose.position.x, tr.pose.position.y, tr.pose.orientation.z, tr.pose.orientation.w = p.x, p.y, q.z, q.w
            self.true_pub.publish(tr)
            x, y, a, vx, vy, wz = self._err.step(stamp.sec + stamp.nanosec * 1e-9, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
            p.x, p.y, q.x, q.y, q.z, q.w = float(x), float(y), 0.0, 0.0, math.sin(a / 2), math.cos(a / 2)
            v = msg.twist.twist
            v.linear.x, v.linear.y, v.angular.z = float(vx), float(vy), float(wz)

        # Relay odom message with corrected frame info
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_footprint'
        self.odom_pub.publish(msg)

        # Publish TF
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self.br.sendTransform(t)


def main():
    rclpy.init()
    rclpy.spin(OdomTfBroadcaster())
    rclpy.shutdown()
