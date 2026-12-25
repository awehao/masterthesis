"""假的 ROS 節點層（避障對照台用）：讓真正的節點類別（追蹤器、GMPC 節點、Shield、輪速守衛）在同一個程序裡、照模擬時間一拍一拍跑。
不建立任何 DDS 參與者 ⇒ 不會干擾同一台電腦上正在跑的模擬。用法：先 import 本檔（會換掉 rclpy.node.Node、tf2_ros、ActionClient），再 import 節點模組。"""
import math
import types

import rclpy
import rclpy.action
import rclpy.node
import rclpy.time
import tf2_ros
from geometry_msgs.msg import TransformStamped


class Bus:
    """模擬時間、話題（同步直送）與 TF（由 harness 給 pose_fn）。"""
    t = 0.0
    subs = {}
    timers = []
    params = {}
    pose_fn = staticmethod(lambda: (0.0, 0.0, 0.0))
    taps = {}

    @classmethod
    def reset(cls):
        cls.t, cls.subs, cls.timers, cls.params, cls.taps = 0.0, {}, [], {}, {}


class _P:
    def __init__(self, v):
        self.value = v


class _Log:
    def __getattr__(self, _):
        return lambda *a, **k: None


class _Clock:
    def now(self):
        return rclpy.time.Time(nanoseconds=int(round(Bus.t * 1e9)))


class _Pub:
    def __init__(self, topic):
        self.topic = topic if topic.startswith('/') else '/' + topic

    def publish(self, m):
        f = Bus.taps.get(self.topic)
        if f is not None:
            f(m)
        for cb in Bus.subs.get(self.topic, ()):
            cb(m)

    def get_subscription_count(self):
        return len(Bus.subs.get(self.topic, ()))


class FakeNode:
    def __init__(self, name, **_):
        self._n, self._p = name, {}

    def declare_parameter(self, name, value=None, *_a, **_k):
        self._p[name] = _P(Bus.params.get(self._n, {}).get(name, value))
        return self._p[name]

    def get_parameter(self, name):
        return self._p[name]

    def has_parameter(self, name):
        return name in self._p

    def add_on_set_parameters_callback(self, *_a):
        return None

    def create_publisher(self, _type, topic, *_a, **_k):
        return _Pub(topic)

    def create_subscription(self, _type, topic, cb, *_a, **_k):
        topic = topic if topic.startswith('/') else '/' + topic
        Bus.subs.setdefault(topic, []).append(cb)
        return types.SimpleNamespace(topic=topic)

    def create_timer(self, period, cb, *_a, **_k):
        Bus.timers.append((self._n, period, cb))
        return types.SimpleNamespace(cancel=lambda: None, reset=lambda: None)

    def create_client(self, *_a, **_k):
        return types.SimpleNamespace(service_is_ready=lambda: False, wait_for_service=lambda **k: False)

    def create_service(self, *_a, **_k):
        return None

    def get_clock(self):
        return _Clock()

    def get_logger(self):
        return _Log()

    def get_name(self):
        return self._n

    def destroy_node(self):
        return None


class FakeBuffer:
    def __init__(self, *_a, **_k):
        pass

    def lookup_transform(self, target, source, *_a, **_k):
        m = TransformStamped()
        m.header.frame_id, m.child_frame_id = target, source
        m.header.stamp = _Clock().now().to_msg()
        x, y, th = Bus.pose_fn() if target == 'map' else (0.0, 0.0, 0.0)
        m.transform.translation.x, m.transform.translation.y = float(x), float(y)
        m.transform.rotation.z, m.transform.rotation.w = math.sin(0.5 * th), math.cos(0.5 * th)
        return m


class _AC:
    def __init__(self, *_a, **_k):
        pass

    def server_is_ready(self):
        return False

    def wait_for_server(self, **_k):
        return False


rclpy.node.Node = FakeNode
tf2_ros.Buffer = FakeBuffer
tf2_ros.TransformListener = lambda *a, **k: None
rclpy.action.ActionClient = _AC
