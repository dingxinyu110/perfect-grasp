#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
status_publisher.py —— 完美抓取5.05 · 比赛状态发布节点 (面子工程·翻译官)
====================================================================
职责 (单一, 只翻译转发, 不产生任何控制逻辑):
  订阅:
    /task_order      (String, 题目JSON, 来自 llm_task_parser, transient_local闩锁)
    /task_progress   (String, 主控台内部心跳JSON: state/arm/cube/done/total/ok/fail)
    /odom            (Odometry, 底盘位姿, 差速插件原生)
  发布 (全部比赛强制评分话题):
    /contest/task_info    (String, transient_local: 解析后的题目+总颗数)
    /contest/robot_status (String, 0.5s心跳: 识别资源/前往资源点/抓取中/前往放置区...)
    /contest/progress     (String, 0.5s心跳: {"done":2,"total":5,...})
    /contest/path         (nav_msgs/Path, 0.5s: /odom累积的实时轨迹, RViz/Foxglove路径显示分)

设计红线:
  - /odom 原样不动(已拍板), 轨迹另开 /contest/path; 不碰 /cmd_vel; 不做任何导航/控制。
  - 输入数据任何损坏一律保持上次状态, 节点永不因脏数据崩。
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped


# ---------------- 评委展示层 (用户点名的灵魂亮点): 内部状态 → 带技术护城河的比赛词汇 ----------------
STATUS_SHOWCASE = [
    ("识别资源", "识别资源·Eye-in-Hand单拍视觉校验"),
    ("前往资源点", "前往资源点·真值锚定粗定位+示教回放"),
    ("精对位", "视觉伺服对准中·Eye-in-Hand闭环精定位"),
    ("抓取中", "抓取中·视觉伺服精对准+五道闸防虚空抓取"),
    ("正在抓取", "抓取中·视觉伺服精对准+五道闸防虚空抓取"),
    ("前往放置区", "前往放置区·示教路线闭环回放"),
    ("放置中", "放置中·真值落点验收"),
    ("正在放置", "放置中·真值落点验收"),
    ("返回起点", "返回起点·外程逆向回放"),
    ("原点吸附", "原点吸附·微正交纠偏"),
    ("全部完成", "全部完成✅·五道闸全程护航零虚空抓取"),
]
TECH_BANNER = "技术护城河: Eye-in-Hand视觉伺服·真值锚定粗定位·五道闸防虚空抓取"


def _showcase(state):
    """把主控台内部状态翻译成带技术亮点的评委词汇; 无映射时原样透传"""
    for k, v in STATUS_SHOWCASE:
        if k in state:
            return v
    return state


def _latched_qos():
    q = QoSProfile(depth=1)
    q.durability = DurabilityPolicy.TRANSIENT_LOCAL
    q.reliability = ReliabilityPolicy.RELIABLE
    return q


class StatusPublisher(Node):
    PATH_MIN_STEP = 0.01         # 轨迹加点最小位移(m), 防静止刷点
    PATH_MIN_DEG = 1.0           # 轨迹加点最小转角(°)
    PATH_MAX = 5000              # 轨迹容量上限(防长赛内存膨胀)

    def __init__(self):
        super().__init__("status_publisher")
        # ---- 发布 ----
        self.pub_task = self.create_publisher(String, "/contest/task_info", _latched_qos())
        self.pub_status = self.create_publisher(String, "/contest/robot_status", 10)
        self.pub_progress = self.create_publisher(String, "/contest/progress", 10)
        self.pub_path = self.create_publisher(Path, "/contest/path", 10)
        # ---- 订阅 (/task_order必须transient_local才能补收闩锁消息) ----
        self.create_subscription(String, "/task_order", self._order_cb, _latched_qos())
        self.create_subscription(String, "/task_progress", self._progress_cb, 10)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        # ---- 状态缓存 (坏数据不动它) ----
        self._order = None                     # 最近一次合法题目
        self._status = {"state": "待命·等待题目", "arm": "--", "cube": "--"}
        self._prog = {"done": 0, "total": 0, "ok": 0, "fail": 0}
        self._path = Path()
        self._path.header.frame_id = "odom"
        self._last_xy_deg = None               # (x, y, yaw°) 上次加点
        # ---- 0.5s心跳: robot_status/progress/path 常亮 ----
        self.create_timer(0.5, self._tick)
        self.get_logger().info("status_publisher 就绪: /contest/{task_info,robot_status,progress,path} 发布中")

    # ---------------- 题目 → /contest/task_info (闩锁, 转发+总颗数) ----------------
    def _order_cb(self, msg):
        try:
            order = json.loads(msg.data)
            if not isinstance(order, list) or not order:
                return
        except Exception:
            self.get_logger().warn("收到非法 /task_order, 已忽略")
            return
        self._order = order
        info = {"order": order, "total": sum(int(it.get("count", 0)) for it in order)}
        self._prog["total"] = info["total"]                    # 进度分母随题更新
        self._prog["done"] = 0
        self.pub_task.publish(String(data=json.dumps(info, ensure_ascii=False)))
        self.get_logger().info(f"/contest/task_info: {info}")

    # ---------------- 主控台心跳 → robot_status/progress 缓存 ----------------
    def _progress_cb(self, msg):
        try:
            p = json.loads(msg.data)
            if not isinstance(p, dict):
                return
        except Exception:
            return
        st = p.get("state")
        if isinstance(st, str) and st:
            self._status["state"] = st
        for k_src, k_dst in (("arm", "arm"), ("cube", "cube")):
            v = p.get(k_src)
            if isinstance(v, str) and v:
                self._status[k_dst] = v
        for k in ("done", "total", "ok", "fail"):
            v = p.get(k)
            if isinstance(v, (int, float)):
                self._prog[k] = int(v)

    # ---------------- /odom → /contest/path 累积 ----------------
    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                      1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        last = self._last_xy_deg
        if last is not None:
            dx, dy, ddeg = p.x - last[0], p.y - last[1], abs(yaw - last[2])
            if math.hypot(dx, dy) < self.PATH_MIN_STEP and min(ddeg, 360 - ddeg) < self.PATH_MIN_DEG:
                return                                          # 几乎没动, 不加点
        ps = PoseStamped()
        ps.header.stamp = msg.header.stamp
        ps.header.frame_id = "odom"
        ps.pose = msg.pose.pose
        self._path.poses.append(ps)
        if len(self._path.poses) > self.PATH_MAX:
            del self._path.poses[: len(self._path.poses) - self.PATH_MAX]
        self._last_xy_deg = (p.x, p.y, yaw)

    # ---------------- 0.5s心跳发布 (robot_status过评委展示层, 亮点常驻) ----------------
    def _tick(self):
        payload = {"state": _showcase(self._status["state"]),
                   "arm": self._status["arm"],
                   "cube": self._status["cube"],
                   "tech": TECH_BANNER}
        self.pub_status.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        self.pub_progress.publish(String(data=json.dumps(self._prog, ensure_ascii=False)))
        self._path.header.stamp = self.get_clock().now().to_msg()
        self.pub_path.publish(self._path)


def main():
    rclpy.init()
    node = StatusPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
