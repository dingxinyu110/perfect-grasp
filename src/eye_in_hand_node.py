#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""eye_in_hand_node.py —— Eye-in-Hand 视觉定位节点 (v1)

功能: 彻底替代 grasp_test.py 里的盲抓死坐标
  1. 订阅 RGBD 相机彩色图 + 深度图 (/camera_rgbd/*)
  2. OpenCV HSV 阈值识别红/蓝方块 (红色跨0度两段 inRange + bitwise_or)
  3. 质心像素 + 深度 Z → 针孔模型反投影 → 相机光学系 3D 点
  4. TF2 变换到 base_link, 发布 /target_pose (PointStamped, 带时间戳)

════════════════════════════════════════════════════════════════════
⚠️⚠️⚠️  触 发 识 别 时 的 机 械 臂 姿 态 硬 性 要 求  ⚠️⚠️⚠️
  触发视觉识别时, 机械臂【必须】处于【垂直向下的标准悬停姿态】!
  原因: RGBD 相机刚性安装在 grasping_frame 上且光轴朝下, 只有
        机械臂垂直向下悬停时, 相机才正对地面方块, 识别与深度才有效.
  对应执行器流程: 导航停稳 → 机械臂伸到目标上方30cm悬停(垂直向下)
                  → 触发本节点识别 → 拿到 base_link 坐标 → 下探抓取
════════════════════════════════════════════════════════════════════

触发方式 (两种, 参数 continuous 控制):
  - continuous:=true (默认, 调试用): 每帧识别, 持续发布 /target_pose
  - 触发模式: 向 /vision_trigger 发 std_msgs/String, data="red"/"blue"/""(最大)
输出:
  /target_pose  (geometry_msgs/PointStamped)  目标在 base_link 下的 3D 坐标
  /vision_info  (std_msgs/String, JSON)       颜色/像素/面积/坐标, 面板可视化
  /detect_img   (sensor_msgs/Image)           标注图像 (publish_img:=true 时)
"""
import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from rclpy.time import Time
from cv_bridge import CvBridge

from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from geometry_msgs.msg import PointStamped

import tf2_ros
import tf2_geometry_msgs  # noqa: F401  注册 PointStamped 的 TF 转换


class EyeInHandNode(Node):
    def __init__(self):
        super().__init__("eye_in_hand_node")

        # ---------------- 参数位 ----------------
        # ⚠️ 真实话题名是双层前缀 (namespace=camera_name=camera_rgbd 拼接)!
        #    已用 ros2 topic list 在运行中的仿真上核实, 勿改回单层
        self.declare_parameter("color_topic", "/camera_rgbd/camera_rgbd/image_raw")
        self.declare_parameter("depth_topic", "/camera_rgbd/camera_rgbd/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera_rgbd/camera_rgbd/camera_info")
        # 相机内参: 默认 0.0 → 从 camera_info 话题读取一次; 填非0则强制覆盖
        self.declare_parameter("fx", 0.0)
        self.declare_parameter("fy", 0.0)
        self.declare_parameter("cx", 0.0)
        self.declare_parameter("cy", 0.0)
        # TF 帧: 光学帧(URDF中 gazebo 插件 frame_name) 与目标系
        self.declare_parameter("camera_frame", "camera_rgbd_frame_optical")
        self.declare_parameter("target_frame", "base_link")
        self.declare_parameter("min_area", 300.0)     # 轮廓面积阈值, 过滤噪点
        self.declare_parameter("continuous", True)    # True=持续识别发布; False=仅触发
        self.declare_parameter("publish_img", True)   # 是否发布标注图 /detect_img
        self.declare_parameter("depth_win", 5)        # 深度取值窗口(奇数, 中位数滤波)

        p = lambda n: self.get_parameter(n).value
        self._fx, self._fy = p("fx"), p("fy")
        self._cx, self._cy = p("cx"), p("cy")
        self._camera_frame = p("camera_frame")
        self._target_frame = p("target_frame")
        self._min_area = float(p("min_area"))
        self._continuous = bool(p("continuous"))
        self._publish_img = bool(p("publish_img"))
        self._win = max(1, int(p("depth_win")) | 1)   # 强制奇数

        self._bridge = CvBridge()
        self._tfbuf = tf2_ros.Buffer(cache_time=rclpy.duration.Duration(seconds=5.0))
        self._tfl = tf2_ros.TransformListener(self._tfbuf, self)

        # 传感器数据 QoS: best_effort 兼容 Gazebo 相机驱动
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST, depth=5)

        self._color = None      # (stamp, bgr图)
        self._depth = None      # (stamp, 深度图, encoding)
        self._info_done = self._intrinsics_ready()

        self.create_subscription(Image, p("color_topic"), self._on_color, sensor_qos)
        self.create_subscription(Image, p("depth_topic"), self._on_depth, sensor_qos)
        if not self._info_done:
            self.create_subscription(CameraInfo, p("camera_info_topic"),
                                     self._on_info, sensor_qos)
        self.create_subscription(String, "/vision_trigger", self._on_trigger, 10)

        self._pub_target = self.create_publisher(PointStamped, "/target_pose", 10)
        self._pub_info = self.create_publisher(String, "/vision_info", 10)
        self._pub_img = self.create_publisher(Image, "/detect_img", sensor_qos)

        # 持续模式: 10Hz 处理最新帧
        self.create_timer(0.1, self._process)

        self.get_logger().info(
            f"eye_in_hand_node 就绪 | 彩色:{p('color_topic')} 深度:{p('depth_topic')} "
            f"| TF: {self._camera_frame} -> {self._target_frame} "
            f"| 模式: {'持续识别' if self._continuous else '等待 /vision_trigger'}")

    # ---------------- 内参 ----------------
    def _intrinsics_ready(self):
        return all(v > 0 for v in (self._fx, self._fy, self._cx, self._cy))

    def _on_info(self, msg: CameraInfo):
        if self._info_done:
            return
        self._fx, self._fy = msg.k[0], msg.k[4]
        self._cx, self._cy = msg.k[2], msg.k[5]
        self._info_done = True
        self.get_logger().info(
            f"内参已从 camera_info 读取: fx={self._fx:.2f} fy={self._fy:.2f} "
            f"cx={self._cx:.2f} cy={self._cy:.2f}")

    # ---------------- 图像缓存 ----------------
    def _on_color(self, msg: Image):
        try:
            self._color = (msg.header, self._bridge.imgmsg_to_cv2(msg, "bgr8"))
        except Exception as e:
            self.get_logger().warn(f"彩色图转换失败: {e}")

    def _on_depth(self, msg: Image):
        try:
            d = self._bridge.imgmsg_to_cv2(msg, msg.encoding)
            self._depth = (msg.header, d, msg.encoding)
        except Exception as e:
            self.get_logger().warn(f"深度图转换失败: {e}")

    # ---------------- 触发 ----------------
    def _on_trigger(self, msg: String):
        """执行器悬停到位后调用: data='red'/'blue'/''(取最大目标)"""
        self._process(trigger_color=(msg.data or "").strip() or None)

    # ---------------- 主处理 ----------------
    def _process(self, trigger_color=None):
        if self._color is None or self._depth is None or not self._info_done:
            return
        if not self._continuous and trigger_color is None:
            return

        header, bgr = self._color
        d_header, depth, d_enc = self._depth

        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        # 红色: Hue 跨0度, 必须两段 inRange 后 bitwise_or 合并
        mask_r1 = cv2.inRange(hsv, np.array([0, 120, 80]), np.array([10, 255, 255]))
        mask_r2 = cv2.inRange(hsv, np.array([170, 120, 80]), np.array([180, 255, 255]))
        mask_red = cv2.bitwise_or(mask_r1, mask_r2)
        # 蓝色: Hue 100~125
        mask_blue = cv2.inRange(hsv, np.array([100, 120, 80]), np.array([125, 255, 255]))

        targets = []  # [(颜色, 面积, 质心u, 质心v)]
        for color, mask in (("red", mask_red), ("blue", mask_blue)):
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                           cv2.CHAIN_APPROX_SIMPLE)
            best, best_area = None, 0.0
            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < self._min_area:      # 过滤面积过小的噪点
                    continue
                if area > best_area:
                    m = cv2.moments(cnt)
                    if m["m00"] < 1e-6:
                        continue
                    best, best_area = (m["m10"] / m["m00"], m["m01"] / m["m00"], cnt), area
            if best:
                u, v, cnt = best
                targets.append((color, best_area, u, v))
                cv2.drawContours(bgr, [cnt], -1, (0, 255, 0), 2)
                cv2.circle(bgr, (int(u), int(v)), 5, (0, 255, 255), -1)
                cv2.putText(bgr, color, (int(u) + 8, int(v) - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        # 选择目标: 触发指定颜色优先; 否则取面积最大者
        chosen = None
        if trigger_color:
            chosen = next((t for t in targets if t[0] == trigger_color), None)
            if chosen is None:
                self.get_logger().warn(f"触发颜色 '{trigger_color}' 未识别到")
        elif targets:
            chosen = max(targets, key=lambda t: t[1])

        infos = []
        for color, area, u, v in targets:
            pt_base, z = self._pixel_to_base(u, v, depth, d_enc, header)
            infos.append({"color": color, "area": round(area, 1),
                          "u": round(u, 1), "v": round(v, 1),
                          "depth_m": None if z is None else round(z, 3),
                          "base": None if pt_base is None else
                                  [round(pt_base.point.x, 3),
                                   round(pt_base.point.y, 3),
                                   round(pt_base.point.z, 3)]})
        self._pub_info.publish(String(data=__import__("json").dumps(
            {"targets": infos, "chosen": chosen[0] if chosen else None},
            ensure_ascii=False)))

        if chosen:
            color, area, u, v = chosen
            pt_base, z = self._pixel_to_base(u, v, depth, d_enc, header)
            if pt_base is not None:
                self._pub_target.publish(pt_base)
                self.get_logger().info(
                    f"[{color}] 像素({u:.0f},{v:.0f}) 深度{z:.3f}m -> "
                    f"{self._target_frame}({pt_base.point.x:.3f}, "
                    f"{pt_base.point.y:.3f}, {pt_base.point.z:.3f})")

        if self._publish_img:
            self._pub_img.publish(self._bridge.cv2_to_imgmsg(bgr, "bgr8"))

    # ---------------- 像素 -> base_link ----------------
    def _pixel_to_base(self, u, v, depth, encoding, header):
        """质心像素 + 深度 -> 光学系3D -> TF -> base_link。返回 (PointStamped|None, Z|None)"""
        ui, vi = int(round(u)), int(round(v))
        h, w = depth.shape[:2]
        # 质心周围 win×win 窗口取深度中位数, 抗噪抗空洞
        x0, x1 = max(0, ui - self._win // 2), min(w, ui + self._win // 2 + 1)
        y0, y1 = max(0, vi - self._win // 2), min(h, vi + self._win // 2 + 1)
        win = depth[y0:y1, x0:x1].astype(np.float64)
        if encoding == "16UC1":          # 真实深度相机: 单位毫米
            win = win * 0.001            # ⚠️ 毫米 -> 米
        # Gazebo 仿真: 32FC1 本身已是米, 无需转换
        win = win[np.isfinite(win) & (win > 0.05) & (win < 8.0)]
        if win.size == 0:
            self.get_logger().warn("深度窗口无有效值")
            return None, None
        z = float(np.median(win))

        # 针孔模型反投影 (光学系: x右 y下 z前)
        x = (u - self._cx) * z / self._fx
        y = (v - self._cy) * z / self._fy

        pt = PointStamped()
        pt.header.frame_id = self._camera_frame
        pt.header.stamp = header.stamp   # ⚠️ 带图像时间戳, 保证 TF 取同一时刻
        pt.point.x, pt.point.y, pt.point.z = x, y, z
        try:
            out = self._tfbuf.transform(pt, self._target_frame,
                                        timeout=rclpy.duration.Duration(seconds=0.2))
            return out, z
        except Exception as e:
            # 时间戳外推失败(图像略旧/TF未就绪) → 退化为最新TF再试一次
            try:
                pt.header.stamp = Time().to_msg()
                out = self._tfbuf.transform(pt, self._target_frame,
                                            timeout=rclpy.duration.Duration(seconds=0.2))
                return out, z
            except Exception:
                self.get_logger().warn(f"TF 变换失败: {e}")
                return None, z


def main(args=None):
    rclpy.init(args=args)
    node = EyeInHandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
