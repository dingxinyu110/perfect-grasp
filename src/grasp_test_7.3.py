#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""导航抓取执行器 (峻峻7.3 实战融合版) —— 7.1底座 + 7.2死动作抓放 + 任务1~4安全视觉改造
=====================================================================================
融合说明:
  底座(7.1 grasp_test.py 原样保留): teleport三重物理重置 / Nav2导航 go_to 返回(ok,yaw)元组
    / AMCL重定位 / 强制停稳 / yaw微调 / 慢速接近 / ATTACHLINK吸附
  抓放(7.2 grasp_test_7.2.py 无缝嵌入): blind_align真值粗对位 → dead_grasp死动作抓
    → Nav2带球搬运 → dead_place死动作放, if-else状态机
  接口统一(7.3解决的两个致命差异):
    ① go_to() 一律用7.1的 (ok, yaw) 元组返回, run_single内两处调用做元组解包
    ② 指令一律吃7.2标准JSON [{"color":"red","zone":"A","count":1}] (旧格式[red,1,A]兜底)
  视觉沿革: 7.3剔除了旧视觉伺服废代码(visual_servo_grasp/vision_align/grasp_and_verify);
    任务4重新轻量接入视觉 —— 只订阅 /vision_info 做抓取前精对位, 非伺服追踪

主流程状态机 (每轮, 含任务1~4改造):
  NAV_CUBE(前往目标: 臂收HOME → Nav2(w2m补偿)到方块0.8m安全点 → 停稳
           → [任务3]摆OBSERVE拍照姿态单拍相机 → 收臂)
    → ALIGN(真值粗对位: gz真值yaw调姿 + 慢速接近到臂展0.405m)
    → GRASP(正在抓取: [任务4]相机精对位修最后几厘米(失败退回真值老路)
           → 伸展→下降→闭合0.030 → [任务1]双闸(夹爪读数0.026~0.034 + 末端距方块<5cm)
           → ATTACHLINK(须真成功) → 抬起 → [任务2]抬起验收(方块真被带起))
    → NAV_ZONE(前往放置区: 后退0.5m脱离 + Nav2(w2m补偿)到放置区前)
    → PLACE(正在放置: 下降 → [任务2]DETACHLINK释放验收 → 张爪 → 收臂
           → [任务2]落点验收(距放置区<0.8m且已落地, 不过判FAIL))
    → DONE / FAIL;  指令 count>1 自动循环

任务1~4改造摘要 (2026-10-19, 详细备份见同目录 bak_task1/3/4):
  任务1 防虚空吸附: 吸附前双闸校验, attach成功判定改严(旧版"success"子串连False都算成功)
  任务2 三段验收闭环: 抬起验收+释放验收+落点验收, 全部与成败挂钩(旧版放偏也报DONE)
  任务3 拍照姿态矫正: 触发前摆OBSERVE(镜头朝下), 视觉节点改单拍模式(连续识别name实相符)
  任务4 视觉精对位: GRASP前用相机/vision_info修最后几厘米, 三道防呆, 失败退回真值老路

指令来源: 订阅 /task_command (task_parser_deepseek 发布的标准JSON)
状态反馈: 全程发布 /task_progress (Foxglove状态面板/评分项6)
坐标表 (硬编码, 2026-10-18 gz CLI实测真值):
  方块: x=-1.5..-1.9 (10cm间距), 红 y=+1.0 / 蓝 y=-1.0
  放置区: A(5,-11) B(5,-12) C(5,-13)

[7.3.1 极速冷启动] 开机瘦身: 删teleport三件套(①10方块DETACHLINK ②机器人复位 ③gz CLI方块复位
  —— 冷启动Gazebo全新世界, 机器人本在(0,0)/方块本在初始位/夹爪本空; run_single每轮真值刷新防抓空),
  删首轮reinit_localization(守门员刚确认定位), nav_init加60s硬超时(超时报错退出, 绝不死等)
[7.3.2] 弃用 waitUntilNav2Active (lifecycle服务调用对执行器参与者必现静默死等),
  nav_init 改双判据直连: ①/amcl_pose首帧 ②navigate_to_pose动作服务器可连接, 各60s硬超时
[7.3.3 机械臂防抖] 底座移动时机械臂死锁不动: NAV_CUBE发车前强制臂回HOME(阻塞等完成);
  到安全点后先过停稳校验(odom |v|,|w|<0.01持续1s), 达标才单拍相机(/vision_trigger)并进ALIGN/GRASP;
  GRASP/PLACE臂动前wait_standstill强制停稳不变(2026-10-20起无超时兜底, 必真停稳才放行); 全程无移动中视觉追踪(算力保护)
[7.3.4 真值误差解耦] 建图与仿真世界有固定平移偏差T(实测~1.8m), 旧版把gz世界真值直接贴map
  标签下发 → Nav2以为到了, 物理冲过头。现: ①go_to目标点一律先过w2m(世界-T)再发, 单段直达不拆点,
  yaw锁定approach_yaw; ②T=gz真值-belief, 静止时belief被守门员钉在(0,0)测不准 → 每次导航到位后
  用feedback位姿+gz真值顺手刷新(absorb_offset, 首次到位无条件定稿); ③4处AMCL注入初值统一过w2m,
  系统只留map一套坐标; ④Nav2拒收目标(落障碍)→目标后退0.5m重发一次, 再败本轮放弃(弃原retry×2
  时间黑洞); ⑤到位兜底0.35m→1.0m: 0.5~1m内算成功, 余量交Eye-in-Hand视觉微调; ⑥补抓goToPose
  返回值: 拒收时result_future/feedback是上次缓存, 不判会假成功
"""
import math
import os
import time
import sys
import json
import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from gazebo_msgs.srv import GetModelState, SetModelState, SetEntityState
from gazebo_msgs.msg import ModelStates
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import tf2_ros


# 坐标表 —— 2026-10-18 gz CLI 实测真值 (offic_room.world <state>快照段):
#   方块: 10cm间距集群 x=-1.5..-1.9, 红 y=+1.0 蓝 y=-1.0
#   放置区: A(5,-11) B(5,-12) C(5,-13) 房间南区
RED_CUBES = {i: (-1.5 - (i - 1) * 0.1, 1.0) for i in range(1, 6)}
BLUE_CUBES = {i: (-1.5 - (i - 1) * 0.1, -1.0) for i in range(1, 6)}
ZONES = {"A": (5.0, -11.0), "B": (5.0, -12.0), "C": (5.0, -13.0)}

VERSION = "v3.4-真值误差解耦版(峻峻7.3.4: 世界→map补T/w2m单一口径+拒收后退0.5m重发+1.0m视觉兜底)+任务1(防虚空双闸)+任务2(三段验收闭环)+任务3(OBSERVE拍照姿态+单拍模式)+任务4(视觉精对位)+任务5(抓取后视觉校验+底盘重试闭环)"


class MS:
    """任务状态机状态值 (每次切换打印日志并同步 /task_progress, Foxglove可见)"""
    NAV_CUBE = "正在前往目标"      # ① Nav2(w2m补偿)到方块安全点 + 到站单拍(任务3)
    ALIGN = "对位调姿"             # ② gz真值yaw调姿 + 慢速接近到臂展距离(粗对位)
    GRASP = "正在抓取"             # ③ 任务4视觉精对位 → 死动作+任务1双闸+任务2抬起验收
    NAV_ZONE = "正在前往放置区"    # ④ 后退脱离 + 带球Nav2到放置区
    PLACE = "正在放置"             # ⑤ 死动作+任务2释放验收/落点验收, 不过判FAIL
    DONE = "本轮完成"
    FAIL = "本轮失败"


# ---------------- 机械臂/夹爪 死动作构型 (7.2实测同一套角度) ----------------
ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
HOME = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]               # 收臂
OBSERVE = [0.0, 0.3, 1.4, 0.0, -1.4, 0.0]           # 伸展(前伸斜下, 抓取前探出)
GRASP = [0.0, 1.15, 1.22, 0.0, -0.3, 0.0]          # [O2] 下探到位(实测探针选定): 指尖z=0.0101环抱3cm方块中腰, 离地10mm防铲; 旧[1.0,1.17]指尖悬空8.7cm纯靠吸附
LIFT = [0.0, 0.5, 1.2, 0.0, -1.0, 0.0]              # 抬起(搬运构型)
GRIPPER_OPEN = 0.0                                   # 夹爪张开
GRIPPER_CLOSE = 0.030                                # [F4] 夹爪闭合(开口~6cm轻触3cm方块, 不硬压; 旧0.02过压缩, 解除吸附瞬间弹弓弹飞方块)
REACH = 0.369                                        # [O2] 抓取时底盘距方块距离 = 新GRASP指袋中心实测前伸(探针TF实测0.369m; 旧0.405对应旧臂展)
SAFE_DIST = 0.8                                      # Nav2安全点距方块距离


class MissionController(Node):
    def __init__(self):
        super().__init__("mission_controller")
        self.nav = BasicNavigator()
        self.tfbuf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfbuf, self)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_progress = self.create_publisher(String, "/task_progress", 10)
        # [7.3.3] Eye-in-Hand单拍触发: 到底停稳后才发, 底座移动全程绝不触发(禁动态视觉追踪)
        self.pub_vision = self.create_publisher(String, "/vision_trigger", 10)
        # 状态反馈(评分项6): 面板显示 工作状态/机械臂状态/任务进度
        self.t0 = time.time()
        self.progress = {
            "task": "--", "cube": "--", "zone": "--",
            "done": 0, "total": 0, "ok": 0, "fail": 0,
            "elapsed": 0, "remain": 300,
            "state": "待命",       # 工作状态: 正在前往目标/正在抓取/正在前往放置区/正在放置...
            "arm": "收起",         # 机械臂状态: 抓取中/搬运中/放置中/收起
        }
        # 订阅/model_states: gz真值(机器人+方块+放置区), 盲对位/慢速接近的数据源
        self._ms_lock = threading.Lock()
        self._ms = None
        self._ms_sub = self.create_subscription(ModelStates, "/model_states", self._ms_cb, 10)

        # 机械臂/夹爪 action client
        self.arm_ac = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.grp_ac = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        # 服务
        self.get_model = self.create_client(GetModelState, "/gazebo/get_model_state")
        self.set_state = self.create_client(SetModelState, "/gazebo/set_model_state")
        self.set_entity = self.create_client(SetEntityState, "/set_entity_state")
        # 强制停稳判断数据源: /odom 速度缓存 (线速度v + 角速度w)
        self.odom_vel = None
        self.create_subscription(
            Odometry, "/odom",
            lambda m: setattr(self, "odom_vel", (m.twist.twist.linear.x, m.twist.twist.angular.z)), 10)
        # [任务1·防虚空吸附] 夹爪关节实际位置缓存: 吸附前校验finger_joint1真实读数, 防"夹空气也吸附"
        self._js_lock = threading.Lock()
        self._finger = None
        self._arm_js = {}                          # [O1] 臂6关节最新位置缓存 (同位姿免动用)
        self.create_subscription(JointState, "/joint_states", self._js_cb, 10)
        # [任务4·视觉精对位] 视觉识别结果JSON(/vision_info, 含全部目标的base_link坐标):
        # GRASP前相机精对位的数据源; _vinfo_seq序号防"拿上一轮的旧帧当新测量"
        self._vinfo_lock = threading.Lock()
        self._vinfo = None
        self._vinfo_seq = 0
        self.create_subscription(String, "/vision_info", self._vinfo_cb, 10)
        # [7.3.4] map↔world 平移误差T = gz真值 - belief (nav_init静态初测, go_to到位后absorb定稿)
        self.dx = 0.0
        self.dy = 0.0
        self._t_confident = False

    # ---------------- 状态反馈 ----------------
    def publish_progress(self, state=None, arm=None, task=None, cube=None, zone=None,
                         done=None, total=None, ok=None, fail=None):
        """发布任务进度+工作状态+机械臂状态到 /task_progress (可视化面板/评分项6)"""
        p = self.progress
        if state is not None:
            p["state"] = state
        if arm is not None:
            p["arm"] = arm
        if task is not None:
            p["task"] = task
        if cube is not None:
            p["cube"] = cube
        if zone is not None:
            p["zone"] = zone
        if done is not None:
            p["done"] = done
        if total is not None:
            p["total"] = total
        if ok is not None:
            p["ok"] = ok
        if fail is not None:
            p["fail"] = fail
        p["elapsed"] = round(time.time() - self.t0)
        p["remain"] = max(0, int(300 - (time.time() - self.t0)))
        try:
            self.pub_progress.publish(String(data=json.dumps(p, ensure_ascii=False)))
        except Exception:
            pass

    def phase(self, state, arm=None, **kw):
        """关键阶段切换统一入口: 日志打印 + /task_progress 同步发布 (终端与面板严格同源)"""
        self.get_logger().info(f"━━━ [阶段] {state} ━━━")
        self.publish_progress(state=state, arm=arm, **kw)

    def wait_standstill(self, timeout=None):
        """强制停稳: /odom |v|<0.01 且 |w|<0.01 持续满1秒才放行 (机械臂任何动作前必须调用)。
        ⚠️ 2026-10-20用户拍板: 彻底移除15s/6s超时强制放行兜底, 无逃生门 —— 必须真停稳才放行。
        (timeout形参保留仅为兼容旧调用, 一律忽略)"""
        still_since = None
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.odom_vel is None:
                continue
            v, w = self.odom_vel
            if abs(v) < 0.01 and abs(w) < 0.01:
                if still_since is None:
                    still_since = time.time()
                elif time.time() - still_since >= 1.0:
                    self.get_logger().info(f"[停稳] |v|={abs(v):.3f} |w|={abs(w):.3f} 持续1s ✅ 放行机械臂")
                    return True
            else:
                still_since = None
        return False

    # ---------------- 物理重置 (7.1底座原样: set_entity → 旧SetModelState → gz CLI 三路径) ----------------
    def teleport(self, x, y, yaw=0.0, reset_cubes=True):
        """用Gazebo把机器人模型移回指定位置(物理重置); 同步复位10个方块到初始集群(防上轮残留卡死)"""
        from gazebo_msgs.msg import EntityState
        if reset_cubes:
            for i in range(1, 6):
                for cname in ("red_cube_%d" % i, "blue_cube_%d" % i):
                    try:
                        self.attach(cname, on=False)
                    except Exception:
                        pass
        if self.set_entity.wait_for_service(timeout_sec=1.0):
            req = SetEntityState.Request()
            st = EntityState()
            st.name = "six_arm"
            st.pose.position.x = float(x)
            st.pose.position.y = float(y)
            st.pose.position.z = 0.0
            st.pose.orientation.z = math.sin(yaw / 2)
            st.pose.orientation.w = math.cos(yaw / 2)
            st.reference_frame = "world"
            req.state = st
            f = self.set_entity.call_async(req)
            rclpy.spin_until_future_complete(self, f, timeout_sec=5)
            if f.result() and f.result().success:
                self.get_logger().info(f"[重置] 机器人 -> ({x},{y}): 成功(set_entity_state)")
                if reset_cubes:
                    self._reset_cubes_entity()
                return True
        # 路径②: 旧版服务 (存在才用, 防超时future毒化执行器)
        if self.set_state.wait_for_service(timeout_sec=1.0):
            req = SetModelState.Request()
            req.model_state.model_name = "six_arm"
            req.model_state.pose.position.x = x
            req.model_state.pose.position.y = y
            req.model_state.pose.position.z = 0.0
            req.model_state.pose.orientation.z = math.sin(yaw / 2)
            req.model_state.pose.orientation.w = math.cos(yaw / 2)
            f = self.set_state.call_async(req)
            rclpy.spin_until_future_complete(self, f, timeout_sec=5)
            if f.result():
                ok = bool(f.result().success)
                self.get_logger().info(f"[重置] 机器人 -> ({x},{y}): {'成功' if ok else '失败'}")
                return ok
        # 路径③: gz CLI 兜底 (offic_room.world实测可用)
        self.get_logger().info("[重置] ROS服务不可用, 改用 gz CLI 物理重置")
        import subprocess as _sp

        def _gz_tp(name, px, py, pz, pyaw):
            try:
                _sp.run(["bash", "-c",
                         f"gz model -m {name} -x {px} -y {py} -z {pz} -R 0 -P 0 -Y {pyaw}"],
                        capture_output=True, timeout=10)
            except Exception:
                pass
        _gz_tp("six_arm", x, y, 0.0, yaw)
        if reset_cubes:
            for i in range(1, 6):
                rx = -1.5 - 0.1 * (i - 1)
                _gz_tp("red_cube_%d" % i, rx, 1.0, 0.015, 0.0)
                _gz_tp("blue_cube_%d" % i, rx, -1.0, 0.015, 0.0)
            self.get_logger().info("[重置] gz CLI: 10个方块已复位")
        return True

    def _reset_cubes_entity(self):
        from gazebo_msgs.msg import EntityState
        for i in range(1, 6):
            rx = -1.5 - 0.1 * (i - 1)
            for cname, cy in (("red_cube_%d" % i, 1.0), ("blue_cube_%d" % i, -1.0)):
                rq = SetEntityState.Request()
                rs = EntityState()
                rs.name = cname
                rs.pose.position.x = rx
                rs.pose.position.y = cy
                rs.pose.position.z = 0.05
                rs.pose.orientation.w = 1.0
                rs.reference_frame = "world"
                rq.state = rs
                rf = self.set_entity.call_async(rq)
                rclpy.spin_until_future_complete(self, rf, timeout_sec=2)
        self.get_logger().info("[重置] 10个方块已复位到初始集群")

    # ---------------- 导航 (7.1底座原样, go_to返回(ok,yaw)元组) ----------------
    # ---- [7.3.4] 真值误差解耦: 世界系(gz真值/硬编码表) → map系 唯一换算口 ----
    def w2m(self, x, y):
        """世界坐标 → map坐标: 减去平移误差T (所有下发Nav2的目标点/AMCL注入初值必经此口)"""
        return x - self.dx, y - self.dy

    def absorb_offset(self, bx, by):
        """导航到位后顺势定稿/刷新T: T = gz真值 - belief(map)
        首测无条件采纳(静止时belief被守门员钉在(0,0)测不准, 一动才吸附地图); 之后限1.0m连续性防野值"""
        rp = self.get_model_pose("six_arm")
        if not rp:
            return
        ndx, ndy = rp[0] - bx, rp[1] - by
        if not self._t_confident:
            self.dx, self.dy = ndx, ndy
            self._t_confident = True
            self.get_logger().info(f"[误差T] 首段到位定稿: dx={self.dx:+.3f} dy={self.dy:+.3f}")
        elif math.hypot(ndx - self.dx, ndy - self.dy) < 1.0:
            self.dx, self.dy = ndx, ndy
            self.get_logger().info(f"[误差T] 刷新: dx={self.dx:+.3f} dy={self.dy:+.3f}")
        else:
            self.get_logger().warn(f"[误差T] 新采样({ndx:+.2f},{ndy:+.2f})跳变>1.0m, 拒收防野值")

    def nav_init(self):
        """[7.3.2] 弃用 BasicNavigator.waitUntilNav2Active (本机lifecycle服务调用对执行器参与者
        必现静默死等, 两轮实录: 13分钟 + 60s超时被处决) —— 改用本节点双判据直连检测(顺带自检参与者健康):
          ① /amcl_pose 首帧 (证明: 我能收话题 + AMCL定位活着)
          ② navigate_to_pose 动作服务器可连接 (证明: 我能连服务 + 导航真可用)
        各60s硬超时, 任一不过立即报错退出
        [7.3.4] ③静态初测误差T(仅诊断: 静止时belief被守门员钉在(0,0), T≈0属预期,
          权威T由go_to首段到位后absorb定稿) → ④起点按 w2m(0,0) 补偿注入(替换旧版裸注(0,0))"""
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav2_msgs.action import NavigateToPose
        # [7.3.4-hotfix] 先补偿注入起点唤醒AMCL: 守门员退出后/amcl_pose静默(静止不更新),
        # 不先注入①永远等不到帧(v3.4首跑executor 60s饿死的根因); 等待中每3s补发防丢(学守门员)
        mx, my = self.w2m(0.0, 0.0)
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x = mx
        p.pose.position.y = my
        p.pose.orientation.w = 1.0
        p.header.stamp = self.get_clock().now().to_msg()
        self.nav.setInitialPose(p)
        # ① /amcl_pose 首帧 (本节点直连订阅, 60s硬超时, 每3s补发初始位姿唤醒AMCL)
        got = []
        sub = self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", lambda m: got.append(m), 10)
        t0 = time.time()
        last_inj = t0
        while not got and time.time() - t0 < 60 and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.5)
            if time.time() - last_inj > 3.0:
                self.nav.setInitialPose(p)
                last_inj = time.time()
        self.destroy_subscription(sub)
        if not got:
            self.get_logger().error("[导航初始化] 60s未收到/amcl_pose (定位未就绪或本节点DDS异常), 报错退出!")
            os._exit(2)
        self.get_logger().info("[导航初始化] ① /amcl_pose在发 ✅ (AMCL定位活着)")
        # ② navigate_to_pose 动作服务器可连接 (60s硬超时)
        ac = ActionClient(self, NavigateToPose, "navigate_to_pose")
        t0 = time.time()
        while not ac.wait_for_server(timeout_sec=2.0):
            if time.time() - t0 > 60:
                self.get_logger().error("[导航初始化] 60s连不上 navigate_to_pose 动作服务器, 报错退出!")
                os._exit(2)
            self.get_logger().warn("[导航初始化] 等待 navigate_to_pose 动作服务器...")
        self.get_logger().info("[导航初始化] ② navigate_to_pose动作服务器在线 ✅")
        # ③ [7.3.4] 静态初测T (诊断): 用①收到的amcl帧 + gz真值
        ap = got[-1].pose.pose
        rp = self.get_model_pose("six_arm")
        if rp:
            self.dx = rp[0] - ap.position.x
            self.dy = rp[1] - ap.position.y
            self.get_logger().info(f"[误差T] 静态初测: dx={self.dx:+.3f} dy={self.dy:+.3f}"
                                   " (静止belief锚在(0,0), ≈0属预期; 首段到位后自动定稿)")
        else:
            self.get_logger().warn("[误差T] 无gz真值, T=0 起步; 首段到位后自动定稿")
        # ④ [7.3.4] 起点按补偿注入: 物理(0,0,yaw=0) → map (系统只留map一套坐标)
        mx, my = self.w2m(0.0, 0.0)
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x = mx
        p.pose.position.y = my
        p.pose.orientation.w = 1.0
        self.nav.setInitialPose(p)
        self.get_logger().info(f"[导航初始化] ④ 起点注入 map({mx:.2f},{my:.2f}) ✅ —— Nav2可用, 发车!")

    def reinit_localization(self, mx, my, myaw):
        """任务间重置AMCL定位: 用已知map坐标重设初值, 防odom漂移累积 (初值异常直接拒绝)"""
        if abs(mx) > 100 or abs(my) > 100:
            self.get_logger().error(f"[定位] 初值异常({mx:.1f},{my:.1f}), 拒绝重定位")
            return False
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x = mx
        p.pose.position.y = my
        p.pose.orientation.z = math.sin(myaw / 2)
        p.pose.orientation.w = math.cos(myaw / 2)
        self.nav.setInitialPose(p)
        from geometry_msgs.msg import PoseWithCovarianceStamped
        got = []

        def pc(msg):
            got.append(msg)

        sub = self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", pc, 10)
        t0 = time.time()
        stable = 0
        while time.time() - t0 < 6.0:
            rclpy.spin_once(self, timeout_sec=0.2)
            if got:
                p2 = got[-1].pose.pose.position
                if len(got) > 1:
                    p1 = got[-2].pose.pose.position
                    d = math.hypot(p2.x - p1.x, p2.y - p1.y)
                    stable = stable + 1 if d < 0.05 else 0
                else:
                    stable = 1
                if stable >= 3:
                    break
        self.destroy_subscription(sub)
        self.get_logger().info(f"[定位] 重置到 map({mx:.2f},{my:.2f}) yaw={math.degrees(myaw):.0f}°")
        return True

    def go_to(self, x, y, yaw, retreated=False):
        """Nav2导航到 map(x,y,yaw) [⚠️调用前必须过w2m]: 300s绝对超时 + 60s卡死检测
        + Nav2报败但belief距目标<1.0m兜底视为成功(0.5~1m余量交Eye-in-Hand视觉微调)
        + 失败(含Nav2拒收目标点)时目标沿接近反方向后退0.5m重发一次, 再败放弃(7.3.4弃retry×2时间黑洞)
        + 到位后顺手用belief+gz真值刷新误差T(absorb_offset)
        ⚠️ 一律返回 (ok, yaw_now) 元组 (7.1格式), 调用方自行解包"""
        self.get_logger().info(f"[导航] -> map({x:.2f}, {y:.2f}) yaw={math.degrees(yaw):.0f}°")
        g = PoseStamped()
        g.header.frame_id = "map"
        g.pose.position.x = x
        g.pose.position.y = y
        g.pose.orientation.z = math.sin(yaw / 2)
        g.pose.orientation.w = math.cos(yaw / 2)
        self.get_logger().info(f"[DEBUG] 准备发送目标点: x={x:.3f}, y={y:.3f}, yaw={math.degrees(yaw):.1f}° (frame_id={g.header.frame_id})")
        ok = False
        last_pose = None
        timed_out = False
        if not self.nav.goToPose(g):
            # ★[7.3.4]拒收必须显式判: goToPose返回False时 result_future/feedback 仍是上一次缓存,
            #   不判会误吃旧成功结果(隐性假成功)
            self.get_logger().warn("[导航] ⚠️ Nav2拒收目标点(疑似落入障碍/膨胀层)")
        else:
            t0 = time.time()
            while time.time() - t0 < 5:
                fb = self.nav.getFeedback()
                if fb is not None and fb.current_pose:
                    break
                rclpy.spin_once(self, timeout_sec=0.1)
            nav_t0 = time.time()
            last_pos = None
            stuck_since = None
            while not self.nav.isTaskComplete():
                if time.time() - nav_t0 > 300:
                    self.get_logger().warn("[导航] 超时300s, 取消")
                    try:
                        self.nav.cancelTask()
                    except Exception:
                        pass
                    timed_out = True
                    break
                fb = self.nav.getFeedback()
                if fb is not None and fb.current_pose:
                    last_pose = fb.current_pose.pose
                    p = last_pose.position
                    if last_pos is not None:
                        d = math.hypot(p.x - last_pos[0], p.y - last_pos[1])
                        if d < 0.05:
                            if stuck_since is None:
                                stuck_since = time.time()
                            elif time.time() - stuck_since > 60:
                                self.get_logger().warn("[导航] 位置60s未变化(卡死), 取消")
                                try:
                                    self.nav.cancelTask()
                                except Exception:
                                    pass
                                timed_out = True
                                break
                        else:
                            stuck_since = None
                    last_pos = (p.x, p.y)
                rclpy.spin_once(self, timeout_sec=0.2)
            r = TaskResult.FAILED if timed_out else self.nav.getResult()
            ok = (r == TaskResult.SUCCEEDED)
            if not ok and last_pose is not None:
                lx, ly = last_pose.position.x, last_pose.position.y
                pos_err = math.hypot(lx - x, ly - y)
                q = last_pose.orientation
                yaw_now = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
                yaw_err = abs((yaw_now - yaw + math.pi) % (2*math.pi) - math.pi)
                if pos_err < 1.0:   # [7.3.4] 目标0.5~1m内即算成功, 余量交视觉微调
                    self.get_logger().warn(f"[导航兜底] 未报告成功但已到目标{pos_err:.2f}m内(<1.0m), 视为成功")
                    if yaw_err > 0.30:
                        self.get_logger().info(f"[yaw兜底] 原地旋转修正{yaw_err:.2f}rad")
                        delta = yaw - yaw_now
                        delta = (delta + math.pi) % (2*math.pi) - math.pi
                        self.yaw_adjust_by(delta)
                    ok = True
            if ok and last_pose is not None:
                self.absorb_offset(last_pose.position.x, last_pose.position.y)
        if not ok and not retreated:
            # [7.3.4] 容错: 目标点沿接近反方向后退0.5m重发一次(防撞/拒收); 重发前补偿真值重定位锚回map系
            self.get_logger().warn("[导航] 失败, 目标后退0.5m重发一次(仍败则本轮放弃)")
            try:
                self.nav.cancelTask()
            except Exception:
                pass
            time.sleep(1.0)
            rp = self.get_model_pose("six_arm")
            if rp:
                mx, my = self.w2m(rp[0], rp[1])          # gz真值 → map
                self.reinit_localization(mx, my, rp[2])
            else:
                pos, yaw_o = self.robot_pose()
                if pos:
                    self.reinit_localization(pos.x - self.dx, pos.y - self.dy, yaw_o)   # odom≈世界 → map
                else:
                    ap = self.read_amcl_pose()
                    if ap:
                        self.reinit_localization(ap[0], ap[1], ap[2])                   # amcl本就在map系
            rx = x - 0.5 * math.cos(yaw)
            ry = y - 0.5 * math.sin(yaw)
            return self.go_to(rx, ry, yaw, retreated=True)
        self.get_logger().info(f"[导航] 结果: {'成功' if ok else '失败'}")
        if last_pose:
            p = last_pose.position
            q = last_pose.orientation
            yaw_now = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.get_logger().info(f"[到位] Nav2报告: x={p.x:.3f} y={p.y:.3f} yaw={math.degrees(yaw_now):.1f}°")
            return ok, yaw_now
        return ok, None

    def robot_pose(self):
        """读取机器人当前位姿(odom系)"""
        for _ in range(20):
            try:
                t = self.tfbuf.lookup_transform("odom", "base_footprint", rclpy.time.Time())
                pos = t.transform.translation
                rot = t.transform.rotation
                yaw = math.atan2(2 * (rot.w * rot.z + rot.x * rot.y), 1 - 2 * (rot.y * rot.y + rot.z * rot.z))
                return pos, yaw
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.3)
        self.get_logger().warn("读位姿失败")
        return None, None

    def read_amcl_pose(self):
        """读取当前AMCL位姿(map帧), 导航失败重试时用于重定位初值"""
        from geometry_msgs.msg import PoseWithCovarianceStamped
        got = []

        def cb(msg):
            got.append(msg)

        sub = self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", cb, 10)
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.1)
            if got:
                break
        self.destroy_subscription(sub)
        if got:
            p = got[-1].pose.pose
            q = p.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return p.position.x, p.position.y, yaw
        return None

    def read_yaw_odom(self):
        pos, yaw = self.robot_pose()
        return yaw

    def backup(self, dist=0.3):
        """开环后退dist米 (脱离方块集群/放置区, 防Nav2从障碍旁起航无路)"""
        self.get_logger().info(f"[退避] 后退{dist:.1f}m")
        time.sleep(1.5)  # 等Nav2完全释放cmd_vel
        msg = Twist()
        msg.linear.x = -0.25
        t0 = time.time()
        while time.time() - t0 < dist / 0.25 + 0.3:
            self.cmd_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.cmd_pub.publish(Twist())
        time.sleep(0.5)

    def yaw_adjust_by(self, delta):
        """原地旋转微调: 旋转delta弧度(增量, 基于odom), P闭环"""
        if delta is None or abs(delta) < 0.03:
            return True
        self.get_logger().info(f"[yaw微调] 旋转 {math.degrees(delta):.1f}°")
        time.sleep(2.0)  # 等Nav2完全释放cmd_vel
        start_yaw = None
        goal_yaw = None
        for i in range(600):
            y = self.read_yaw_odom()
            if y is None:
                return False
            if start_yaw is None:
                start_yaw = y
                goal_yaw = start_yaw + delta
            err = (goal_yaw - y + math.pi) % (2 * math.pi) - math.pi
            if abs(err) < 0.025:
                break
            w = max(-0.6, min(0.6, 1.2 * err))
            msg = Twist()
            msg.angular.z = w
            self.cmd_pub.publish(msg)
            time.sleep(0.05)
        self.cmd_pub.publish(Twist())
        time.sleep(0.5)
        return True

    # ---------------- 机械臂/夹爪 ----------------
    def arm_move(self, positions, dur=3.0):
        # [O1] 同位姿免动: 已在目标位姿则跳过(省一次dur秒无谓轨迹 —— 伺服与抓取衔接不再反复抬头低头)
        if self._at_pose(positions):
            self.get_logger().info("[臂动作] 已在目标位姿, 跳过(省时) [O1]")
            return 0
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = positions
        pt.time_from_start = Duration(seconds=dur).to_msg()
        g.trajectory.points = [pt]
        f = self.arm_ac.send_goal_async(g)
        rclpy.spin_until_future_complete(self, f, timeout_sec=6)
        gh = f.result()
        d = gh.get_result_async()
        rclpy.spin_until_future_complete(self, d, timeout_sec=dur + 8)
        return d.result().result.error_code

    def gripper(self, pos, dur=1.0):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ["finger_joint1"]
        pt = JointTrajectoryPoint()
        pt.positions = [pos]
        pt.time_from_start = Duration(seconds=dur).to_msg()
        g.trajectory.points = [pt]
        f = self.grp_ac.send_goal_async(g)
        rclpy.spin_until_future_complete(self, f, timeout_sec=5)
        gh = f.result()
        d = gh.get_result_async()
        rclpy.spin_until_future_complete(self, d, timeout_sec=dur + 6)
        return d.result().result.error_code

    def attach(self, cube_name, on=True):
        """ATTACHLINK吸附 / DETACHLINK释放 (linkattacher服务, ros2 CLI调用+重试)"""
        srv_name = "/ATTACHLINK" if on else "/DETACHLINK"
        srv_type = "linkattacher_msgs/srv/AttachLink" if on else "linkattacher_msgs/srv/DetachLink"
        import subprocess, time as _t
        cmd = f"ros2 service call {srv_name} {srv_type} \"{{model1_name: 'six_arm', link1_name: 'link6', model2_name: '{cube_name}', link2_name: 'link'}}\""
        for attempt in range(3):
            try:
                r = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, timeout=15)
            except subprocess.TimeoutExpired:
                self.get_logger().warn(f"[{'吸附' if on else '释放'}] {cube_name} 第{attempt+1}次超时, 重试")
                _t.sleep(2)
                continue
            # [任务1·防假成功] 严格判定: 必须明确返回success=True (旧版"success"子串连success=False都判成功)
            ok = ("success=True" in r.stdout) or ("success: true" in r.stdout.lower())
            self.get_logger().info(f"[{'吸附' if on else '释放'}] {cube_name}: {'成功' if ok else '?'}")
            if ok:
                return True
            _t.sleep(2)
        return False

    # ---------------- gz真值 ----------------
    def _ms_cb(self, msg):
        with self._ms_lock:
            self._ms = msg

    def get_model_pose(self, name):
        """从/model_states缓存获取模型位姿(x, y, yaw); 无缓存返回None"""
        with self._ms_lock:
            ms = self._ms
        if not ms:
            return None
        for n, p in zip(ms.name, ms.pose):
            if n == name:
                yaw = math.atan2(2 * (p.orientation.w * p.orientation.z + p.orientation.x * p.orientation.y),
                                 1 - 2 * (p.orientation.y ** 2 + p.orientation.z ** 2))
                return (p.position.x, p.position.y, yaw)
        return None

    def get_model_xyz(self, name):
        """从/model_states缓存获取模型位置(x, y, z); 无缓存返回None ([任务1]距离校验用)"""
        with self._ms_lock:
            ms = self._ms
        if not ms:
            return None
        for n, p in zip(ms.name, ms.pose):
            if n == name:
                return (p.position.x, p.position.y, p.position.z)
        return None

    def _js_cb(self, msg):
        """/joint_states回调: 缓存finger_joint1实际位置([任务1]夹爪校验) + 臂6关节位置([O1]同位姿免动)"""
        with self._js_lock:
            for i, n in enumerate(msg.name):
                if i >= len(msg.position):
                    break
                if n == "finger_joint1":
                    self._finger = msg.position[i]
                elif n in ARM_JOINTS:
                    self._arm_js[n] = msg.position[i]

    def _at_pose(self, positions, tol=0.03):
        """[O1] 臂当前是否已在目标位姿(各关节与目标差均<tol rad): 是则arm_move跳过, 省一次无谓轨迹"""
        with self._js_lock:
            if len(self._arm_js) < len(ARM_JOINTS):
                return False
            return all(abs(self._arm_js.get(n, 1e9) - p) < tol
                       for n, p in zip(ARM_JOINTS, positions))

    def gripper_pos(self):
        """夹爪finger_joint1最新实际位置(rad); 无数据返回None"""
        with self._js_lock:
            return self._finger

    def link6_cube_dist(self, cube_name):
        """[任务1·防虚空吸附] 末端link6与方块中心的水平物理距离(m):
        机器人世界位姿(gz真值) 经 TF(base_footprint→link6)局部偏移旋转平移合成link6世界坐标,
        方块中心取/model_states真值; 比平面距离(z向由GRASP死动作贴地构型保证)。数据缺失返回None"""
        rp = self.get_model_pose("six_arm")
        cq = self.get_model_xyz(cube_name)
        if not rp or not cq:
            return None
        t = None
        for anchor in ("base_footprint", "base_link"):
            try:
                t = self.tfbuf.lookup_transform(anchor, "link6", rclpy.time.Time())
                break
            except Exception:
                continue
        if t is None:
            return None
        lx, ly = t.transform.translation.x, t.transform.translation.y
        ca, sa = math.cos(rp[2]), math.sin(rp[2])
        wx = rp[0] + ca * lx - sa * ly
        wy = rp[1] + sa * lx + ca * ly
        return math.hypot(wx - cq[0], wy - cq[1])

    # ============ 任务4: 视觉精对位 (真值粗对位后, 相机修最后几厘米) ============
    def _vinfo_cb(self, msg):
        """/vision_info回调: 缓存最新识别JSON并递增序号 (精对位只认按快门后的新帧)"""
        with self._vinfo_lock:
            self._vinfo = msg.data
            self._vinfo_seq += 1

    def vision_measure_cube(self, color, timeout=2.5):
        """[任务4] 按快门并等新识别帧: 从/vision_info的JSON里挑出 目标颜色 且 最靠正前方(|base_y|最小)
        的方块 —— 同色邻居块排在左右两侧≥10cm, 正前方那块必是我们的目标。返回(base_link_x, y)或None"""
        with self._vinfo_lock:
            n0 = self._vinfo_seq
        self.pub_vision.publish(String(data=color))
        t0 = time.time()
        while time.time() - t0 < timeout and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            with self._vinfo_lock:
                new = self._vinfo_seq > n0
                data = self._vinfo
            if not new:
                continue
            try:
                targets = json.loads(data).get("targets", [])
            except Exception:
                return None
            cands = [t for t in targets
                     if t.get("color") == color and t.get("base") is not None]
            if not cands:
                return None      # 这一帧没认出目标色方块
            best = min(cands, key=lambda t: abs(t["base"][1]))
            return (best["base"][0], best["base"][1])
        return None              # 超时无新帧(视觉节点挂了/没启动)

    # ============ 任务5: 抓取后视觉闭环校验 (抓前基准 → 抬后对比 → 虚空夹回炉重抓) ============
    def _cube_base_xy(self, cube_name):
        """[F3] 方块gz真值 → base_link平面(x前 y左), 任务5身份锚定用 (与测试台truth_base同数学)"""
        rp = self.get_model_pose("six_arm")
        cq = self.get_model_xyz(cube_name)
        if not rp or not cq:
            return None
        dx, dy = cq[0] - rp[0], cq[1] - rp[1]
        ca, sa = math.cos(-rp[2]), math.sin(-rp[2])
        return (ca * dx - sa * dy, sa * dx + ca * dy)

    def vision_measure_cube_full(self, color, timeout=2.5, anchor=None):
        """[任务5] 按快门等新识别帧, 返回(status, info):
        status="frame": 拿到新帧, info=目标色最佳方块dict(含base/area); 这帧里没有目标色则info=None
        status="timeout": 无新帧(视觉节点没回话), info=None
        与任务4的vision_measure_cube区别: 区分"没帧"和"帧里没块", 且保留面积信息(贴脸判据用)
        [F3] anchor=(x,y)基坐标给出时, 只认锚点8cm内的检测(身份锁定), 锚点无检测返回info=None
        —— 正中目标球常被夹爪遮挡, 旧min|y|必选10cm外邻居, 是误判虚空夹的根源"""
        with self._vinfo_lock:
            n0 = self._vinfo_seq
        self.pub_vision.publish(String(data=color))
        t0 = time.time()
        while time.time() - t0 < timeout and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            with self._vinfo_lock:
                new = self._vinfo_seq > n0
                data = self._vinfo
            if not new:
                continue
            try:
                targets = json.loads(data).get("targets", [])
            except Exception:
                return "frame", None
            cands = [t for t in targets if t.get("color") == color]
            if not cands:
                return "frame", None          # 新帧里目标色整体消失
            with_base = [t for t in cands if t.get("base") is not None]
            if anchor is not None:
                # [F3] 身份锁定: 只认锚点8cm内的检测; 锚点附近看不到 = 目标被遮挡, 返回None(不拿邻居冒充)
                near = [t for t in with_base
                        if math.hypot(t["base"][0] - anchor[0], t["base"][1] - anchor[1]) <= 0.08]
                if not near:
                    return "frame", None
                return "frame", min(near, key=lambda t: math.hypot(t["base"][0] - anchor[0],
                                                                   t["base"][1] - anchor[1]))
            if with_base:
                best = min(with_base, key=lambda t: abs(t["base"][1]))   # 正前方那块
            else:
                best = max(cands, key=lambda t: t.get("area", 0.0))      # 全贴脸(深度废)取最大色团
            return "frame", best
        return "timeout", None

    def _snap_baseline(self, color, cube_name=None):
        """[任务5·基准照] 抓前在OBSERVE姿态(相机垂直朝下)拍一张, 记录目标块的坐标+面积当基准。
        相机没回话/没看到块 → 返回None(后续校验自动弃权, 绝不拿空气当基准误判)
        [F3] cube_name给出时按真值锚定选块(身份锁定); 真目标被遮挡 → 同样返回None弃权,
        绝不拿10cm外邻居当基准(旧行为正是误判虚空夹→误解除吸附→弹飞的扳机)"""
        time.sleep(0.5)                      # 等臂稳+画面稳(与任务4同规格)
        anchor = self._cube_base_xy(cube_name) if cube_name else None
        status, info = self.vision_measure_cube_full(color, anchor=anchor)
        if status == "timeout":
            self.get_logger().warn("[基准照] 相机无新帧, 基准缺失, 抓后校验将弃权")
            return None
        if info is None or info.get("base") is None:
            self.get_logger().warn("[基准照] 画面里没看到目标块(或无有效坐标), 基准缺失, 抓后校验将弃权")
            return None
        self.get_logger().info(f"[基准照] 目标块基准: 正前{info['base'][0]:.3f}m 横偏{info['base'][1]:+.3f}m 面积{info.get('area', 0):.0f}")
        return info

    def verify_grasp_vision(self, color, baseline, cube_name=None):
        """[任务5·抓取后校验] 夹爪闭合+抬回OBSERVE后再拍一张, 与基准对比:
        返回 "success"(块已离开原地=跟爪走了) / "fail"(块还在原地=虚空夹) / "unknown"(相机弃权, 交给抬起验收兜底)
        注意: 判据是"位置/面积变没变", 不是"还在不在" —— 抓成功时块悬在镜头正下方, 相机照样看得见
        [F3] cube_name给出时锚定校验: "锚点附近看不到"无法区分(块已在爪里 vs 还在原地但被夹爪挡)
        → 一律unknown交[任务2]真值抬起验收, 绝不猜(旧min|y|口径拿邻居判负, 是误判弹飞的扳机)"""
        if baseline is None:
            return "unknown"
        time.sleep(0.5)                      # 抬臂到位后等画面稳
        anchor = self._cube_base_xy(cube_name) if cube_name else None
        status, cur = self.vision_measure_cube_full(color, anchor=anchor)
        if status == "timeout":
            self.get_logger().warn("[抓取校验] 相机无新帧, 校验弃权, 交给[任务2]抬起验收兜底")
            return "unknown"
        bx, by = baseline["base"][0], baseline["base"][1]
        if cur is None:
            if anchor is not None:
                self.get_logger().warn("[抓取校验] 锚点附近未见目标块(已在爪或被遮挡), 弃权交[任务2]真值验收 [F3]")
                return "unknown"
            self.get_logger().info("[抓取校验] 目标色块从画面中整体消失 ✅ 判定抓起(块跟爪离开原视野)")
            return "success"
        if cur.get("base") is not None:
            cx, cy = cur["base"][0], cur["base"][1]
            if abs(cx - bx) < 0.10 and abs(cy - by) < 0.10:
                self.get_logger().error(f"[抓取校验] 目标块仍在原地(基准({bx:.2f},{by:+.2f}) vs 现在({cx:.2f},{cy:+.2f})), 判定虚空夹 ❌")
                return "fail"
        a0, a1 = baseline.get("area", 0.0), cur.get("area", 0.0)
        if a0 > 0 and a1 > 2.0 * a0:
            self.get_logger().info(f"[抓取校验] 色块面积{a0:.0f}→{a1:.0f}暴涨, 块已贴到镜头前(=在爪里) ✅")
            return "success"
        self.get_logger().info("[抓取校验] 原位置已无目标块 ✅ 判定抓起")
        return "success"

    def creep(self, dist, speed=0.08):
        """[任务4] 开环蠕行dist米(正=前 负=后): 精对位消纵向偏差专用, 厘米级低速"""
        if abs(dist) < 0.01:
            return
        self.get_logger().info(f"[精对位] 蠕行 {dist:+.3f}m")
        msg = Twist()
        msg.linear.x = math.copysign(speed, dist)
        t0 = time.time()
        while time.time() - t0 < abs(dist) / speed + 0.1:
            self.cmd_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.cmd_pub.publish(Twist())
        time.sleep(0.3)

    def vision_fine_align(self, color):
        """[任务4·视觉精对位] 真值粗对位完成后, 用相机实测消最后几厘米偏差:
        OBSERVE拍照 → 三道防呆(新帧/读数合理/修正量不超限) → 收臂 → 旋转消横向 + 蠕行消纵向 → 停稳
        任一防呆不过: 退回真值老路继续抓(不判负), 抓得准不准由任务1双闸最终兜底"""
        self.get_logger().info("[精对位] 摆OBSERVE, 用相机实测方块偏差...")
        self.arm_move(OBSERVE, dur=2.0)
        time.sleep(0.5)
        m = self.vision_measure_cube(color, timeout=2.5)
        self.arm_move(HOME, dur=2.0)               # 收臂护底盘(7.3.3铁律: 底盘动, 臂必收拢)
        if m is None:
            self.get_logger().warn("[精对位] 相机无新帧/未识别到目标, 退回真值老路(双闸兜底), 继续抓")
            return False
        x, y = m
        # 防呆①读数合理包络: 方块须在正前方0.15~0.9m、横向偏±0.25m内, 离谱即废(认错块/深度炸)
        if not (0.15 <= x <= 0.9 and abs(y) <= 0.25):
            self.get_logger().warn(f"[精对位] 相机读数离谱(x={x:.3f},y={y:+.3f}), 拒收, 退回真值老路")
            return False
        dyaw = math.atan2(y, x)                    # 横向偏差 → 转向角
        dx = math.hypot(x, y) - REACH              # 纵向偏差(旋转后距离=hypot) → 蠕行量
        self.get_logger().info(f"[精对位] 相机实测: 方块在正前{x:.3f}m 横偏{y:+.3f}m → 需转{math.degrees(dyaw):+.1f}° 蠕行{dx:+.3f}m")
        # 防呆②修正量上限: 转≤15°/移≤15cm (粗对位后残差本该就几厘米, 超限说明测量不可信)
        if abs(dyaw) > math.radians(15) or abs(dx) > 0.15:
            self.get_logger().warn(f"[精对位] 修正量超限(转{math.degrees(dyaw):.1f}°/移{dx:.3f}m), 拒收, 退回真值老路")
            return False
        if abs(dyaw) > 0.02:
            self.yaw_adjust_by(dyaw)
        if abs(dx) > 0.015:
            self.creep(dx)
        self.wait_standstill()
        self.get_logger().info("[精对位] 完成 ✅ 方块已摆正到爪下")
        return True

    def slow_approach(self, tx, ty, target_dist=REACH, speed=0.12, timeout=30.0):
        """慢速直行接近目标点: cmd_vel低速, gz真值(/model_states)距离闭环, 到target_dist停
        (盲抓精度来源: 不依赖AMCL, 直接用Gazebo真值, 与方块同坐标系绝对可靠)"""
        vel = Twist()
        vel.linear.x = speed
        stop = Twist()
        t0 = time.time()
        while time.time() - t0 < timeout:
            rp = self.get_model_pose("six_arm")
            if not rp:
                self.cmd_pub.publish(stop)
                self.get_logger().warn("[慢速接近] 无gz真值, 停止保护")
                return False
            dist = math.hypot(rp[0] - tx, rp[1] - ty)
            if dist <= target_dist + 0.02:
                break
            if dist > target_dist + 3.0:   # 距离异常偏远 -> 停止保护
                self.get_logger().warn(f"[慢速接近] 距离异常({dist:.2f}m), 停止保护")
                self.cmd_pub.publish(stop)
                return False
            self.cmd_pub.publish(vel)
            time.sleep(0.05)
        self.cmd_pub.publish(stop)
        return True

    # ============ 7.2 无缝嵌入: 盲对位 + 死动作抓取/放置 ============
    def blind_align(self, cx, cy):
        """真值粗对位(任务4精对位在其后接力): ① gz真值算朝向yaw, 原地转向正对目标 ② 慢速接近到臂展REACH ③ 强制停稳"""
        rp = self.get_model_pose("six_arm")
        if not rp:
            self.get_logger().error("[盲对位] 无gz真值, 放弃")
            return False
        # ① 朝向调姿: 当前位置指向目标的方位角 与 当前yaw 的差值
        want_yaw = math.atan2(cy - rp[1], cx - rp[0])
        delta = (want_yaw - rp[2] + math.pi) % (2 * math.pi) - math.pi
        self.get_logger().info(f"[盲对位] 目标方位{math.degrees(want_yaw):.0f}°, 需转{math.degrees(delta):.1f}°")
        if not self.yaw_adjust_by(delta):
            return False
        # ② 慢速接近到臂展距离
        self.get_logger().info(f"[盲对位] 慢速接近到 {REACH}m ...")
        if not self.slow_approach(cx, cy, REACH):
            return False
        # ③ 臂动前强制停稳
        self.wait_standstill()
        return True

    def dead_grasp(self, cube_name, color=None):
        """死动作抓取固定轨迹: 伸展(OBSERVE) → [任务5]拍基准照 → 下降到固定高度(GRASP贴地)
        → 夹爪闭合0.030 → [任务1]双闸校验(夹爪读数+末端距离) → ATTACHLINK吸附(须真成功)
        → 抬回OBSERVE → [任务5]视觉校验(块还在原地=虚空夹, 解除吸附交回重试) → 抬起(LIFT) → [任务2]抬起验收
        任一校验不过: 放弃吸附返回False (绝不虚空吸附, 绝不假成功)
        color: 目标颜色(任务5视觉校验用); 传None则跳过视觉校验, 退回纯真值老路"""
        self.get_logger().info(f"[死动作抓取] {cube_name}: 拍基准→伸展→下降→闭合0.030→双闸校验→吸附→视觉校验→抬起")
        self.gripper(GRIPPER_OPEN)                 # 张爪
        self.arm_move(OBSERVE, dur=2.0)            # ① 伸展(相机垂直朝下, 视觉节点标准姿态)
        # [任务5·基准照] 抓前记录目标块的坐标+面积, 作为"抬后对比"的基准(相机瞎了=None, 校验自动弃权)
        baseline = self._snap_baseline(color, cube_name) if color else None
        self.arm_move(GRASP, dur=3.0)              # ② 下降到固定高度(贴地)
        rclpy.spin_once(self, timeout_sec=0.3)
        self.gripper(GRIPPER_CLOSE, dur=1.2)       # ③ 夹爪闭合0.030(轻触, 不硬压[F4])
        time.sleep(0.5)                            # 夹稳
        # [任务1·防虚空吸附] 闸一·夹爪状态校验: /joint_states实测读数须在[0.026,0.034]
        # (证明闭合动作真实执行到位, 夹爪未被卡死/未失效; 读数缺失同样拒绝吸附)
        # [F4] 量程随GRIPPER_CLOSE=0.030同步迁移(旧[0.015,0.025]对应旧闭合0.02)
        gp = self.gripper_pos()
        if gp is None or not (0.026 <= gp <= 0.034):
            self.get_logger().error(f"[防虚空吸附·闸一] 夹爪实测读数{gp}不在[0.026,0.034], 闭合动作未确认, 放弃吸附!")
            return False
        # [任务1·防虚空吸附] 闸二·物理距离校验: link6距方块中心须<5cm
        # (悬空10cm/方块被碰跑 => 距离超标 => 判定夹空, 绝不强制吸附)
        d = self.link6_cube_dist(cube_name)
        if d is None:
            self.get_logger().error("[防虚空吸附·闸二] 末端-方块距离无法计算(真值/TF缺失), 放弃吸附!")
            return False
        if d > 0.05:
            self.get_logger().error(f"[防虚空吸附·闸二] 末端距方块{d:.3f}m > 0.05m, 判定悬空夹空, 放弃吸附!")
            return False
        self.get_logger().info(f"[防虚空吸附] 双闸通过 ✅ (夹爪读数{gp:.4f}, 末端距方块{d:.3f}m) —— 允许吸附")
        if not self.attach(cube_name, on=True):    # ④ ATTACHLINK吸附(必须真返回success=True)
            self.get_logger().error("[死动作抓取] ATTACHLINK服务未确认成功, 本轮判失败, 绝不假装吸上!")
            return False
        # [任务5·抓取后校验] 先抬回OBSERVE(相机重新垂直朝下; 若块在爪里则悬在镜头正下方)拍照对比:
        # 判定虚空夹 → 解除吸附返回False(交外层重试); 相机弃权 → 不判负, 交给下方[任务2]抬起验收兜底
        self.arm_move(OBSERVE, dur=2.0)
        verdict = self.verify_grasp_vision(color, baseline, cube_name) if color else "unknown"
        if verdict == "fail":
            self.get_logger().error("[抓取校验] 视觉判定虚空夹, 解除吸附, 交回外层底盘重试")
            self.attach(cube_name, on=False)
            return False
        self.arm_move(LIFT, dur=2.5)               # ⑤ 抬起(搬运构型)
        # [任务2·抬起验收] 提货确认: 方块必须真的跟着爪子上来了, 否则后面全部白跑
        # 判据A: 方块世界z须>0.08m (贴地时约0.015~0.03, 被带起才会升高);
        # 判据B: link6-方块距离仍须<5cm (跟着爪子走)。真值/TF缺失 = 无法确认 = 拒判成功
        cq = self.get_model_xyz(cube_name)
        d2 = self.link6_cube_dist(cube_name)
        if cq is None or d2 is None:
            self.get_logger().error("[抬起验收] 真值/TF缺失, 无法确认方块被带起, 解除吸附本轮判FAIL")
            self.attach(cube_name, on=False)
            return False
        if cq[2] < 0.08 or d2 > 0.05:
            self.get_logger().error(f"[抬起验收] 方块没跟上爪子(z={cq[2]:.3f}m须>0.08, 距爪{d2:.3f}m须<0.05), "
                                    "吸附是虚焊/抓空, 解除吸附本轮判FAIL")
            self.attach(cube_name, on=False)       # 解开虚焊, 防拖着方块跑全程
            return False
        self.get_logger().info(f"[抬起验收] 方块已随爪抬起 ✅ (z={cq[2]:.3f}m, 距爪{d2:.3f}m) —— 带球搬运可信")
        return True

    def dead_place(self, cube_name):
        """死动作放置固定轨迹: 下降(GRASP) → DETACHLINK释放 → 张爪 → 抬起收臂(HOME)"""
        self.get_logger().info(f"[死动作放置] {cube_name}: 下降→释放→张爪→收臂")
        self.arm_move(GRASP, dur=3.0)              # ① 降下机械臂
        rclpy.spin_once(self, timeout_sec=0.3)
        # [任务2·释放验收] DETACHLINK必须真成功: 若释放失败方块仍焊在爪上, 收臂会把它带走
        if not self.attach(cube_name, on=False):   # ② DETACHLINK释放(须真成功)
            self.get_logger().error("[释放验收] DETACHLINK未确认成功, 方块可能仍焊在爪上, 本轮判FAIL")
            return False
        self.gripper(GRIPPER_OPEN)                 # ③ 张爪
        self.arm_move(HOME, dur=3.0)               # ④ 抬起收臂
        return True

    # ---------------- 单轮状态机 (7.2逻辑, go_to已适配7.1(ok,yaw)元组) ----------------
    def run_single(self, color, cube_id, zone, last_map=(0.0, 0.0, 0.0), skip_reinit=False):
        """单轮 抓取-搬运-放置:
        NAV_CUBE → ALIGN → GRASP → NAV_ZONE → PLACE → DONE / FAIL"""
        cube_name = f"{color}_cube_{cube_id}"
        # 目标坐标: 硬编码gz实测表; /model_states有真值则刷新(防方块被推后抓空)
        cubes = RED_CUBES if color == "red" else BLUE_CUBES
        cx, cy = cubes.get(cube_id, cubes[1])
        mp = self.get_model_pose(cube_name)
        if mp:
            cx, cy = mp[0], mp[1]
            self.get_logger().info(f"[真值] {cube_name} 实际位置: ({cx:.3f},{cy:.3f})")
        zp = self.get_model_pose(f"zone_{zone.lower()}")
        zx, zy = (zp[0], zp[1]) if zp else ZONES[zone]
        self.publish_progress(cube=cube_name, zone=f"{zone}区")
        # 去方块前重定位: 用已知map位置(上轮放置点/起点), 精确初值防AMCL退化
        # [7.3.1] 首轮跳过(skip_reinit=True): 守门员刚确认过定位, 无需重复
        if not skip_reinit:
            mx, my = self.w2m(last_map[0], last_map[1])   # [7.3.4] 世界真值→map
            self.reinit_localization(mx, my, last_map[2])

        state = MS.NAV_CUBE
        approach_yaw = -math.pi / 2 if cy > 0 else math.pi / 2   # 红块从北侧朝南抓, 蓝块从南侧朝北抓

        while rclpy.ok() and state not in (MS.DONE, MS.FAIL):
            # ===== ① Nav2到方块0.8m安全点, 朝方块 =====
            if state == MS.NAV_CUBE:
                self.phase(MS.NAV_CUBE, arm="收起")
                # [7.3.3] 发车前收拢死锁: 强制臂回HOME并阻塞等轨迹完成, 底座移动全程臂绝对静止
                self.arm_move(HOME, dur=2.0)
                sx = cx - math.cos(approach_yaw) * SAFE_DIST
                sy = cy - math.sin(approach_yaw) * SAFE_DIST
                mx, my = self.w2m(sx, sy)                   # [7.3.4] 世界安全点→map(补偿T)
                self.get_logger().info(f"[导航] 安全点 世界({sx:.2f},{sy:.2f})→map({mx:.2f},{my:.2f}) -> 目标块({cx:.2f},{cy:.2f})")
                ok, _ = self.go_to(mx, my, approach_yaw)    # 单段直达, yaw锁定approach_yaw
                if not ok:
                    self.get_logger().error("[导航] 到方块安全点失败")
                    state = MS.FAIL
                    continue
                # [7.3.3] 底盘停稳校验: odom |v|<0.01且|w|<0.01持续1s, 达标后才允许拍照+后续抓取
                self.wait_standstill()
                # 停稳达标 → 单拍相机(一次性, 非追踪), 随后才进入对位/抓取
                # [任务3·拍照姿态矫正] 触发前先摆OBSERVE(臂前伸、相机镜头垂直朝下对准地面方块):
                #   摆臂2s → 稳0.5s(臂稳+画面稳) → 按快门 → 留0.5s给视觉节点识别发布 → 收回HOME再对位
                # (旧毛病: HOME收拢姿态镜头不对着地面, 拍了也是废片; 相机必须在此姿势下拍才有效)
                self.arm_move(OBSERVE, dur=2.0)
                time.sleep(0.5)
                self.pub_vision.publish(String(data=color))
                self.get_logger().info(f"[拍照] 停稳达标+OBSERVE拍照姿态到位, 触发 /vision_trigger ({color})")
                time.sleep(0.5)
                self.arm_move(HOME, dur=2.0)
                # 抓取前刷新方块位置(防导航期间被推)
                mp2 = self.get_model_pose(cube_name)
                if mp2 and (abs(mp2[0] - cx) > 0.02 or abs(mp2[1] - cy) > 0.02):
                    cx, cy = mp2[0], mp2[1]
                    self.get_logger().warn(f"[真值] 方块位置更新为({cx:.2f},{cy:.2f})")
                state = MS.ALIGN
            # ===== ② 盲对位: gz真值调姿 + 慢速接近到0.405m =====
            elif state == MS.ALIGN:
                self.phase(MS.ALIGN, arm="收起")
                if self.blind_align(cx, cy):
                    state = MS.GRASP
                else:
                    state = MS.FAIL
            # ===== ③ 精对位+死动作抓取: 相机修最后几厘米 → 伸展→下降→闭合→双闸→吸附→视觉校验→验收抬起 =====
            elif state == MS.GRASP:
                self.phase(MS.GRASP, arm="抓取中")
                self.wait_standstill()          # 臂动前强制停稳
                self.vision_fine_align(color)   # [任务4] 相机精对位(识别失败退回真值老路, 不判负)
                # [任务5·底盘重试闭环] 抓取未确认(虚空夹/距离不够) → 收臂→底盘前进0.15m→重新精对位→再抓,
                # 首抓+2次补抓共3次封顶(防方块被推飞后死循环)。步长0.15m在精对位±15cm自纠窗口内, 不会冲过头
                grasped = False
                for attempt in range(1, 4):
                    if self.dead_grasp(cube_name, color):  # [任务1] 双闸不过/[任务5]校验虚空夹 -> 本轮判FAIL, 绝不空爪盲运
                        grasped = True
                        break
                    if attempt < 3 and rclpy.ok():
                        self.get_logger().warn(f"[重试] 第{attempt}次抓取未确认, 底盘前进0.15m+重新精对位, 再抓第{attempt+1}次(共3次封顶)")
                        self.arm_move(HOME, dur=2.0)       # 收臂护底盘(7.3.3铁律: 底盘动, 臂必收拢)
                        self.creep(0.15)                   # 底盘向前微调(任务4蠕行)
                        self.vision_fine_align(color)      # 重新拍照对位(相机瞎了自动退回真值老路)
                state = MS.NAV_ZONE if grasped else MS.FAIL
            # ===== ④ 后退脱离 + 带球Nav2到放置区前 =====
            elif state == MS.NAV_ZONE:
                self.phase(MS.NAV_ZONE, arm="搬运中")
                self.get_logger().info("[回程] 后退0.5m脱离方块集群")
                self.backup(0.5)
                time.sleep(0.5)
                # 回程重定位: 抓取点真值(对位后距块~0.405m+后退0.5m≈0.9m), 防AMCL漂移
                gx, gy = cx, cy + math.copysign(REACH + 0.5, cy)
                mx, my = self.w2m(gx, gy)                   # [7.3.4] 世界→map
                self.reinit_localization(mx, my, approach_yaw)
                # 放置点: 放置区南侧0.455m, 朝北面向放置区
                place_x, place_y = zx, zy - (REACH + 0.05)
                place_yaw = math.pi / 2
                mx, my = self.w2m(place_x, place_y)             # [7.3.4] 世界→map
                ok, _ = self.go_to(mx, my, place_yaw)   # 7.3: (ok,yaw)元组解包
                if not ok:
                    self.get_logger().error("[导航] 到放置区失败")
                    state = MS.FAIL
                    continue
                self.wait_standstill()
                state = MS.PLACE
            # ===== ⑤ 死动作放置: 下降→DETACH→张爪→收臂 (任务2: 落点验收升级为成败判据) =====
            elif state == MS.PLACE:
                self.phase(MS.PLACE, arm="放置中")
                self.wait_standstill()          # 臂下探前强制停稳
                if not self.dead_place(cube_name):
                    state = MS.FAIL             # 释放未确认成功, 直接判败
                    continue
                # [任务2·落点验收] 签收确认: 真值查方块 ①距放置区中心<0.8m ②已落回地面z<0.08m
                # (z仍高 = 还挂在爪上没放下)。任一不过判FAIL; 无真值=无法签收=判FAIL (旧版只打日志照样DONE)
                cq = self.get_model_xyz(cube_name)
                if not cq:
                    self.get_logger().error("[落点验收] 无gz真值, 无法签收, 本轮判FAIL(绝不盲报成功)")
                    state = MS.FAIL
                    continue
                dz = math.hypot(cq[0] - zx, cq[1] - zy)
                if dz < 0.8 and cq[2] < 0.08:
                    self.get_logger().info(f"[落点验收] {cube_name} 落点({cq[0]:.2f},{cq[1]:.2f}) "
                                           f"距{zone}区{dz:.2f}m, 已落地z={cq[2]:.3f}m ✓ 签收成功")
                    state = MS.DONE
                else:
                    self.get_logger().error(f"[落点验收] {cube_name} 落点({cq[0]:.2f},{cq[1]:.2f}) "
                                            f"距{zone}区{dz:.2f}m(须<0.8), z={cq[2]:.3f}m(须<0.08) ✗ 判FAIL")
                    state = MS.FAIL

        ok = (state == MS.DONE)
        self.phase(MS.DONE if ok else MS.FAIL, arm="收起")
        return ok


def parse_task(s):
    """解析任务指令为 [(color, zone, count), ...]:
    ① 标准JSON: [{"color":"red","zone":"A","count":2}]  (task_parser_deepseek发布, 7.3主格式)
    ② 旧格式兜底: [red,2,A;blue,1,C]"""
    s = (s or "").strip()
    # ① 标准JSON
    try:
        data = json.loads(s)
        if isinstance(data, dict):
            data = [data]
        if isinstance(data, list):
            items = []
            for it in data:
                color = str(it.get("color", "")).lower()
                zone = str(it.get("zone", "")).upper()
                count = int(it.get("count", 0))
                if color in ("red", "blue") and zone in ("A", "B", "C") and count >= 1:
                    items.append((color, zone, min(count, 5)))   # 每色仅5块, clamp
            if items:
                return items
    except Exception:
        pass
    # ② 旧格式兜底 (逐段容错, 非法段直接跳过)
    items = []
    for part in s.strip("[]").split(";"):
        seg = [x.strip() for x in part.split(",")]
        if len(seg) >= 3:
            try:
                color, zone, count = seg[0].lower(), seg[2].upper(), int(seg[1])
            except (ValueError, IndexError):
                continue
            if color in ("red", "blue") and zone in ("A", "B", "C") and count >= 1:
                items.append((color, zone, min(count, 5)))
    return items


def main():
    rclpy.init()
    mc = MissionController()
    mc.get_logger().info(f"=== 执行器 {VERSION} 启动 ===")
    print(f"=== grasp_test_7.3.py {VERSION} ===")
    # [7.3.1] 删除开机teleport三件套(①10方块DETACHLINK ②机器人复位 ③gz CLI方块复位):
    # 冷启动Gazebo为全新世界, 机器人本在(0,0)/方块本在初始位/夹爪本空, 零残留; 真值刷新兜底
    rclpy.spin_once(mc, timeout_sec=2.0)
    mc.nav_init()
    # 指令来源: 参数 / 自动订阅 /task_command (task_parser_deepseek发布的标准JSON)
    cmd = None
    if len(sys.argv) > 1 and sys.argv[1] != "auto":
        cmd = sys.argv[1]
    if cmd is None:
        from rclpy.qos import QoSProfile, QoSDurabilityPolicy
        from rclpy.executors import SingleThreadedExecutor
        got = []

        def cb(msg):
            got.append(msg.data)

        qos = QoSProfile(depth=10, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        mc.create_subscription(String, "/task_command", cb, qos)
        mc.get_logger().info("=== 等待发令枪 /task_command (JSON指令, 不限时, transient_local; 解析器先发布也能补收) ===")
        # 专用独立执行器, 不用rclpy全局执行器(超时future会毒化全局执行器, 血泪教训)
        ex = SingleThreadedExecutor()
        ex.add_node(mc)
        try:
            # 防暴走(7.3双前置条件): 没收到解析器指令就永远等, 绝不用默认指令擅自发车
            while not got and rclpy.ok():
                try:
                    ex.spin_once(timeout_sec=0.5)
                except rclpy.executors.ExternalShutdownException:
                    break
        finally:
            ex.remove_node(mc)
        cmd = got[0] if got else None
    if not cmd:
        mc.get_logger().error("未收到 /task_command 指令(进程被关闭), 不执行任何动作, 退出")
        mc.destroy_node()
        rclpy.shutdown()
        sys.exit(2)
    items = parse_task(cmd)
    if not items:
        # 防暴走: 指令无法解析同样不发车 (旧版此处会用默认red×1→A擅自开跑, 已废除)
        mc.get_logger().error(f"指令无法解析: {cmd}, 拒绝执行, 退出")
        mc.destroy_node()
        rclpy.shutdown()
        sys.exit(2)
    mc.get_logger().info(f"=== 批处理指令: {cmd} -> {items} ===")
    t0 = time.time()
    mc.t0 = t0
    total_cnt = sum(c for _, _, c in items)
    total_ok = total_fail = 0
    round_idx = 0
    last_map = (0.0, 0.0, 0.0)   # 机器人当前位置的map坐标(yaw), 起点(0,0)
    mc.publish_progress(task=cmd, state="开始执行", total=total_cnt)
    # 展开任务列表: count>1 自动循环, 每色方块按编号依次抓取
    cube_seq = {"red": 0, "blue": 0}
    rounds = []
    for color, zone, count in items:
        for _ in range(count):
            cube_seq[color] += 1
            rounds.append((color, cube_seq[color], zone))
    for color, cube_id, zone in rounds:
        round_idx += 1
        task_txt = f"{color}_cube_{cube_id}→{zone}区"
        mc.get_logger().info(f"--- 任务 {color}_cube_{cube_id} -> {zone}区 ({round_idx}/{total_cnt}) ---")
        mc.publish_progress(task=task_txt, state="开始执行",
                            done=total_ok + total_fail, total=total_cnt,
                            ok=total_ok, fail=total_fail)
        try:
            ok = mc.run_single(color, cube_id, zone, last_map=last_map,
                               skip_reinit=(round_idx == 1))
        except Exception as e:
            mc.get_logger().error(f"[异常] 本轮状态机抛出未捕获异常: {e}")
            ok = False
        if ok:
            total_ok += 1
            # 更新机器人map位置: 成功放置后停在放置点(zx, zy-0.455, 90°)
            zx, zy = ZONES[zone]
            last_map = (zx, zy - (REACH + 0.05), math.pi / 2)
        else:
            total_fail += 1
            rp = mc.get_model_pose("six_arm")
            if rp:
                last_map = rp
                mc.get_logger().info(f"[恢复] 失败后用gz真值续航: ({rp[0]:.1f},{rp[1]:.1f})")
            else:
                mc.get_logger().error("[恢复] 无真值, 无法续航, 提前结束")
                break
        el = time.time() - t0
        # 第N个任务完成/失败 实时播报
        mc.publish_progress(task=task_txt,
                            state=f"第{round_idx}个任务完成" if ok else f"第{round_idx}个任务失败",
                            arm="收起", done=total_ok + total_fail, total=total_cnt,
                            ok=total_ok, fail=total_fail)
        mc.get_logger().info(f"已用 {el:.0f}s 成功{total_ok} 失败{total_fail} | 剩余{int(300-el)}s")
        if el > 265:
            mc.get_logger().warn("接近5分钟时限, 提前结束")
            break
    mc.get_logger().info(f"=== 批处理完成: 成功{total_ok}/{total_ok+total_fail} 总耗时{time.time()-t0:.0f}s ===")
    mc.publish_progress(state=f"全部完成(成功{total_ok}/{total_cnt})" if total_fail == 0
                        else f"批处理结束(成功{total_ok} 失败{total_fail})", arm="收起")
    mc.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if total_fail == 0 else 1)


if __name__ == "__main__":
    main()
