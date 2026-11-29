#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
grasp_solo_test.py —— 抓取独立测试台 (半自动, 复用峻峻7.3抓取全链路)
====================================================================
目的: 验证抓取到底是"真抓"还是"虚空连接"。

流程 (半自动):
  1. 用【遥控小车】页签 i/,/j/l/k 把车开到红/蓝球正前方
     (前视相机能看到球, 距球约 0.3~0.9m, 大致正对) —— 人工粗定位
  2. 回本页签按键 —— 视觉自动精定位 + 7.3抓取链路全验收:
       1 : 只测量红球 (OBSERVE拍照, 打印 视觉定位 vs gz真值 误差, 不抓)
       2 : 只测量蓝球 (同上)
       r : 抓红球 = 视觉迭代精对位 → dead_grasp(任务1双闸+任务5视觉校验+任务2抬起验收)
       b : 抓蓝球 (同上)
       x : 把爪里的球放回原处 (dead_place), 便于反复测同一个球
       h : 重显帮助     Ctrl+C : 退出
  3. 成败统计实时打印 + 发 /task_progress (Foxglove面板可见)

复用方式: importlib 按路径直接加载 grasp_test_7.3.py 的 MissionController,
  抓取链路零拷贝零偏差 —— 7.3后续任何热修自动同步到本测试台。
  唯一跳过的: Nav2导航部分 (本测试不导航, 底座 = 遥控粗定位 + 视觉蠕行精定位)。

判定全部为7.3原版逻辑, 绝无虚空吸附:
  闸一 夹爪实测读数∈[0.015,0.025] | 闸二 末端link6距球心<5cm
  任务5 抬后拍照对比基准照(虚空夹判负) | 任务2 抬起验收(球z>0.08且仍贴爪<5cm)
"""
import math
import sys
import time
import select
import subprocess
import importlib.util

import rclpy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import json

# ---------- importlib按路径加载7.3执行器 (文件名带"."不能直接import) ----------
G73_PATH = "/home/ros/Desktop/robot_auto/grasp_test_7.3.py"
_spec = importlib.util.spec_from_file_location("grasp73", G73_PATH)
g73 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(g73)          # 模块级只有import/常量/类定义, main()有__name__保护
MissionController = g73.MissionController
HOME, OBSERVE, REACH = g73.HOME, g73.OBSERVE, g73.REACH

# ---- 运行时加固(不改7.3文件): arm_move/gripper 动作服务器6s未接目标时 f.result()=None 直接崩
#      (重载机器偶发), 包一层自动重试; 对类打补丁 → dead_grasp等7.3内部调用同样受益 ----
_orig_arm_move = g73.MissionController.arm_move
_orig_gripper = g73.MissionController.gripper


def _arm_move_guard(self, positions, dur=3.0):
    for att in range(1, 4):
        try:
            return _orig_arm_move(self, positions, dur)
        except AttributeError:
            self.get_logger().warn(f"[臂动作] 控制器6s未接目标(第{att}次), 1s后重试...")
            time.sleep(1.0)
    return _orig_arm_move(self, positions, dur)      # 第4次还崩则抛给上层拦截打印


def _gripper_guard(self, pos, dur=1.0):
    for att in range(1, 4):
        try:
            return _orig_gripper(self, pos, dur)
        except AttributeError:
            self.get_logger().warn(f"[夹爪] 控制器6s未接目标(第{att}次), 1s后重试...")
            time.sleep(1.0)
    return _orig_gripper(self, pos, dur)


g73.MissionController.arm_move = _arm_move_guard
g73.MissionController.gripper = _gripper_guard

MENU = """
============================================================
 峻峻比赛主控台 (示教记忆路线 + 几何推算平移 + 视觉精抓)
============================================================
 【示教·记路】
   s : ▶ 开始录制路线 (向导: 选槽位1/2 → 选球色 → 去开车)
   e : ■ 结束录制并保存 (开到位停稳后按, 存teach_routes.json)
 【辅助瞄准】
   v : 距离监控 开/关 (单行刷新: 前方最近红/蓝球 dX/dY
       0.35~0.55m=黄金射程进区响一次; <0.28m=过近每秒狂响)
 【比赛动作】
   G : 一键到球+视觉精抓 (回放route1→伺服→全闸, 球色随route1)
   n/m : 左/右平移10cm抓下一个 [施工M6]
   A/B/C : 去放置区并放置 [施工M7]   H/R : 回家/回球点 [施工M8]
 【诊断·抓取】
   1 : 只测量红球 (视觉vs真值误差)  2 : 只测量蓝球
   r : 抓红球 (视觉伺服+全验收闸)   b : 抓蓝球 (同上)
   x : 把爪里的球放回原处
 【其他】
   空格 : 自动运动中急停(最高优先)   h : 重显本菜单+路线状态   Ctrl+C : 退出
------------------------------------------------------------
 录制/待命时监控常显; 回放/伺服/抓取等自动动作期间监控自动静音, 停稳后自动恢复
============================================================"""

CN = {"red": "红", "blue": "蓝"}


# ---------------- 转向 (实测修复版, 不用7.3的yaw_adjust_by) ----------------
# ⚠️ E2E实测发现: 7.3 yaw_adjust_by 的 odom→base_footprint TF缓冲在转向死循环里
#    从不刷新(成功路径不spin) → yaw读数冻结 → 误差恒定 → 600轮满跑疯转30+秒不收敛。
#    本测试台改用 /odom话题yaw闭环(orthogonal_teleop同款, 每轮spin_once刷新),
#    探针实测: 指令+57° 物理+56.0°, 精准可靠。7.3生产文件不动, 仅本工具内替换。
_ODOM = {"x": None, "y": None, "yaw": None}   # /odom话题位姿缓存 (转向/里程闭环+记路M1用)


def _odom_cb(msg):
    """控制台统一/odom钩子: 缓存位姿(闭环控制用) + 喂路径记录器(M1)"""
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    _ODOM["x"], _ODOM["y"], _ODOM["yaw"] = p.x, p.y, yaw
    if _REC.recording:
        _REC.feed(p.x, p.y, yaw,
                  msg.twist.twist.linear.x, msg.twist.twist.angular.z,
                  msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)   # 用消息自带仿真时戳, 防批量回调dt失真


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---------------- [M3] 空格急停原语 (人握最终控制权底线) ----------------
class Aborted(Exception):
    """空格急停: 自动运动链立即中止 (内部控制流用, exec_segments捕获)"""


def poll_space_abort(mc):
    """自动运动每个控制周期调用: 非阻塞读键盘, 空格→连发3次零速刹车并抛Aborted;
    其他键吞掉并节流提示(运动中锁键防误触)。与主循环无冲突(主循环此时正阻塞在本调用链里)"""
    if not select.select([sys.stdin], [], [], 0)[0]:
        return
    k = sys.stdin.read(1)
    if k == " ":
        for _ in range(3):
            mc.cmd_pub.publish(Twist())
        raise Aborted()
    elif k and k != "\x03":
        t = time.time()
        if t - poll_space_abort._warn_t > 2.0:
            poll_space_abort._warn_t = t
            print("    (自动运动中: 按【空格】急停, 其他键已锁)", flush=True)


poll_space_abort._warn_t = 0.0


def yaw_turn(mc, delta, tol=0.015, timeout=20.0):
    """原地转delta弧度: /odom话题yaw闭环 P控制 (orthogonal_teleop同款参数), 每轮spin刷新+
    空格轮询(M3急停, 空格抛Aborted)。返回实际转角(弧度)。
    ⚠️ 不用7.3 yaw_adjust_by: 其TF缓冲在死循环里从不刷新(实测读数冻结0.0°)必疯转。"""
    if abs(delta) < 0.02:
        return 0.0
    mc.get_logger().info(f"[转向] 旋转 {math.degrees(delta):+.1f}° (/odom闭环)")
    t0 = time.time()
    while _ODOM["yaw"] is None and time.time() - t0 < 5.0:
        rclpy.spin_once(mc, timeout_sec=0.1)
    if _ODOM["yaw"] is None:
        mc.get_logger().warn("[转向] /odom无数据, 转向放弃")
        return 0.0
    y0 = _ODOM["yaw"]
    goal = _wrap(y0 + delta)
    t0 = time.time()
    try:
        while rclpy.ok() and time.time() - t0 < timeout:
            poll_space_abort(mc)                     # 空格急停 (M3底线)
            rclpy.spin_once(mc, timeout_sec=0.02)    # 关键: 每轮spin, yaw实时刷新
            err = _wrap(goal - _ODOM["yaw"])
            if abs(err) < tol:
                break
            w = 2.0 * err                            # TURN_KP=2.0 (同teleop)
            w = math.copysign(min(0.6, max(0.1, abs(w))), w)   # 最小0.1克服静摩擦
            tw = Twist()
            tw.angular.z = w
            mc.cmd_pub.publish(tw)
    finally:
        mc.cmd_pub.publish(Twist())
        mc.cmd_pub.publish(Twist())                  # 双发零速刹稳 (同teleop)
    time.sleep(0.3)
    return _wrap(_ODOM["yaw"] - y0) if _ODOM["yaw"] is not None else 0.0


# ==================== [M1] 路径分段器 (示教记忆核心) ====================
class RouteRecorder:
    """被动路径记录器: 只听/odom(话题, 非TF), S开录 E结束, 自动把正交路径切成段序列。
    输出: [("LIN", ±米), ("TURN", ±弧度), ...] —— LIN符号=前+/后-, TURN符号=左+/右-。
    状态判据(与正交遥控实测速度匹配): |w|≥0.20→转向; |v|≥0.03→直线; 否则静止;
    切换滞回5帧(~0.25s)防瞬时抖动; 收尾滤掉 <2cm/<2° 的碎段并合并相邻同类段。"""

    TURN_W = 0.20       # 转向判据 rad/s (遥控转向默认0.4, 直线航向锁定修正极少超0.15)
    LIN_V = 0.03        # 直线判据 m/s (遥控默认0.15)
    HYST = 5            # 状态切换滞回帧数
    MIN_LIN = 0.02      # 有效直线段最小长度(m), 短了当抖动丢弃
    MIN_TURN = math.radians(2.0)   # 有效转向段最小角度(rad)

    def __init__(self):
        self.recording = False
        self._reset()

    def _reset(self):
        self.state = "STILL"          # 生效状态: STILL/LIN/TURN
        self._pend = None             # 滞回候选状态
        self._pend_n = 0
        self._cur = None              # 进行中的段 {"t":类型, "v":累计值}
        self._segs = []               # 已闭合段
        self._last = None             # 上一帧 (t, x, y, yaw)
        self.n_feed = 0               # [debug] 录制期feed调用总帧数
        self.n_moving = 0             # [debug] 其中非静止帧数
        self.last_feed_wall = None    # 最后一帧到达的wall time (断流看门狗用)

    def start(self):
        """S键: 开录(旧草稿直接丢弃重来)"""
        self._reset()
        self.recording = True

    def feed(self, x, y, yaw, v, w, t):
        """每次/odom回调喂一帧 (仅录制中生效)"""
        if not self.recording:
            return
        raw = "TURN" if abs(w) >= self.TURN_W else ("LIN" if abs(v) >= self.LIN_V else "STILL")
        self.n_feed += 1
        self.last_feed_wall = time.time()
        if raw != "STILL":
            self.n_moving += 1
        # 滞回: 连续HYST帧同态才允许切换
        if raw == self.state:
            self._pend, self._pend_n = None, 0
        else:
            if raw == self._pend:
                self._pend_n += 1
            else:
                self._pend, self._pend_n = raw, 1
            if self._pend_n >= self.HYST:
                self._close()
                self.state = raw
                self._pend, self._pend_n = None, 0
        # 累计当前段 (LIN: 带符号里程v*dt, 前+后-; TURN: 包裹yaw增量, 左+右-)
        last = self._last
        if last is not None and self.state in ("LIN", "TURN"):
            dt = max(1e-3, t - last[0])
            if self._cur is None:
                self._cur = {"t": self.state, "v": 0.0}
            if self.state == "LIN":
                self._cur["v"] += v * dt
            else:
                self._cur["v"] += _wrap(yaw - last[3])
        self._last = (t, x, y, yaw)

    def _close(self):
        if self._cur is not None:
            self._segs.append((self._cur["t"], self._cur["v"]))
            self._cur = None

    def finish(self):
        """E键: 闭合并后处理, 返回 [(类型, 值), ...]"""
        self.recording = False
        self._close()
        out = []
        for t, v in self._segs:
            if t == "LIN":
                if abs(v) < self.MIN_LIN:
                    continue
                v = round(v, 3)
            else:
                if abs(v) < self.MIN_TURN:
                    continue
                v = round(v, 4)
            if out and out[-1][0] == t:        # 碎段过滤后相邻同类合并
                out[-1] = (t, round(out[-1][1] + v, 4))
            else:
                out.append((t, v))
        self._segs = []
        self._last = None
        return out

    @staticmethod
    def brief(segs):
        """段序列 → 人类可读摘要"""
        if not segs:
            return "(空)"
        parts = []
        for t, v in segs:
            if t == "LIN":
                parts.append(f"{'前进' if v >= 0 else '后退'}{abs(v):.3f}m")
            else:
                parts.append(f"{'左转' if v >= 0 else '右转'}{abs(math.degrees(v)):.1f}°")
        d = sum(abs(v) for t, v in segs if t == "LIN")
        a = sum(abs(math.degrees(v)) for t, v in segs if t == "TURN")
        return " → ".join(parts) + f"  | 共{len(segs)}段 里程{d:.2f}m 转角{a:.0f}°"


_REC = RouteRecorder()              # 全局记录器 (M1)


# ==================== [M2] 路线JSON存取 + 录制向导 ====================
ROUTES_FILE = "/home/ros/Desktop/robot_auto/teach_routes.json"
SLOT_NAMES = {"route1": "家→球", "route2": "球→A区"}


def load_routes():
    """启动时读teach_routes.json → {"route1": {...}|None, "route2": {...}|None};
    文件缺失/损坏/结构非法一律按未录制处理 (绝不让坏文件卡死主控台)"""
    routes = {"route1": None, "route2": None}
    try:
        with open(ROUTES_FILE, "r", encoding="utf-8") as f:
            data = json.load(f)
        for slot in ("route1", "route2"):
            it = data.get(slot)
            if not isinstance(it, dict):
                continue
            segs = it.get("segs")
            if (isinstance(segs, list) and segs and
                    all(isinstance(s, (list, tuple)) and len(s) == 2
                        and s[0] in ("LIN", "TURN") and isinstance(s[1], (int, float))
                        for s in segs)):
                routes[slot] = {"segs": [(s[0], float(s[1])) for s in segs],
                                "color": it.get("color") if slot == "route1" else None,
                                "saved_at": it.get("saved_at", "?")}
    except Exception:
        pass
    return routes


def save_routes(routes):
    """内存routes → JSON落盘 (只写有内容的槽位; route1附带目标球颜色)"""
    data = {}
    for slot, it in routes.items():
        if it:
            data[slot] = {"segs": [[t, v] for t, v in it["segs"]],
                          "saved_at": it.get("saved_at", "?")}
            if slot == "route1" and it.get("color"):
                data[slot]["color"] = it["color"]
    with open(ROUTES_FILE, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)


def routes_status(routes):
    """路线录制状态摘要 (启动banner/存盘后回显用)"""
    lines = []
    for slot in ("route1", "route2"):
        it = routes.get(slot)
        if it:
            c = f", 目标:{CN.get(it['color'], '?')}球" if slot == "route1" and it.get("color") else ""
            lines.append(f"  {slot} ({SLOT_NAMES[slot]}{c}): {RouteRecorder.brief(it['segs'])}")
        else:
            lines.append(f"  {slot} ({SLOT_NAMES[slot]}): 未录制")
    return "\n".join(lines)


def starbox(lines):
    """星号框醒目提示 (中文宽度不齐, 只做上下框不做侧边)"""
    bar = "*" * 64
    print("\n" + bar, flush=True)
    for l in lines:
        print(l, flush=True)
    print(bar + "\n", flush=True)


# ---------------- 录制向导 (s选槽位→选球色→开车→e存盘→回车) ----------------
def wiz_start(mc, st):
    """s键: 启动录制向导 —— 先选路线槽位 (显示旧路线, 重录将覆盖)"""
    st["ui"] = "pick_slot"
    r1 = ("已录: " + RouteRecorder.brief(st["routes"]["route1"]["segs"])) if st["routes"]["route1"] else "未录制"
    r2 = ("已录: " + RouteRecorder.brief(st["routes"]["route2"]["segs"])) if st["routes"]["route2"] else "未录制"
    print(f">>> 录制哪条路线?\n"
          f"    1 = route1 (家→球)   [{r1}]\n"
          f"    2 = route2 (球→A区)  [{r2}]\n"
          f"    按 1/2 选择 (重录覆盖旧路线; q 取消)", flush=True)


def wiz_pick_slot(mc, st, k):
    if k in ("q", "Q", "\x1b"):
        st["ui"] = "menu"
        print(">>> 已取消录制, 返回主菜单", flush=True)
        return
    if k == "1":
        st["rec_slot"] = "route1"
        st["ui"] = "pick_color"
        print(">>> route1 (家→球): 这条路线尽头的目标球颜色?  r = 红球   b = 蓝球   (q 取消)", flush=True)
    elif k == "2":
        st["rec_slot"] = "route2"
        st["rec_color"] = None
        begin_recording(mc, st)
    else:
        print("!!! 请按 1 或 2 选择路线槽位 (q 取消)", flush=True)


def wiz_pick_color(mc, st, k):
    if k in ("q", "Q", "\x1b"):
        st["ui"] = "menu"
        print(">>> 已取消录制, 返回主菜单", flush=True)
        return
    if k in ("r", "R"):
        st["rec_color"] = "red"
    elif k in ("b", "B"):
        st["rec_color"] = "blue"
    else:
        print("!!! 请按 r(红) 或 b(蓝) 选目标球颜色 (q 取消)", flush=True)
        return
    begin_recording(mc, st)


def begin_recording(mc, st):
    """向导收尾: 正式开录 + 星号框醒目提示去开车"""
    slot = st["rec_slot"]
    _REC.start()
    st["ui"] = "recording"
    c = f", 目标:{CN[st['rec_color']]}球" if st.get("rec_color") else ""
    mc.publish_progress(state=f"录制路线中({slot})", arm="收起")
    starbox([
        f"▶▶ 录制已开始! 路线: {slot} ({SLOT_NAMES[slot]}{c})",
        "",
        "  请立刻切到【5. 遥控小车】页签, 手动开车!",
        "    i/, 前进/后退    j/l 精准90°    k 停",
        "",
        "  开到位停稳后 → 切回本页签, 按 e 结束录制",
    ])


def finish_recording(mc, st):
    """e键: 结束录制 → 切段 → 存JSON → 星号框提示回车进下一步"""
    slot = st.get("rec_slot") or "route1"
    n_raw = len(_REC._segs) + (1 if _REC._cur else 0)   # finish前取原始段数(debug)
    segs = _REC.finish()
    st["ui"] = "menu"
    print(f"[debug] feed总帧数={_REC.n_feed} 非静止帧={_REC.n_moving} 原始段数={n_raw}", flush=True)
    if not segs:
        print("!!! 没录到有效运动段, 本次录制已丢弃 (路线文件未改动)", flush=True)
        return
    it = {"segs": segs,
          "color": st.get("rec_color") if slot == "route1" else None,
          "saved_at": time.strftime("%Y-%m-%d %H:%M:%S")}
    st["routes"][slot] = it
    try:
        save_routes(st["routes"])
    except Exception as e:
        print(f"!!! 路线文件写入失败: {e} (段序列仍在内存, 重启即丢)", flush=True)
        return
    print(f">>> ■ 录制结束, 切段如下:\n    {RouteRecorder.brief(segs)}", flush=True)
    c = f", 目标:{CN[it['color']]}球" if it.get("color") else ""
    mc.publish_progress(state=f"路线已保存({slot})", arm="收起")
    starbox([
        f"✅ 路线已保存到 {slot} ({SLOT_NAMES[slot]}{c})",
        f"文件: {ROUTES_FILE}",
        "",
        "  请按【回车】进入下一步测试",
    ])
    st["ui"] = "wait_enter"


# ==================== [M3] 闭环回放引擎 (示教路线复现 + 空格急停) ====================
def exec_linear(mc, dist, speed=0.18, tol=0.02):
    """直线段闭环: 段首航向锁定 + odom投影里程目标 (带符号, 负=倒车),
    与正交遥控同一控制律(HOLD_KP=1.5/MAX_W=0.3), 近终点线性减速, 每周期空格轮询。
    返回实际行驶里程(带符号, 沿段首航向投影)"""
    if abs(dist) < 0.005:
        return 0.0
    t0 = time.time()
    while _ODOM["x"] is None and time.time() - t0 < 5.0:
        rclpy.spin_once(mc, timeout_sec=0.1)
    if _ODOM["x"] is None:
        mc.get_logger().warn("[回放] /odom无数据, 直线段放弃")
        return 0.0
    x0, y0, h0 = _ODOM["x"], _ODOM["y"], _ODOM["yaw"]
    sgn = 1.0 if dist >= 0 else -1.0
    target = abs(dist)
    timeout = target / speed * 3.0 + 5.0          # 富余超时, 防卡死
    ca, sa = math.cos(h0), math.sin(h0)
    t0 = time.time()
    try:
        while rclpy.ok() and time.time() - t0 < timeout:
            poll_space_abort(mc)                      # 空格急停 (M3底线)
            rclpy.spin_once(mc, timeout_sec=0.02)
            along = (_ODOM["x"] - x0) * ca + (_ODOM["y"] - y0) * sa   # 沿段首航向投影里程
            remain = target - sgn * along
            if remain <= tol:                         # 到位或过冲都出环(不倒T)
                break
            v = sgn * min(speed, max(0.06, 1.5 * remain))             # 近终点减速, 最低0.06
            tw = Twist()
            tw.linear.x = v
            err = _wrap(h0 - _ODOM["yaw"])                            # 航向锁定(倒车同样成立)
            tw.angular.z = max(-0.3, min(0.3, 1.5 * err))
            mc.cmd_pub.publish(tw)
    finally:
        mc.cmd_pub.publish(Twist())
    time.sleep(0.2)
    if _ODOM["x"] is None:
        return 0.0
    return sgn * ((_ODOM["x"] - x0) * ca + (_ODOM["y"] - y0) * sa)


def reverse_segments(segs):
    """逆向序列: 倒序+全取反 (正交路径天然可逆: 直线取反=倒回去, 转角取反=转回去)"""
    return [(t, -v) for t, v in reversed(segs)]


def exec_segments(mc, segs, reverse=False, label="路线"):
    """闭环回放段序列: 逐段执行+段间停稳, 每段打印目标/实际, 全程空格急停。
    reverse=True 先转逆向序列 (回家/回球点用)。返回 "done"/"aborted"/"error" """
    seq = reverse_segments(segs) if reverse else list(segs)
    if not seq:
        mc.get_logger().warn("[回放] 空路线, 无可执行段")
        return "error"
    mc.get_logger().info(f"[回放] {label}{'(逆向)' if reverse else ''} 开始: {RouteRecorder.brief(seq)}")
    status = "done"
    try:
        for i, (t, v) in enumerate(seq, 1):
            if t == "LIN":
                mc.get_logger().info(f"[回放] 段{i}/{len(seq)}: {'前进' if v >= 0 else '后退'} {abs(v):.3f}m")
                got = exec_linear(mc, v)
                mc.get_logger().info(f"[回放] 段{i}完成: 实际{got:+.3f}m (目标{v:+.3f}m)")
            else:
                mc.get_logger().info(f"[回放] 段{i}/{len(seq)}: {'左转' if v >= 0 else '右转'} {abs(math.degrees(v)):.1f}°")
                got = yaw_turn(mc, v)
                mc.get_logger().info(f"[回放] 段{i}完成: 实际{math.degrees(got):+.1f}° (目标{math.degrees(v):+.1f}°)")
            mc.wait_standstill()                        # 段间停稳(无超时兜底: 必真停稳才放行)
    except Aborted:
        status = "aborted"
        print("\n■ 已急停! 回放中止, 人工接管 (按 h 看菜单)", flush=True)
        mc.get_logger().warn("[回放] 空格急停, 已刹车中止")
    except Exception as e:
        status = "error"
        mc.get_logger().error(f"[回放] 异常中止: {e}")
    finally:
        mc.cmd_pub.publish(Twist())
        mc.cmd_pub.publish(Twist())                   # 任何退出路径都刹稳
    if status == "done":
        mc.get_logger().info(f"[回放] {label} 完成 ✅")
    return status


# ==================== [M4] 辅助瞄准监控屏 (单行刷新+黄金射程+忙闲挂起) ====================
GOLD_LO, GOLD_HI, DANGER = 0.35, 0.55, 0.28     # 黄金射程/过近 区间(m), 实测腕部相机可见带口径
_MON_LINE = {"shown": False}                    # 监控行当前是否挂在屏幕上(光标在行尾)


def run_action(st, fn, *args):
    """自动动作统一入口: busy置位(监控自动挂起) → 执行 → 复位(监控自动恢复)。
    适用: 抓取/放置/测量/回放/平移/放置区 等一切会长动作"""
    st["busy"] = True
    try:
        return fn(*args)
    finally:
        st["busy"] = False


def mon_clear():
    """清掉挂在屏幕上的监控行 (打印任何日志前调用, 防\\r行与日志混杂)"""
    if _MON_LINE["shown"]:
        sys.stdout.write("\r" + " " * 78 + "\r")
        sys.stdout.flush()
        _MON_LINE["shown"] = False


def nearest_balls(mc):
    """gz真值 → 前方(正前向半平面)两色各自最近球, 底盘系fwd(前+)/left(左+)。
    返回 {"red": (名字,fwd,left,dist)|None, "blue": 同}; 无gz真值返回双None"""
    rp = mc.get_model_pose("six_arm")
    out = {"red": None, "blue": None}
    if not rp:
        return out
    ca, sa = math.cos(rp[2]), math.sin(rp[2])
    for color in ("red", "blue"):
        best = None
        for i in range(1, 6):
            cq = mc.get_model_xyz(f"{color}_cube_{i}")
            if not cq:
                continue
            dx, dy = cq[0] - rp[0], cq[1] - rp[1]
            fwd = ca * dx + sa * dy
            left = -sa * dx + ca * dy
            if fwd <= 0.05:                      # 只认前方球(开车瞄准语义)
                continue
            d = math.hypot(fwd, left)
            if best is None or d < best[3]:
                best = (f"{color}_cube_{i}", fwd, left, d)
        out[color] = best
    return out


def _cn(name):
    return name.replace("red_cube_", "红").replace("blue_cube_", "蓝")


def _side(left):
    return f"左{left:.2f}" if left >= 0 else f"右{abs(left):.2f}"


def mon_render(mc, st):
    """[M4] 每0.5s单行\\r刷新: 前方最近红/蓝球距离 + 黄金射程(0.35~0.55进区响一次)
    + 过近(<0.28m每秒狂响) 判定。只在 菜单/录制中 且 非busy 且 开关开 时被调用"""
    nb = nearest_balls(mc)
    cands = [v for v in nb.values() if v]
    if not cands:
        line, zone = "监控: 前方无球 (开车靠近球堆后自动显示距离)", "far"
    else:
        name, fwd, left, d = min(cands, key=lambda t: t[3])
        if d < DANGER:
            zone = "danger"
            line = f"⚠️过近⚠️ {_cn(name)} 前{fwd:.2f}m ({d:.2f}m) 有碰撞风险, 请后退!"
        elif GOLD_LO <= d <= GOLD_HI:
            zone = "golden"
            line = (f"★黄金射程★ {_cn(name)} 前{fwd:.2f} {_side(left)} ({d:.2f}m) "
                    f"| 请立刻停车(k), 按 G 触发视觉精抓!")
        else:
            zone = "far"
            line = f"监控: {_cn(name)} 前{fwd:.2f} {_side(left)} ({d:.2f}m)"
            other = nb["blue"] if name.startswith("red") else nb["red"]
            if other:
                line += f" | {_cn(other[0])} 前{other[1]:.2f} {_side(other[2])} ({other[3]:.2f}m)"
    # 响铃策略: 进入黄金瞬间响一次; 过近区每秒一响直到离开
    if zone == "golden" and st["mon_state"] != "golden":
        sys.stdout.write("\a")
    if zone == "danger" and time.time() - st["mon_bell_t"] > 1.0:
        st["mon_bell_t"] = time.time()
        sys.stdout.write("\a")
    st["mon_state"] = zone
    sys.stdout.write("\r" + line.ljust(76))      # 单行刷新, 尾部补空格清残字
    sys.stdout.flush()
    _MON_LINE["shown"] = True


# ---------------- 坐标换算工具 ----------------
def truth_base(mc, cube_name):
    """方块gz真值 → base_link平面坐标(x前 y左), 用于 视觉vs真值 误差对比"""
    rp = mc.get_model_pose("six_arm")
    cq = mc.get_model_xyz(cube_name)
    if not rp or not cq:
        return None
    dx, dy = cq[0] - rp[0], cq[1] - rp[1]
    ca, sa = math.cos(-rp[2]), math.sin(-rp[2])
    return (ca * dx - sa * dy, sa * dx + ca * dy)


def identify_cube(mc, color, bx, by, tol=0.45):
    """视觉base坐标 → 世界坐标 → gz真值里找最近的同色方块 (tol米内), 返回方块名或None"""
    rp = mc.get_model_pose("six_arm")
    if not rp:
        return None
    ca, sa = math.cos(rp[2]), math.sin(rp[2])
    wx = rp[0] + ca * bx - sa * by
    wy = rp[1] + sa * bx + ca * by
    best, bestd = None, tol
    for i in range(1, 6):
        name = f"{color}_cube_{i}"
        cq = mc.get_model_xyz(name)
        if not cq:
            continue
        d = math.hypot(wx - cq[0], wy - cq[1])
        if d < bestd:
            best, bestd = name, d
    if best:
        mc.get_logger().info(f"[锁定] 视觉世界({wx:.2f},{wy:.2f}) → {best} (与真值差{bestd*100:.1f}cm)")
    return best


# ---------------- 启动自检 ----------------
def wait_ready(mc):
    """等 gz真值(/model_states) + 臂/爪动作服务器 + ATTACHLINK吸附服务; 失败返回原因str"""
    t0 = time.time()
    while time.time() - t0 < 90 and rclpy.ok():
        rclpy.spin_once(mc, timeout_sec=0.2)
        if mc.get_model_pose("six_arm") is not None:
            break
    else:
        return "/model_states 无gz真值(>90s), Gazebo未加载完?"
    if not mc.arm_ac.wait_for_server(timeout_sec=60):
        return "arm_controller 动作服务器未上线(>60s)"
    if not mc.grp_ac.wait_for_server(timeout_sec=30):
        return "gripper_controller 动作服务器未上线(>30s)"
    t0 = time.time()
    while time.time() - t0 < 60 and rclpy.ok():
        try:
            r = subprocess.run(["bash", "-c", "ros2 service list"],
                               capture_output=True, text=True, timeout=15)
            if "/ATTACHLINK" in r.stdout:
                return None
        except Exception:
            pass
        time.sleep(2.0)
    return "/ATTACHLINK 吸附服务未上线(>60s)"


# ---------------- 只测量不抓取 (按键1/2) ----------------
def measure_only(mc, color):
    """OBSERVE拍照测一次, 打印 视觉定位 vs gz真值 的误差(cm) —— 精准度的直接证据"""
    mc.arm_move(OBSERVE, dur=2.0)
    time.sleep(0.5)
    m = mc.vision_measure_cube(color, timeout=3.0)
    mc.arm_move(HOME, dur=2.0)
    if m is None:
        print(f"!!! 腕部相机没看到{CN[color]}球 (可见带约0.3~0.55m且正中心>0.5m是死角; "
              f"检查前视相机里球的位置, 或【3. Eye-in-Hand视觉】页签是否活着)", flush=True)
        return None
    x, y = m
    line = f"[测量] 视觉: 正前{x:.3f}m 横偏{y:+.3f}m"
    cube = identify_cube(mc, color, x, y)
    if cube:
        tb = truth_base(mc, cube)
        if tb:
            err = math.hypot(x - tb[0], y - tb[1])
            line += (f" | 锁定{cube} | gz真值: 正前{tb[0]:.3f}m 横偏{tb[1]:+.3f}m"
                     f" | 视觉误差 {err*100:.1f}cm")
    else:
        line += " | gz真值0.45m内找不到对应方块(认错颜色?)"
    print(line, flush=True)
    # 包络提示 (7.3精对位防呆口径: x∈[0.15,0.9], |y|≤0.25)
    if x < 0.15:
        print("!!! 太近了(<0.15m), 遥控后退一点再抓", flush=True)
    elif x > 0.9:
        print("!!! 太远了(>0.9m), 遥控前进一点再抓", flush=True)
    elif abs(y) > 0.25:
        print(f"!!! 横偏{y:+.3f}m超±0.25m, 用j/l转向对准再抓", flush=True)
    elif x > 0.55:
        print(f"!!! 提示: {x:.3f}m已近可见带边缘(0.55m), 建议遥控前进到0.5m内再抓更稳", flush=True)
    return (x, y)


# ---------------- 视觉快照 (全候选版, 身份锁定伺服用) ----------------
def vision_snapshot(mc, color, timeout=3.0):
    """按快门并等新识别帧, 返回该帧全部目标色检测 [(x,y),...] (base_link平面);
    超时无新帧返回None; 有新帧但没看到目标色返回[] (二者区分, 同7.3任务5口径)"""
    with mc._vinfo_lock:
        n0 = mc._vinfo_seq
    mc.pub_vision.publish(String(data=color))
    t0 = time.time()
    while time.time() - t0 < timeout and rclpy.ok():
        rclpy.spin_once(mc, timeout_sec=0.1)
        with mc._vinfo_lock:
            new = mc._vinfo_seq > n0
            data = mc._vinfo
        if not new:
            continue
        try:
            targets = json.loads(data).get("targets", [])
        except Exception:
            return []
        return [(t["base"][0], t["base"][1]) for t in targets
                if t.get("color") == color and t.get("base") is not None]
    return None


# ---------------- [F1] 正交伺服原语 (只走直线+90°弯, 车头永不斜对球排) ----------------
def front_center_cube(mc, color, start=None):
    """真值选球: 前方带(0.15~0.9m)内选目标色球 → (名字,fwd,left) 或 None。
    [N1] start=(x,y)路线起点给出时, 选"离起点最近"的球 —— 即球排靠近家的那一端第一颗
    (比赛抓球顺序: 从近端第一颗开始, 抓完由M6平移宏逐颗推进); 正中球常被夹爪遮挡,
    画面min|y|必选错邻居, 故用真值选球。无start(手动r/b)退|横向|最小(正前那颗)。"""
    rp = mc.get_model_pose("six_arm")
    if not rp:
        return None
    ca, sa = math.cos(rp[2]), math.sin(rp[2])
    best, bestk = None, None
    for i in range(1, 6):
        cq = mc.get_model_xyz(f"{color}_cube_{i}")
        if not cq:
            continue
        dx, dy = cq[0] - rp[0], cq[1] - rp[1]
        fwd = ca * dx + sa * dy
        left = -sa * dx + ca * dy
        if 0.15 <= fwd <= 0.9:
            key = math.hypot(cq[0] - start[0], cq[1] - start[1]) if start else abs(left)
            if bestk is None or key < bestk:
                best, bestk = (f"{color}_cube_{i}", fwd, left), key
    return best


def orthogonal_lateral(mc, y):
    """正交横向平移|y|米: 转90°→直线走→转回90° (y>0左移, y<0右移), 车头航向全程保持正交。
    复用已验收的 yaw_turn/exec_linear (内部自带空格急停轮询)"""
    sgn = 1.0 if y >= 0 else -1.0
    mc.get_logger().info(f"[正交平移] {'左' if sgn > 0 else '右'}移 {abs(y):.3f}m (转90°→走→转回)")
    yaw_turn(mc, sgn * math.pi / 2)
    exec_linear(mc, abs(y))
    yaw_turn(mc, -sgn * math.pi / 2)
    mc.wait_standstill()


# ---------------- 视觉伺服精对位 (任务4迭代·身份锁定版) ----------------
def servo_align(mc, color, cube=None, max_iter=6, start=None):
    """视觉迭代精对位: OBSERVE拍照→收臂→旋转消横向+蠕行消纵向→复拍, 直到残差收敛。

    ⚠️ E2E实测两大陷阱(本函数针对性设计):
    ① 腕部相机地面可见带仅约0.28~0.55m, 且球到正中心会被夹爪/腕部遮挡而出画;
    ② 7.3原版"每轮选|横偏|最小"在方块集群(10cm间距)下会无限跳邻居追球。
    对策: 身份锁定 —— 首轮测量后用gz真值锁定具体方块(cube), 之后每轮以该球真值预期
    为锚, 只接受锚点6cm内的视觉检测(视觉误差~1.5cm, 邻居球10cm必被排除);
    球因居中不可见时, 用真值预期兜底本轮并明示(抓得准不准最终由7.3双闸真值验收)。
    cube: 已锁定的方块名(重试时传入); None=首轮现场识别锁定。
    [F1] 正交化改造: ① 首轮用真值"正前|横向|最小"锚定目标球(正中球常被夹爪遮挡,
    画面min|y|必选错邻居); ② 横向偏差>2cm走正交平移(转90°→走→转回), 不再任意角
    旋转车头斜对球排 —— 斜角夹取是E2E实测弹飞的力学根源。
    [O1] 免翻折改造: ① 目标居中遮挡确认后, 后续轮免抬臂免拍照, 真值直算直到收敛/球偏心;
    ② 收敛当轮不收臂(铁律只约束"底盘动"), 拍照轮臂留OBSERVE与dead_grasp同位姿衔接;
    ③ 拍照抬臂1.2s/settle0.3s提速。底盘修正前一律先收臂(同位姿免动时零开销)。
    返回 (ok, cube_name|None, 最后测量(x,y))"""
    last = None
    n_fb = 0
    blind = False                     # [O1a] 遮挡免拍照模式: 臂不收不抬, 真值直算
    for it in range(1, max_iter + 1):
        m = None
        # ---- [O1a] 免拍照快轮: 已确认遮挡且真值显示球仍在居中带 → 臂不动, 真值直算本轮 ----
        if blind and cube is not None:
            exp = truth_base(mc, cube)
            if exp is not None and abs(exp[1]) < 0.05 and 0.15 < exp[0] < 0.6:
                m = exp
                mc.get_logger().info(f"[精对位] 第{it}轮: 目标仍居中遮挡, 免拍照真值直算 "
                                     f"({exp[0]:.3f},{exp[1]:+.3f}) [O1a]")
            else:
                blind = False          # 球已偏心/出带, 可能可见 → 恢复拍照复核
        if m is None:
            # ---- 拍照轮 ([O1c]抬臂1.2s+settle0.3s提速) ----
            mc.get_logger().info(f"[精对位] 第{it}轮拍照测量...")
            mc.arm_move(OBSERVE, dur=1.2)
            time.sleep(0.3)
            dets = vision_snapshot(mc, color, timeout=3.0)
            if dets is None:
                mc.arm_move(HOME, dur=1.2)
                mc.get_logger().warn(f"[精对位] 相机无新帧(视觉节点挂了?), 中止")
                return False, cube, last
            # ---- 选目标: 首轮真值锚定[F1+N1]; 后续轮锚点6cm内最近检测, 居中不可见则真值兜底 ----
            if cube is None:
                fc = front_center_cube(mc, color, start=start)   # [F1+N1] 真值选球: G链路选离起点最近的第一颗
                if fc is not None:
                    cube = fc[0]
                    tag = "第一个球(离起点最近)" if start else "正前目标"
                    exp = (fc[1], fc[2])
                    cand = [p for p in dets if math.hypot(p[0] - exp[0], p[1] - exp[1]) <= 0.06]
                    if cand:
                        m = min(cand, key=lambda p: math.hypot(p[0] - exp[0], p[1] - exp[1]))
                        mc.get_logger().info(f"[精对位] 锁定{tag} {cube} (真值锚定+视觉复核)")
                    else:
                        m = exp
                        blind = True                   # [O1a] 确认遮挡, 下轮起免拍照
                        mc.get_logger().info(f"[精对位] 锁定{tag} {cube} (真值锚定; 球居中/被遮挡, 真值兜底)")
                else:
                    if not dets:
                        mc.arm_move(HOME, dur=1.2)
                        mc.get_logger().warn(f"[精对位] 未识别到{CN[color]}球 "
                                             "(可见带约0.3~0.55m, 正中心>0.5m是死角), 中止, 请遥控调整")
                        return False, None, last
                    m = min(dets, key=lambda p: abs(p[1]))
                    cube = identify_cube(mc, color, m[0], m[1])
                    if cube is None:
                        mc.arm_move(HOME, dur=1.2)
                        mc.get_logger().warn(f"[精对位] 视觉测到球但gz真值0.45m内找不到对应方块, 中止(认错颜色?)")
                        return False, None, last
                    mc.get_logger().info(f"[精对位] 锁定目标 {cube} (真值带内无正前球, 退画面居中口径)")
            else:
                exp = truth_base(mc, cube)              # 锁定球的真值预期基坐标(world系精确)
                if exp is None:
                    mc.arm_move(HOME, dur=1.2)
                    mc.get_logger().warn("[精对位] gz真值缺失, 中止")
                    return False, cube, last
                cand = [p for p in dets if math.hypot(p[0] - exp[0], p[1] - exp[1]) <= 0.06]
                if cand:
                    m = min(cand, key=lambda p: math.hypot(p[0] - exp[0], p[1] - exp[1]))
                elif abs(exp[1]) < 0.05 and 0.15 < exp[0] < 0.6:
                    n_fb += 1
                    blind = True                       # [O1a] 确认遮挡, 下轮起免拍照
                    mc.get_logger().info(f"[精对位] 目标居中不可见(被夹爪遮挡/出画), "
                                         f"用真值预期({exp[0]:.3f},{exp[1]:+.3f})兜底本轮")
                    m = exp
                else:
                    mc.arm_move(HOME, dur=1.2)
                    mc.get_logger().warn(f"[精对位] 检测与锁定球断档(预期{exp[0]:.3f},{exp[1]:+.3f}; "
                                         f"检测{[(round(a,2),round(b,2)) for a,b in dets]}), 中止")
                    return False, cube, last
        x, y = m
        # 防呆①读数合理包络 (7.3口径): 认错块/深度炸 即弃
        if not (0.15 <= x <= 0.9 and abs(y) <= 0.25):
            mc.arm_move(HOME, dur=1.2)
            mc.get_logger().warn(f"[精对位] 读数离谱(x={x:.3f},y={y:+.3f}), 拒收中止, 请遥控重新对准")
            return False, cube, last
        last = (x, y)
        dyaw = math.atan2(y, x)                  # 横向偏差 → 转向角
        dx = math.hypot(x, y) - REACH            # 纵向偏差(转后距离=hypot) → 蠕行量
        plan = f"正交平移{y:+.3f}m" if abs(y) > 0.02 else f"微调转向{math.degrees(dyaw):+.1f}°"
        mc.get_logger().info(f"[精对位] 第{it}轮: 正前{x:.3f}m 横偏{y:+.3f}m "
                             f"→ {plan} 蠕行{dx:+.3f}m")
        if abs(dyaw) <= 0.02 and abs(dx) <= 0.015:
            mc.wait_standstill()
            fb = f" (含真值兜底{n_fb}轮)" if n_fb else ""
            mc.get_logger().info(f"[精对位] 收敛 ✅ (残差 横{y*1000:+.0f}mm 纵{dx*1000:+.0f}mm){fb}")
            return True, cube, last              # [O1b] 不收臂, 拍照轮臂留OBSERVE与dead_grasp同位姿衔接
        # 防呆②单次修正上限: 钳制到 ≤15°/≤15cm, 多轮收敛 (粗对位是人控的, 残差可能较大)
        dyaw_c = max(-math.radians(15), min(math.radians(15), dyaw))
        dx_c = max(-0.15, min(0.15, dx))
        # 7.3.3铁律: 底盘动前必收臂 ([O1]同位姿免动兜底: 臂已在HOME时此调用零开销)
        mc.arm_move(HOME, dur=1.2)
        # [F1] 横向偏差>2cm走正交平移(转90°→走→转回), 车头永不斜对球排; 仅残差级才微调车头
        if abs(y) > 0.02:
            orthogonal_lateral(mc, max(-0.15, min(0.15, y)))
        elif abs(dyaw_c) > 0.02:
            yaw_turn(mc, dyaw_c)                 # /odom话题闭环 (修复版, 不用7.3 yaw_adjust_by)
        if abs(dx_c) > 0.015:
            mc.creep(dx_c)
        mc.wait_standstill()
    tail = f"最后读数x={last[0]:.3f},y={last[1]:+.3f}" if last else "无有效读数"
    mc.get_logger().warn(f"[精对位] {max_iter}轮未收敛({tail}), 中止抓取, 请遥控再靠近/对准些重试")
    return False, cube, last


# ---------------- 抓取 (按键r/b): 精对位 → 7.3 dead_grasp全闸 → 重试闭环 ----------------
def do_grasp(mc, st, color):
    if st["holding"]:
        print(f"!!! 爪里已持球({st['holding']}), 先按 x 放下再抓", flush=True)
        return
    cn = CN[color]
    mc.phase(f"视觉精对位({cn}球)", arm="对位中")
    mc.wait_standstill()
    ok, cube, m = servo_align(mc, color, start=st.get("route_start"))   # 身份锁定伺服: 返回锁定的方块名
    if not ok:
        st["align_fail"] += 1
        mc.publish_progress(state="精对位失败·待命", arm="收起", ok=st["ok"], fail=st["fail"])
        print(">>> 精对位未达标, 未发起抓取 (请按提示遥控调整后再试)\n", flush=True)
        return
    st["align_ok"] += 1
    tb = truth_base(mc, cube)
    if tb:
        err = math.hypot(m[0] - tb[0], m[1] - tb[1])
        print(f"[锁定目标] {cube} | 视觉定位与gz真值误差: {err*100:.1f}cm", flush=True)
    mc.get_logger().info(f"[锁定目标] {cube} —— 进入7.3 dead_grasp 全闸抓取")
    # ===== 7.3 GRASP阶段: dead_grasp最多3次; [F2]重试安全化: 球不在场/重对位失败即收场, 绝不盲冲盲抓 =====
    mc.phase(f"正在抓取({cube})", arm="抓取中", cube=cube)
    grasped = False
    for attempt in range(1, 4):
        if mc.dead_grasp(cube, color):       # 任务1双闸/任务5视觉校验/任务2抬起验收 全在里面
            grasped = True
            break
        if attempt < 3 and rclpy.ok():
            # [F2] 重试安全化: ① 真值确认球还在可及范围(≤0.6m)——球已飞走, 原地盲抓毫无意义, 直接收场
            #      ② 不再蠕行盲冲0.15m(碾球元凶), 重新精对位即可(伺服自带视觉/真值引导蠕行)
            #      ③ 重对位失败则放弃, 绝不盲抓 (R1修复: 旧代码无视servo_align返回值)
            tb = truth_base(mc, cube)
            if tb is None or math.hypot(tb[0], tb[1]) > 0.6:
                mc.get_logger().error(f"[重试] {cube}已不在可及范围"
                                      f"({'真值缺失' if tb is None else f'真值距车{math.hypot(tb[0], tb[1]):.2f}m'}), "
                                      "放弃重试, 不在原地盲抓")
                break
            mc.get_logger().warn(f"[重试] 第{attempt}次未确认, 收臂+重新精对位 "
                                 f"(球仍在{math.hypot(tb[0], tb[1]):.2f}m处; 共3次封顶, 不蠕行盲冲)")
            mc.arm_move(HOME, dur=2.0)
            ok2, cube2, _ = servo_align(mc, color, cube=cube, max_iter=2)
            if not ok2:
                mc.get_logger().error("[重试] 重对位未达标, 放弃重试, 不盲抓 (R1修复)")
                break
            cube = cube2 or cube
    if grasped:
        st["holding"] = cube
        st["ok"] += 1
        mc.publish_progress(state=f"抓取成功✅({cube})", arm="搬运中",
                            cube=cube, ok=st["ok"], fail=st["fail"])
        print(f"\n>>> ✅ 抓取成功: {cube} (双闸+视觉校验+抬起验收全过, 真抓非虚空!)", flush=True)
        print(f">>> 累计: 成功{st['ok']} / 失败{st['fail']} | 按 x 放回原处可反复测\n", flush=True)
    else:
        st["fail"] += 1
        mc.publish_progress(state=f"抓取失败❌({cube})", arm="收起",
                            cube=cube, ok=st["ok"], fail=st["fail"])
        print(f"\n>>> ❌ 抓取失败: {cube} 3次尝试均未过验收闸 (具体哪道闸拦的见上方红色日志)", flush=True)
        print(f">>> 累计: 成功{st['ok']} / 失败{st['fail']} | 可遥控微调后按 r/b 重试\n", flush=True)


# ---------------- 放回 (按键x) ----------------
def do_place(mc, st):
    cube = st["holding"]
    if not cube:
        print("!!! 爪里没有球, 无需放置", flush=True)
        return
    mc.phase(f"正在放置({cube})", arm="放置中", cube=cube)
    mc.wait_standstill()
    ok = mc.dead_place(cube)                 # 7.3原版: 下降→DETACHLINK(须真成功)→张爪→收臂
    st["holding"] = None
    st["place_ok" if ok else "place_fail"] += 1
    mc.publish_progress(state=f"已放回✅({cube})" if ok else f"放置异常({cube})",
                        arm="收起", cube=cube, ok=st["ok"], fail=st["fail"])
    print(f">>> {'✅ 已放回原处' if ok else '❌ 放置异常(见日志)'}: {cube}, 可继续遥控测下一个\n", flush=True)


# ---------------- [M5] G键一键链路: 回放route1 → 视觉精抓 ----------------
def do_route_grab(mc, st):
    """G键: 回放route1(家→球) → 停稳 → 身份锁定伺服 → dead_grasp全闸 → 持球提示。
    球色取自route1录制时选的颜色; 回放被急停/出错 → 整条链路立即中止, 人工接管。
    注意: 回放从【当前位姿】出发, 发车前请确认已回到示教起点(比赛=出生点, 天然满足)"""
    r1 = st["routes"]["route1"]
    if not r1:
        print("!!! route1(家→球)未录制: 先按 s 走录制向导录一条", flush=True)
        return
    color = r1.get("color")
    if not color:
        print("!!! route1没有目标球颜色记录, 请按 s 重录并选色", flush=True)
        return
    if st["holding"]:
        print(f"!!! 爪里已持球({st['holding']}), 先按 x 放下再抓", flush=True)
        return
    cn = CN[color]
    print(f">>> G一键链路: 回放route1 → 视觉精抓({cn}球)", flush=True)
    mc.phase(f"回放route1({cn}球)", arm="收起")
    mc.arm_move(HOME, dur=2.0)                       # 7.3.3铁律: 底盘动, 臂必收拢
    st["route_start"] = (_ODOM["x"], _ODOM["y"])     # [N1] 记住起点, 供选"离起点最近的第一颗球"
    stt = exec_segments(mc, r1["segs"], label="route1(家→球)")
    if stt != "done":
        st["route_start"] = None
        print(f">>> 回放{('被急停' if stt == 'aborted' else '出错中止')}, 链路中止, 人工接管", flush=True)
        mc.publish_progress(state="回放中止·待命", arm="收起")
        return
    mc.wait_standstill()
    try:
        do_grasp(mc, st, color)                      # 伺服+全闸抓取(复用, 含3次重试闭环)
    finally:
        st["route_start"] = None                     # 用后必清理(含异常路径), 防污染手动r/b选球口径


# ---------------- 主循环: 单线程 select+spin_once (与7.3/正交遥控同风格) ----------------
def main():
    # [信号屏蔽] 本进程只做键盘交互Ctrl+C退出; 屏蔽SIGINT/SIGTERM, 防终端会话/后台管理
    # 信号把rclpy上下文撂停(实测: 臂动作spin中ExternalShutdownException, 元凶即外部SIGHUP/TERM)
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    if not sys.stdin.isatty():
        # 非终端模式(管道喂按键, 自动化调试用): 跳过termios, select+read同样可用
        is_tty = False
    else:
        is_tty = True
    rclpy.init()
    mc = MissionController()
    mc.create_subscription(Odometry, "/odom", _odom_cb, 10)   # 转向闭环+记路(M1)用(话题yaw, 非TF)
    # 启动即展示全键菜单 + 路线状态(M2自动加载), 然后才自检
    print(MENU, flush=True)
    st = {"holding": None, "ok": 0, "fail": 0,
          "align_ok": 0, "align_fail": 0, "place_ok": 0, "place_fail": 0,
          "ui": "menu", "routes": load_routes(), "rec_slot": None, "rec_color": None,
          "rec_warn_t": 0,
          "busy": False, "mon_on": True, "mon_t": 0.0, "mon_state": "far", "mon_bell_t": 0.0}
    print("当前路线:\n" + routes_status(st["routes"]), flush=True)
    print(">>> 启动自检: 等 gz真值/机械臂控制器/夹爪/吸附服务 ...", flush=True)
    err = wait_ready(mc)
    if err:
        print(f"!!! 自检失败: {err}\n!!! 请确认【1. 仿真环境】页签Gazebo已完全加载后重启本测试台", flush=True)
    else:
        print(">>> 自检通过 ✅ (gz真值/臂控/夹爪/ATTACHLINK 全部在线) 可以开始!\n", flush=True)
    mc.publish_progress(task="抓取独立测试", state="待命·遥控粗定位中", arm="收起")
    old = None
    if is_tty:
        import termios, tty
        old = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
    last_hb = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(mc, timeout_sec=0.05)
            now = time.time()
            # [M2断流看门狗] 录制中>2s收不到/odom帧 → 醒目警告(Throttle 3s), 防录完才发现空路线
            if _REC.recording and _REC.last_feed_wall and now - _REC.last_feed_wall > 2.0:
                if now - st.get("rec_warn_t", 0) > 3.0:
                    st["rec_warn_t"] = now
                    mon_clear()
                    print(f"!!! 记路数据断流: {now - _REC.last_feed_wall:.0f}s 没收到/odom帧! "
                          "仿真可能卡死 (可等自愈, 或按 e 中止后重录)", flush=True)
            # [M4] 监控屏: 菜单/录制中 + 非busy(自动运动挂起) + 开关开 → 0.5s单行刷新; 否则清行
            mon_active = (st["mon_on"] and not st["busy"] and st["ui"] in ("menu", "recording"))
            if mon_active and now - st["mon_t"] > 0.5:
                st["mon_t"] = now
                mon_render(mc, st)
            elif not mon_active and _MON_LINE["shown"]:
                mon_clear()
            if now - last_hb > 1.0:          # 待命心跳: Foxglove面板持续在线
                last_hb = now
                hb = f"已持球:{st['holding']}(按x放下)" if st["holding"] else "待命·遥控粗定位中"
                mc.publish_progress(task="抓取独立测试", state=hb,
                                    arm="搬运中" if st["holding"] else "收起",
                                    cube=st["holding"] or "--",
                                    ok=st["ok"], fail=st["fail"])
            if select.select([sys.stdin], [], [], 0)[0]:
                k = sys.stdin.read(1)
                if not k or k == "\x03":     # EOF 或 Ctrl+C
                    break
                mon_clear()                  # 任何按键响应打印前, 先清监控行
                try:
                    ui = st["ui"]
                    # ---- 模态向导状态优先 (选槽位/选球色/录制中/等回车) ----
                    if ui == "pick_slot":
                        wiz_pick_slot(mc, st, k)
                    elif ui == "pick_color":
                        wiz_pick_color(mc, st, k)
                    elif ui == "recording":
                        if k in ("e", "E"):
                            finish_recording(mc, st)
                        elif k in ("s", "S"):
                            print("!!! 已在录制中 (按 e 结束并保存)", flush=True)
                        else:
                            print("!!! 录制中... 开到位停稳后请按 e 结束 (其他键已锁, 防误触)", flush=True)
                    elif ui == "wait_enter":
                        if k in ("\r", "\n"):
                            st["ui"] = "menu"
                            print(MENU, flush=True)
                            print("当前路线:\n" + routes_status(st["routes"]), flush=True)
                        else:
                            print("!!! 请按【回车】进入下一步 (或 Ctrl+C 退出)", flush=True)
                    # ---- 主菜单按键 ----
                    elif k in ("s", "S"):
                        wiz_start(mc, st)
                    elif k in ("e", "E"):
                        print("!!! 未在录制 (先按 s 开始录制向导)", flush=True)
                    elif k in ("v", "V"):
                        st["mon_on"] = not st["mon_on"]
                        print(f">>> 距离监控已{'开启 (0.5s单行刷新, 进黄金射程响铃提示)' if st['mon_on'] else '关闭 (按 v 重开)'}", flush=True)
                    elif k == "1":
                        print(">>> 测量红球(只拍不抓)...", flush=True)
                        run_action(st, measure_only, mc, "red")
                    elif k == "2":
                        print(">>> 测量蓝球(只拍不抓)...", flush=True)
                        run_action(st, measure_only, mc, "blue")
                    elif k == "r":
                        run_action(st, do_grasp, mc, st, "red")
                    elif k == "b":
                        run_action(st, do_grasp, mc, st, "blue")
                    elif k in ("x", "X"):
                        run_action(st, do_place, mc, st)
                    elif k in ("g", "G"):
                        run_action(st, do_route_grab, mc, st)
                    elif k in "NnMmAaBCcHR":
                        print(f"!!! '{k}' 键功能施工中 (任务清单M6~M8, 见MENU标注), 暂未开放", flush=True)
                    elif k in ("h", "?"):
                        print(MENU, flush=True)
                        print("当前路线:\n" + routes_status(st["routes"]), flush=True)
                except Exception as e:
                    import traceback
                    print(f"!!! 动作异常: {e!r} (已拦截, 测试台未退出)", flush=True)
                    print(traceback.format_exc(), flush=True)          # 完整堆栈, 定位用
                    mc.get_logger().error(f"动作异常: {e!r}")
                finally:
                    if is_tty:
                        termios.tcflush(sys.stdin, termios.TCIFLUSH)   # 丢弃长动作期间的误按键
    except KeyboardInterrupt:
        pass
    finally:
        if is_tty and old is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        try:
            mc.publish_progress(state="测试台退出", arm="收起")
            mc.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass                     # SIGTERM时rclpy信号处理器已shutdown过, 二次调用忽略
        print("\n>>> 抓取独立测试台已退出", flush=True)


if __name__ == "__main__":
    main()
