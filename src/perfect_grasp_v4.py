#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
perfect_grasp_v4.py —— 完美抓取4.0主控台 (遥控器闭嘴 + P1/P2补丁移植 全链路MVP)
====================================================================
在 完美抓取3.0 全链路基础上做三处运行时加固 (①③⑤组合, 前三个版本磁盘文件一行不动):

  ① 遥控器闭嘴 (配套 orthogonal_teleop_v4.py):
     - 空档IDLE不再~25Hz周期发全零Twist (3.0的零速轰炸=急停风暴, 触发插件残余自转);
     - 本主控台自动运动期间广播 /grasp_auto_active=True, 遥控器强制停车+锁行驶键,
       彻底消除"两个司机抢一个方向盘"。示教时该标志为False, 遥控手感不变。

  ③ P1/P2补丁移植 (源自 HANDOFF_final_plus.md 〇-A, 俊俊最终版plus已实测标定,
     完美抓取链此前从未打过): 全部为本模块加载时的【内存级monkey-patch】, 不改磁盘文件:
     - P1 位姿滑窗判停: g73.MissionController.wait_standstill 由"/odom瞬时twist
       |v|,|w|<0.01持续1s"(插件残余自转w≈-0.09=阈值9倍永不放行→段间静默死锁)
       改为"/odom位姿滑窗1s内位移<5mm且转角<1.0°放行"; 运动中仍严格拦截, 无逃生门语义保留;
     - P2 段末刹车踢: gst.yaw_turn / gst.exec_linear 包外壳, 段末残余自转>1.5°/s
       反向点冲0.6rad/s×0.4s踢停, 最多2轮(弱力度会打乒乓, 已标定);
       急停/异常路径不踢, 立即交还控制权。

  ⑤ 启动脚本互杀补全 (配套 perfect_grasp_v4.sh): 清理名单覆盖 1.0/2.0/3.0/4.0
     全部主控台与遥控器, 杜绝信号屏蔽留下的僵尸跨场次污染。

链路本身与3.0完全一致 (全部原语零拷贝):
  回放route1 → 锁球 → 正交对齐 → 深抱轻抓 → 逆向回家 → 面向球群
  → 保持面向球群出发 → 正交L型直驶示教点 → dead_place放球+落点验收
  → 空手L型回家 → 恢复出生朝向 → 待命下一轮G。
示教(只需一次): 按T开录 → 遥控器页签开车 → 到位停稳按E保存 (route2槽位)。
"""
import math
import sys
import time
import select
import importlib.util

import rclpy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

# ---------- importlib按路径加载3.0主控台 (顺链带入2.0→1.0→7.3执行器) ----------
V3_PATH = "/home/ros/Desktop/robot_auto/perfect_grasp_v3.py"
_spec = importlib.util.spec_from_file_location("v3", V3_PATH)
v3 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(v3)
v2 = v3.v2                                      # 2.0主控台模块 (_REC2外程记录器/face_balls)
gst = v3.gst                                    # 1.0主控台模块 (全部闭环原语/抓取全闸/自检)
g73 = gst.g73                                   # 7.3执行器模块 (MissionController)
CN = gst.CN


# ==================== [补丁③-P1] 位姿滑窗判停 (替换7.3原版twist判停, 内存级) ====================
def _wait_standstill_pose(self, timeout=None):
    """P1移植(俊俊最终版plus实测语义): 不再用/odom瞬时twist判停 —— Gazebo差速插件急停后
    有持续残余自转(实测twist w≈-0.09rad/s=阈值0.01的9倍, 真值约4.7°/s), 原版永不放行
    →段间静默死锁。改为/odom位姿判停: 相对参考位姿位移<5mm且转角<1.0°的状态持续满1s
    才放行; 一旦动出窗口立即重置参考点重新计时 —— 运动中严格拦截, 无逃生门语义完整保留。
    (初版滑窗实现有"必须恰好对齐1.000s"的浮点陷阱会偶发拒放, 已改参考点计时制)
    timeout形参兼容旧调用, 忽略。"""
    ref = None                                   # (t, x, y, yaw) 静止计时参考点
    while rclpy.ok():
        rclpy.spin_once(self, timeout_sec=0.05)
        x, y, yaw = gst._ODOM["x"], gst._ODOM["y"], gst._ODOM["yaw"]
        if x is None:
            continue
        now = time.time()
        if ref is None:
            ref = (now, x, y, yaw)
            continue
        dist = math.hypot(x - ref[1], y - ref[2])
        rot = abs(gst._wrap(yaw - ref[3]))
        if dist < 0.005 and rot < math.radians(1.0):
            if now - ref[0] >= 1.0:
                self.get_logger().info(f"[停稳·位姿判停] 1s位移{dist*1000:.1f}mm "
                                       f"转角{math.degrees(rot):.2f}° ✅ 放行机械臂")
                return True
        else:
            ref = (now, x, y, yaw)               # 动了 → 参考点重置, 重新计时
    return False


g73.MissionController.wait_standstill = _wait_standstill_pose   # 类级替换: 7.3内部调用同受益


# ==================== [补丁③-P2] 段末刹车踢 (yaw_turn/exec_linear 外壳, 内存级) ====================
def _yaw_rate(mc, dur=0.30):
    """测当前平均自转角速度(rad/s): /odom位姿差分, 窗口dur秒 (测不出按0处理)"""
    y0 = gst._ODOM["yaw"]
    if y0 is None:
        rclpy.spin_once(mc, timeout_sec=0.1)
        y0 = gst._ODOM["yaw"]
        if y0 is None:
            return 0.0
    t0 = time.time()
    while time.time() - t0 < dur:
        rclpy.spin_once(mc, timeout_sec=0.05)
    y1 = gst._ODOM["yaw"]
    dt = time.time() - t0
    if y1 is None or dt < 1e-3:
        return 0.0
    return gst._wrap(y1 - y0) / dt


def _spin_wait(mc, dur):
    """保持回调地等dur秒 (测量前让正常减速尾衰减, 不喂gst._ODOM会读到陈数据)"""
    t0 = time.time()
    while time.time() - t0 < dur:
        rclpy.spin_once(mc, timeout_sec=0.05)


def _brake_kick(mc, label=""):
    """P2移植(俊俊最终版plus标定): 段末残余自转>1.5°/s → 反向点冲0.6rad/s×0.4s踢停,
    最多2轮(弱力度会打乒乓; 实测4.8→0.01°/s)。只在原语正常收尾后调用;
    急停/异常路径不经过本函数, 立即交还控制权。
    注意: 每次判读前先沉淀0.6s再测0.3s —— 段末正常减速尾(1~1.5s自愈)不算残余,
    避免把减速尾误当残余空踢 (空踢反而给车注入能量打乒乓)。"""
    for rnd in (1, 2):
        _spin_wait(mc, 0.6)                      # 先沉淀, 只抓"真残余"
        rate = _yaw_rate(mc, 0.30)
        if abs(math.degrees(rate)) <= 1.5:
            if rnd > 1:
                mc.get_logger().info(f"[刹车踢] [{label}] 残余自转已踢停 "
                                     f"({math.degrees(rate):+.2f}°/s) ✅")
            return True
        mc.get_logger().warn(f"[刹车踢] [{label}] 段末残余自转 {math.degrees(rate):+.1f}°/s "
                             f"> 1.5°/s, 反向点冲踢停 (第{rnd}轮)...")
        tw = Twist()
        tw.angular.z = -math.copysign(0.6, rate)     # 反向点冲
        t0 = time.time()
        while time.time() - t0 < 0.40:
            mc.cmd_pub.publish(tw)
            rclpy.spin_once(mc, timeout_sec=0.02)
        mc.cmd_pub.publish(Twist())
        mc.cmd_pub.publish(Twist())                  # 双发零速
    _spin_wait(mc, 0.6)
    rate = _yaw_rate(mc, 0.30)
    if abs(math.degrees(rate)) <= 1.5:
        mc.get_logger().info(f"[刹车踢] [{label}] 残余自转已踢停 ({math.degrees(rate):+.2f}°/s) ✅")
        return True
    mc.get_logger().error(f"[刹车踢] [{label}] 2轮后仍有残余 {math.degrees(rate):+.1f}°/s, "
                          f"交还位姿判停 (将严格拦截, 不死锁语义不变)")
    return False


_orig_yaw_turn = gst.yaw_turn
_orig_exec_linear = gst.exec_linear


def yaw_turn_kicked(mc, delta, tol=0.015, timeout=20.0):
    """yaw_turn外壳: 正常收尾后补一脚刹车踢 (Aborted等异常直接上抛, 不踢)"""
    r = _orig_yaw_turn(mc, delta, tol, timeout)
    _brake_kick(mc, "转向")
    return r


def exec_linear_kicked(mc, dist, speed=0.18, tol=0.02):
    """exec_linear外壳: 正常收尾后补一脚刹车踢 (Aborted等异常直接上抛, 不踢)"""
    r = _orig_exec_linear(mc, dist, speed, tol)
    _brake_kick(mc, "直线")
    return r


gst.yaw_turn = yaw_turn_kicked                    # gst模块全局替换: exec_segments/正交平移/
gst.exec_linear = exec_linear_kicked              # 伺服/v3 L型行驶 全链路自动受益


# ==================== [补丁①] 自动运动标志: 广播让遥控器闭嘴 ====================
_AUTO = {"pub": None}


def _publish_auto(active):
    if _AUTO["pub"] is not None:
        try:
            _AUTO["pub"].publish(Bool(data=bool(active)))
        except Exception:
            pass


def run_action_v4(st, fn, *args):
    """4.0自动动作统一入口: 期间广播 /grasp_auto_active=True (遥控器强制停车+锁行驶键),
    结束/异常一律恢复False (遥控器自动复活)。示教不走本入口, 遥控不受影响。"""
    _publish_auto(True)
    try:
        return gst.run_action(st, fn, *args)
    finally:
        _publish_auto(False)


# ==================== route2 示教记录器 (4.0自持, 与3.0同阈值/同JSON槽位) ====================
_REC4 = gst.RouteRecorder()          # 手动示教专用; v2._REC2(自动外程)沿用2.0低阈值调校


def _odom_cb_v4(msg):
    """v4 /odom钩子: v2回调(更新gst._ODOM+喂v2._REC2) + 喂v4示教记录器"""
    v2._odom_cb_v2(msg)
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    _REC4.feed(p.x, p.y, yaw,
               msg.twist.twist.linear.x, msg.twist.twist.angular.z,
               msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)


MENU = """
============================================================
 完美抓取4.0 主控台 (遥控器闭嘴 + 残余自转刹车踢 全链路MVP)
============================================================
  G : 一键全链路 —— 回放route1 → 锁球 → 正交对齐 → 深抱轻抓 →
      逆向回家 → 面向球群 → 保持面向出发 → 正交L型直驶示教点 →
      放球+落点验收 → 空手回家+恢复出生朝向, 待命下一轮
 【示教·只需一次】
  T : ▶ 开始示教 route2(家→放置区) —— 切到【3.遥控器(闭嘴版)】页签开车
      (i前进  ,后退  j/l 精确90°  k停止), 到位停稳后回本页签按 E
  E : ■ 结束示教并保存 (存 teach_routes.json 的 route2 槽位)
 【其他】
  x : 把爪里的球放在当前位置
  空格 : 自动运动中急停(最高优先)   h : 重显菜单   Ctrl+C : 退出
------------------------------------------------------------
 4.0加固: ①遥控器空档闭嘴+自动运动期间强制静默 (方向盘独占)
         ③P1位姿判停 + P2段末刹车踢 (根治插件残余自转死锁)
 前提: 发车前机器人须停在示教起点(=出生点); route1由1.0主控台录制
 急停后: 请用遥控器把车开回出生点(车头朝原方向)再按G
============================================================"""


# ---------------- route2 状态行 (4.0文案, 存取复用v3纯函数) ----------------
def routes_status_v4(routes):
    """路线状态: route1行复用1.0口径, route2行换v3语义(家→放置区)并显扩展字段"""
    first = gst.routes_status(routes).split("\n")[0]          # route1行(1.0原版)
    r2 = routes.get("route2")
    if r2:
        e2 = r2.get("end_odom")
        if isinstance(e2, (list, tuple)) and len(e2) == 3:
            extra = f" | 终点({e2[0]:.2f},{e2[1]:.2f},{math.degrees(e2[2]):.0f}°)"
        else:
            extra = " | ⚠缺终点位姿(请用4.0按T重录)"
        second = f"  route2 (家→放置区): {gst.RouteRecorder.brief(r2['segs'])}{extra}"
    else:
        second = "  route2 (家→放置区): 未录制 (按 T 示教)"
    return first + "\n" + second


# ---------------- 示教向导 (T开录 → 遥控器开车 → E保存 / Q取消) ----------------
def begin_teach(mc, st):
    """T键: 开始示教route2。铁律: 开车前收臂; 记录起始位姿(含start_yaw, 回放前对齐用)"""
    if st["holding"]:
        print(f"!!! 爪里已持球({st['holding']}), 先按 x 放下再示教", flush=True)
        return
    t0 = time.time()
    while gst._ODOM["x"] is None and time.time() - t0 < 5.0:
        rclpy.spin_once(mc, timeout_sec=0.1)
    if gst._ODOM["x"] is None:
        print("!!! /odom无数据, 无法示教 (仿真未就绪?)", flush=True)
        return
    mc.arm_move(gst.HOME, dur=2.0)                            # 铁律: 底盘动, 臂必收拢
    st["teach_start"] = (gst._ODOM["x"], gst._ODOM["y"], gst._ODOM["yaw"])
    _REC4.start()
    st["ui"] = "recording"
    mc.publish_progress(task="完美抓取4.0", state="示教route2中(家→放置区)", arm="收起")
    gst.starbox([
        "▶▶ route2 示教已开始 (家→放置区)",
        "",
        f"  起点(应为出生点): ({st['teach_start'][0]:.3f},{st['teach_start'][1]:.3f},"
        f"{math.degrees(st['teach_start'][2]):.1f}°)",
        "  请切到【3.遥控器(闭嘴版)】页签开车:  i前进  ,后退  j/l精确90°  k停止",
        "  (示教期间遥控器照常可用; 只有按G自动链时它才强制静默)",
        "",
        "  到放置区停稳后 → 切回本页签, 按 E 保存 (Q 取消)",
    ])


def finish_teach(mc, st):
    """E键: 闭合并保存route2(含start_yaw/end_odom)"""
    segs = _REC4.finish()
    st["ui"] = "menu"
    if not segs:
        print("!!! 没录到有效运动段, 本次示教已丢弃 (路线文件未改动)", flush=True)
        return
    end = (gst._ODOM["x"], gst._ODOM["y"], gst._ODOM["yaw"])
    try:
        v3.save_route2_v3(segs, st["teach_start"][2], end)
    except Exception as e:
        print(f"!!! 路线文件写入失败: {e} (段序列仍在内存, 重启即丢)", flush=True)
        return
    st["routes"] = v3.load_routes_v3()
    print(f">>> ■ 示教结束, 切段如下:\n    {gst.RouteRecorder.brief(segs)}", flush=True)
    gst.starbox([
        f"✅ route2 (家→放置区) 已保存到 {gst.ROUTES_FILE}",
        f"   {gst.RouteRecorder.brief(segs)}",
        "",
        "  现在按【G】= 抓球 → 回出生点 → 带球到放置区 → 放球 → 空手回家",
    ])
    mc.publish_progress(task="完美抓取4.0", state="route2已保存·待命", arm="收起")


def cancel_teach(mc, st):
    """Q键: 放弃本次示教"""
    _REC4.finish()
    st["ui"] = "menu"
    print(">>> 已取消示教, 路线文件未改动", flush=True)


# ---------------- G键: 4.0全链路 (与3.0同逻辑, 4.0文案) ----------------
def do_chain_v4(mc, st):
    """2.0全链 → route2到区放球 → 空手回家待命。任何失败/急停就地中止, 绝不自动继续。
    (与3.0 do_chain_v3 同逻辑; 全程运行在4.0加固之下: 遥控器静默+P1滑窗判停+P2段末刹车踢)"""
    r1 = st["routes"]["route1"]
    if not r1:
        print("!!! route1(家→球)未录制: 请先用 完美抓取1.0 主控台按 s 走录制向导", flush=True)
        return
    color = r1.get("color")
    if not color:
        print("!!! route1没有目标球颜色记录, 请用1.0主控台按 s 重录并选色", flush=True)
        return
    if st["holding"]:
        print(f"!!! 爪里已持球({st['holding']}), 先按 x 放下再抓", flush=True)
        return
    r2 = st["routes"]["route2"]
    e = r2.get("end_odom") if r2 else None
    r2_l = isinstance(e, (list, tuple)) and len(e) == 3                 # [v3.1] L型直驶: 用终点位姿
    r2_legacy = bool(r2) and isinstance(r2.get("start_yaw"), (int, float))  # 老路: 对齐朝向+逐段回放
    r2_ready = bool(r2) and (r2_l or r2_legacy)
    if r2 and not r2_ready:
        print("!!! route2缺少end_odom/start_yaw(可能被旧版重录覆盖), 本次只跑2.0链路; 请用4.0按 T 重录route2", flush=True)
    elif not r2:
        print(">>> route2(家→放置区)未录制: 本次只跑2.0链路, 回家后按 T 示教", flush=True)
    cn = CN[color]
    # ① 记出生点 (前提: 当前即示教起点)
    t0 = time.time()
    while gst._ODOM["x"] is None and time.time() - t0 < 5.0:
        rclpy.spin_once(mc, timeout_sec=0.1)
    if gst._ODOM["x"] is None:
        print("!!! /odom无数据, 链路中止 (仿真未就绪?)", flush=True)
        return
    birth = (gst._ODOM["x"], gst._ODOM["y"], gst._ODOM["yaw"])
    print(f">>> 4.0全链路: 出生点({birth[0]:.3f},{birth[1]:.3f},{math.degrees(birth[2]):.1f}°)"
          f" → 抓{cn}球 → 回家 → {'送放置区放球→空手回家' if r2_ready else '(route2未录, 仅2.0链路)'}", flush=True)
    # ② 回放route1 (铁律: 底盘动, 臂必收拢)
    mc.phase(f"回放route1({cn}球)", arm="收起")
    mc.arm_move(gst.HOME, dur=2.0)
    st["route_start"] = (birth[0], birth[1])
    v2._REC2.start()                               # 开录外程(回放+伺服+重试全程)
    stt = gst.exec_segments(mc, r1["segs"], label="route1(家→球)")
    if stt != "done":
        v2._REC2.finish()
        st["route_start"] = None
        print(f">>> 回放{('被急停' if stt == 'aborted' else '出错中止')}, 链路中止, 人工接管", flush=True)
        mc.publish_progress(task="完美抓取4.0", state="回放中止·待命", arm="收起")
        return
    mc.wait_standstill()
    # ③ 伺服+全闸抓取 (1.0原版五道闸)
    try:
        gst.do_grasp(mc, st, color)
    finally:
        st["route_start"] = None
    out_segs = v2._REC2.finish()
    cube = st["holding"]
    if not cube:
        print(">>> 未确认抓到球, 链路中止 (可调整后再按 G)", flush=True)
        mc.publish_progress(task="完美抓取4.0", state="抓取失败·待命", arm="收起",
                            ok=st["ok"], fail=st["fail"])
        return
    if not out_segs:
        print("!!! 外程记录为空, 无法自动回程, 人工接管", flush=True)
        return
    # ④ 带球回出生点 (2.0原版: 外程倒序取反)
    mc.phase("带球回出生点", arm="搬运中", cube=cube)
    print(f">>> 抓取成功 ✅ 带球回家: 逆向回放 [{gst.RouteRecorder.brief(out_segs)}] (可随时空格急停)", flush=True)
    stt = gst.exec_segments(mc, out_segs, reverse=True, label="外程逆向(球→家)")
    if stt != "done":
        print(f">>> 回程{('被急停' if stt == 'aborted' else '出错中止')}, 人工接管", flush=True)
        mc.publish_progress(task="完美抓取4.0", state="回程中止·待命", arm="搬运中",
                            cube=cube, ok=st["ok"], fail=st["fail"])
        return
    mc.wait_standstill()
    e_xy = math.hypot(gst._ODOM["x"] - birth[0], gst._ODOM["y"] - birth[1])
    e_yaw = abs(gst._wrap(gst._ODOM["yaw"] - birth[2]))
    print(f"[回家验收] 出生点回归误差: 位置{e_xy*100:.1f}cm 朝向{math.degrees(e_yaw):.1f}° (目标<5cm/<5°)", flush=True)
    # ⑤ 面向球群 (2.0继承)
    v2.face_balls(mc, st, cube)
    # ==================== 3.0新增: route2 投递段 (4.0原样继承) ====================
    if not r2_ready:
        mc.publish_progress(task="完美抓取4.0", state=f"2.0完成✅({cube}在家)·route2未录", arm="搬运中",
                            cube=cube, ok=st["ok"], fail=st["fail"])
        gst.starbox([f"✅ 2.0链路完成: {cube} 已带回出生点",
                     "route2(家→放置区)未就绪 → 按 T 示教后, 下一轮G自动送到放置区"])
        return
    # ⑥⑦ 前往放置区 [v3.1]: 车头保持"面向球群"出发, 正交L型直驶示教点(纵→横→最后对准姿态)
    if r2_l:
        mc.phase("前往放置区", arm="搬运中", cube=cube)
        print(f">>> 带球前往放置区: 保持面向球群出发, 正交L型直驶示教点"
              f"({e[0]:.2f},{e[1]:.2f},{math.degrees(e[2]):.0f}°)", flush=True)
        try:
            v3.drive_to_pose(mc, e[0], e[1], e[2], label="家→放置区")
        except gst.Aborted:
            print(">>> 前往放置区被急停, 人工接管 (遥控器开回出生点, 车头朝原方向)", flush=True)
            mc.publish_progress(task="完美抓取4.0", state="route2中止·待命", arm="搬运中",
                                cube=cube, ok=st["ok"], fail=st["fail"])
            return
    else:
        # 老路(无end_odom, 仅有start_yaw): 对齐示教起始朝向 + 逐段回放
        syaw = r2["start_yaw"]
        d = gst._wrap(syaw - gst._ODOM["yaw"])
        if abs(d) > 0.02:
            mc.get_logger().info(f"[route2] 对齐示教起始朝向: 转{math.degrees(d):+.1f}°")
            gst.yaw_turn(mc, d)
            mc.wait_standstill()
        mc.phase("前往放置区", arm="搬运中", cube=cube)
        print(f">>> 带球前往放置区: 回放route2 [{gst.RouteRecorder.brief(r2['segs'])}]", flush=True)
        stt = gst.exec_segments(mc, r2["segs"], label="route2(家→放置区)")
        if stt != "done":
            print(f">>> route2{('被急停' if stt == 'aborted' else '出错中止')}, 人工接管"
                  f"(恢复方法: 遥控器开回出生点, 车头朝原方向)", flush=True)
            mc.publish_progress(task="完美抓取4.0", state="route2中止·待命", arm="搬运中",
                                cube=cube, ok=st["ok"], fail=st["fail"])
            return
        mc.wait_standstill()
    # ⑧ 放球 + 落点验收 (dead_place原版: 下降→DETACH真成功→张爪→收臂HOME)
    mc.phase(f"正在放置({cube})", arm="放置中", cube=cube)
    ok = mc.dead_place(cube)
    st["holding"] = None
    st["place_ok" if ok else "place_fail"] += 1
    if ok:
        cq = mc.get_model_xyz(cube)
        if cq:
            line = f"[落点验收] {cube} 落点({cq[0]:.2f},{cq[1]:.2f}) 已落地z={cq[2]:.3f}m"
            if r2_l and cq[2] < 0.08:
                # 示教终点(车体位姿) + REACH前伸 = 示教落点; odom≈world(teach_routes.json实测两系对齐)
                ex = e[0] + gst.REACH * math.cos(e[2])
                ey = e[1] + gst.REACH * math.sin(e[2])
                line += f" | 与示教落点偏差{math.hypot(cq[0] - ex, cq[1] - ey) * 100:.1f}cm"
            print(line + (" ✅" if cq[2] < 0.08 else " | ⚠z偏高, 请检查"), flush=True)
    else:
        print(f"!!! 放置异常({cube}), 见上方日志; 仍按流程空手回家", flush=True)
    mc.publish_progress(task="完美抓取4.0",
                        state=f"已放置✅({cube})" if ok else f"放置异常({cube})",
                        arm="收起", cube=cube, ok=st["ok"], fail=st["fail"])
    # ⑨ 空手回家 (臂已在HOME, 铁律满足) + 恢复出生朝向 → 待命下一轮G
    mc.phase("空手回出生点", arm="收起")
    if r2_l:
        try:
            v3.drive_to_pose(mc, birth[0], birth[1], birth[2], label="放置区→家")
        except gst.Aborted:
            print(">>> 空手回家被急停, 请用遥控器开回出生点再按G", flush=True)
            mc.publish_progress(task="完美抓取4.0", state="回家中止·人工接管", arm="收起",
                                ok=st["ok"], fail=st["fail"])
            return
    else:
        stt = gst.exec_segments(mc, r2["segs"], reverse=True, label="route2逆向(区→家)")
        if stt != "done":
            print(f">>> 空手回家{('被急停' if stt == 'aborted' else '出错中止')}, 请用遥控器开回出生点再按G", flush=True)
            mc.publish_progress(task="完美抓取4.0", state="回家中止·人工接管", arm="收起",
                                ok=st["ok"], fail=st["fail"])
            return
        mc.wait_standstill()
        d = gst._wrap(birth[2] - gst._ODOM["yaw"])
        if abs(d) > 0.02:                                # 恢复出生朝向, 保证下一轮G的route1不开歪
            mc.get_logger().info(f"[回家] 恢复出生朝向: 转{math.degrees(d):+.1f}°")
            gst.yaw_turn(mc, d)
            mc.wait_standstill()
    e2_xy = math.hypot(gst._ODOM["x"] - birth[0], gst._ODOM["y"] - birth[1])
    e2_yaw = abs(gst._wrap(gst._ODOM["yaw"] - birth[2]))
    print(f"[回家验收] 空手回归误差: 位置{e2_xy*100:.1f}cm 朝向{math.degrees(e2_yaw):.1f}° (目标<5cm/<5°)", flush=True)
    mc.publish_progress(task="完美抓取4.0", state="4.0完成✅·可按G再来一轮", arm="收起",
                        ok=st["ok"], fail=st["fail"])
    gst.starbox([
        f"✅ 完美抓取4.0 全链路完成: {cube} 已送达放置区, 机器人已回出生点待命",
        f"   回家误差 {e2_xy*100:.1f}cm / {math.degrees(e2_yaw):.1f}° | 按 G 开始下一轮",
    ])


# ---------------- 主循环 (与1.0/2.0/3.0同风格: 单线程 select+spin_once + 示教模态) ----------------
def main():
    # [信号屏蔽] 同1.0/2.0/3.0: 防终端会话/后台管理信号把rclpy上下文撂停
    #            (副作用=关窗口杀不死, 已由⑤启动脚本互杀名单兜底)
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    is_tty = sys.stdin.isatty()
    rclpy.init()
    mc = gst.MissionController()
    _AUTO["pub"] = mc.create_publisher(Bool, "/grasp_auto_active", 10)   # ①遥控器静默联动
    mc.create_subscription(Odometry, "/odom", _odom_cb_v4, 10)   # gst._ODOM + v2._REC2 + v4._REC4
    print(MENU, flush=True)
    st = {"holding": None, "ok": 0, "fail": 0,
          "align_ok": 0, "align_fail": 0, "place_ok": 0, "place_fail": 0,
          "busy": False, "ui": "menu", "teach_start": None,
          "routes": v3.load_routes_v3(), "route_start": None}
    print("当前路线:\n" + routes_status_v4(st["routes"]), flush=True)
    print(">>> 4.0加固已加载: ①遥控器空档闭嘴+自动运动强制静默 | "
          "③P1位姿判停+P2段末刹车踢 | ⑤启动脚本互杀补全", flush=True)
    print(">>> 启动自检: 等 gz真值/机械臂控制器/夹爪/吸附服务 ...", flush=True)
    err = gst.wait_ready(mc)
    if err:
        print(f"!!! 自检失败: {err}\n!!! 请确认【1. 仿真环境】页签Gazebo已完全加载后重启本主控台", flush=True)
    else:
        print(">>> 自检通过 ✅ (gz真值/臂控/夹爪/ATTACHLINK 全部在线) 可以开始!\n", flush=True)
    mc.publish_progress(task="完美抓取4.0", state="待命·按G开始", arm="收起")
    old = None
    if is_tty:
        import termios, tty
        old = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
    last_hb = 0.0
    warn_t = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(mc, timeout_sec=0.05)
            now = time.time()
            if now - last_hb > 1.0:          # 待命心跳: Foxglove面板持续在线 + 遥控器保持可用
                last_hb = now
                if st["ui"] == "recording":
                    hb = "示教route2中(遥控器开车, 回本页签按E保存)"
                elif st["holding"]:
                    hb = f"已持球:{st['holding']}(按x放下)"
                else:
                    hb = "待命·按G开始全链路"
                mc.publish_progress(task="完美抓取4.0", state=hb,
                                    arm="搬运中" if st["holding"] else "收起",
                                    cube=st["holding"] or "--",
                                    ok=st["ok"], fail=st["fail"])
                _publish_auto(False)         # 待命期周期广播False: 遥控器晚启动也能及时恢复
            if select.select([sys.stdin], [], [], 0)[0]:
                k = sys.stdin.read(1)
                if not k or k == "\x03":     # EOF 或 Ctrl+C
                    break
                try:
                    ui = st["ui"]
                    if ui == "recording":
                        if k in ("e", "E"):
                            finish_teach(mc, st)
                        elif k in ("q", "Q", "\x1b"):
                            cancel_teach(mc, st)
                        elif k and now - warn_t > 2.0:
                            warn_t = now
                            print("!!! 示教中... 到位停稳后请按 E 保存 (Q 取消, 其他键已锁)", flush=True)
                    elif k in ("g", "G"):
                        run_action_v4(st, do_chain_v4, mc, st)
                    elif k in ("t", "T"):
                        begin_teach(mc, st)
                    elif k in ("x", "X"):
                        run_action_v4(st, gst.do_place, mc, st)
                    elif k in ("h", "?"):
                        print(MENU, flush=True)
                        print("当前路线:\n" + routes_status_v4(st["routes"]), flush=True)
                    elif k == " ":
                        pass                  # 急停只在自动运动中由poll_space_abort处理
                except Exception as e:
                    import traceback
                    print(f"!!! 动作异常: {e!r} (已拦截, 主控台未退出)", flush=True)
                    print(traceback.format_exc(), flush=True)
                    mc.get_logger().error(f"动作异常: {e!r}")
                finally:
                    if is_tty:
                        termios.tcflush(sys.stdin, termios.TCIFLUSH)   # 丢弃长动作期间的误按键
    except KeyboardInterrupt:
        pass
    finally:
        _publish_auto(False)                 # 退出前务必把方向盘还干净
        if is_tty and old is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        try:
            mc.publish_progress(task="完美抓取4.0", state="主控台退出", arm="收起")
            mc.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        print("\n>>> 完美抓取4.0主控台已退出", flush=True)


if __name__ == "__main__":
    main()
