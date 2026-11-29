#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
perfect_grasp_v3.py —— 完美抓取3.0主控台 (抓球→回家→送到放置区→放球→空手回家)
====================================================================
在 完美抓取2.0 全链路基础上追加"第二示教路线"投递段:
  2.0全链(回放route1→锁球→正交对齐→深抱轻抓→逆向回家→面向球群)
  → [v3.1] 保持"面向球群"出发(与上一段结束朝向一致, 用户拍板: 不再背对球群)
  → 正交L型直驶示教终点(纵→横→最后才对准示教姿态, LIFT搬运构型)
  → dead_place放球(DETACH真成功) → 落点验收(gz真值)
  → 空手L型回家 → 恢复出生朝向 → 待命下一轮G。

示教(只需一次): 按T开录 → 遥控器页签开车(只允许 前/后/90°/停, 纯正交可切段)
  → 到位停稳按E保存。路线存 teach_routes.json 的 route2 槽位(与1.0/2.0同源),
  v3追加 start_yaw(向后兼容/老回放路用) + end_odom(v3.1起为L型直驶终点+落点验收) 字段;
  1.0/2.0读取完全兼容(其加载器只读segs/color)。

复用链: importlib加载 perfect_grasp_v2.py → 顺链 grasp_solo_test.py → grasp_test_7.3.py,
  全部原语零拷贝; 前面版本任何热修自动同步。

安全分支(家风): 急停/回放失败/抓取失败 → 链路就地中止绝不自动继续;
  急停后请用遥控器把车开回出生点(车头朝原方向)再按G。
"""
import math
import sys
import time
import json
import select
import importlib.util

import rclpy
from nav_msgs.msg import Odometry

# ---------- importlib按路径加载2.0主控台 (顺链带入1.0与7.3执行器) ----------
V2_PATH = "/home/ros/Desktop/robot_auto/perfect_grasp_v2.py"
_spec = importlib.util.spec_from_file_location("v2", V2_PATH)
v2 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(v2)
gst = v2.gst                                     # 1.0主控台模块(全部闭环原语/抓取全闸/自检)
CN = gst.CN

MENU = """
============================================================
 完美抓取3.0 主控台 (抓球→回家→送到放置区→放球→空手回家 全自动)
============================================================
  G : 一键全链路 —— 2.0全链(抓球+带球回家+面向球群)
      → 保持面向球群出发 → 正交L型直驶示教点 → 放球+落点验收
      → 空手回家+恢复出生朝向, 待命下一轮
 【示教·只需一次】
  T : ▶ 开始示教 route2(家→放置区) —— 切到【3.遥控器】页签开车
      (i前进  ,后退  j/l 精确90°  k停止), 到位停稳后回本页签按 E
  E : ■ 结束示教并保存 (存 teach_routes.json 的 route2 槽位)
 【其他】
  x : 把爪里的球放在当前位置
  空格 : 自动运动中急停(最高优先)   h : 重显菜单   Ctrl+C : 退出
------------------------------------------------------------
 前提: 发车前机器人须停在示教起点(=出生点); route1由1.0主控台录制
 急停后: 请用遥控器把车开回出生点(车头朝原方向)再按G
============================================================"""


# ==================== route2 示教记录器 (默认阈值: 与正交遥控实测速度匹配, 1.0 M1同款) ====================
_REC3 = gst.RouteRecorder()          # 手动示教专用; v2._REC2(自动外程) 沿用2.0低阈值调校


def _odom_cb_v3(msg):
    """v3 /odom钩子: v2回调(更新gst._ODOM+喂v2._REC2) + 喂v3示教记录器"""
    v2._odom_cb_v2(msg)
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    _REC3.feed(p.x, p.y, yaw,
               msg.twist.twist.linear.x, msg.twist.twist.angular.z,
               msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)


# ---------------- route2 存取 (复用teach_routes.json route2槽位, 追加start_yaw/end_odom) ----------------
def load_routes_v3():
    """gst.load_routes(segs口径) + 从原始JSON补回 route2 的 start_yaw/end_odom 扩展字段"""
    routes = gst.load_routes()
    try:
        with open(gst.ROUTES_FILE, "r", encoding="utf-8") as f:
            raw = json.load(f)
        r2 = raw.get("route2")
        if isinstance(r2, dict) and routes.get("route2"):
            routes["route2"]["start_yaw"] = r2.get("start_yaw")
            routes["route2"]["end_odom"] = r2.get("end_odom")
    except Exception:
        pass
    return routes


def save_route2_v3(segs, start_yaw, end_odom):
    """route2 → teach_routes.json: 读原文件只改route2键, route1/routeB等其他内容原样保留"""
    data = {}
    try:
        with open(gst.ROUTES_FILE, "r", encoding="utf-8") as f:
            data = json.load(f)
        if not isinstance(data, dict):
            data = {}
    except Exception:
        data = {}
    data["route2"] = {"segs": [[t, v] for t, v in segs],
                      "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                      "start_yaw": round(start_yaw, 4),
                      "end_odom": [round(v, 4) for v in end_odom]}
    with open(gst.ROUTES_FILE, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)


def routes_status_v3(routes):
    """路线状态: route1行复用1.0口径, route2行换v3语义(家→放置区)并显扩展字段"""
    first = gst.routes_status(routes).split("\n")[0]          # route1行(1.0原版)
    r2 = routes.get("route2")
    if r2:
        e2 = r2.get("end_odom")
        if isinstance(e2, (list, tuple)) and len(e2) == 3:
            extra = f" | 终点({e2[0]:.2f},{e2[1]:.2f},{math.degrees(e2[2]):.0f}°)"
        else:
            extra = " | ⚠缺终点位姿(请用3.0按T重录)"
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
    _REC3.start()
    st["ui"] = "recording"
    mc.publish_progress(task="完美抓取3.0", state="示教route2中(家→放置区)", arm="收起")
    gst.starbox([
        "▶▶ route2 示教已开始 (家→放置区)",
        "",
        f"  起点(应为出生点): ({st['teach_start'][0]:.3f},{st['teach_start'][1]:.3f},"
        f"{math.degrees(st['teach_start'][2]):.1f}°)",
        "  请切到【3.遥控器】页签开车:  i前进  ,后退  j/l精确90°  k停止",
        "",
        "  到放置区停稳后 → 切回本页签, 按 E 保存 (Q 取消)",
    ])


def finish_teach(mc, st):
    """E键: 闭合并保存route2(含start_yaw/end_odom)"""
    segs = _REC3.finish()
    st["ui"] = "menu"
    if not segs:
        print("!!! 没录到有效运动段, 本次示教已丢弃 (路线文件未改动)", flush=True)
        return
    end = (gst._ODOM["x"], gst._ODOM["y"], gst._ODOM["yaw"])
    try:
        save_route2_v3(segs, st["teach_start"][2], end)
    except Exception as e:
        print(f"!!! 路线文件写入失败: {e} (段序列仍在内存, 重启即丢)", flush=True)
        return
    st["routes"] = load_routes_v3()
    print(f">>> ■ 示教结束, 切段如下:\n    {gst.RouteRecorder.brief(segs)}", flush=True)
    gst.starbox([
        f"✅ route2 (家→放置区) 已保存到 {gst.ROUTES_FILE}",
        f"   {gst.RouteRecorder.brief(segs)}",
        "",
        "  现在按【G】= 抓球 → 回出生点 → 带球到放置区 → 放球 → 空手回家",
    ])
    mc.publish_progress(task="完美抓取3.0", state="route2已保存·待命", arm="收起")


def cancel_teach(mc, st):
    """Q键: 放弃本次示教"""
    _REC3.finish()
    st["ui"] = "menu"
    print(">>> 已取消示教, 路线文件未改动", flush=True)


# ---------------- [v3.1] 正交L型行驶 (车头保持出发朝向, 到达前最后才对准目标姿态) ----------------
def drive_to_pose(mc, x, y, yaw=None, label=""):
    """从当前位姿正交L型开到目标点: 先纵向(正=前/负=倒车)后横向(转90°→走→转回), 全程保持
    出发朝向; 最后才转向yaw(给定时)。出发朝向=上一段结束朝向 —— 用户拍板: 去放置区必须
    保持"面向球群"出发, 与上一段(回家+面向球群)结束时的车头方向完全一致。
    内部 exec_linear/orthogonal_lateral/yaw_turn 全闭环; 空格急停抛 gst.Aborted 由调用方处理。"""
    x0, y0, h0 = gst._ODOM["x"], gst._ODOM["y"], gst._ODOM["yaw"]
    dx, dy = x - x0, y - y0
    ca, sa = math.cos(h0), math.sin(h0)
    fwd = ca * dx + sa * dy                         # 纵向(沿出发朝向, 负=倒车)
    left = -sa * dx + ca * dy                       # 横向(左+右-)
    mc.get_logger().info(f"[{label}] L型行驶: 纵{fwd:+.3f}m 横{left:+.3f}m (出发朝向{math.degrees(h0):.0f}°)")
    if abs(fwd) > 0.02:
        gst.exec_linear(mc, fwd)
    if abs(left) > 0.02:
        gst.orthogonal_lateral(mc, left)            # 横移后车头自动回到出发朝向
    if yaw is not None:
        d = gst._wrap(yaw - gst._ODOM["yaw"])
        if abs(d) > 0.02:
            mc.get_logger().info(f"[{label}] 对准目标姿态: 转{math.degrees(d):+.1f}°")
            gst.yaw_turn(mc, d)
    mc.wait_standstill()


# ---------------- G键: 3.0全链路 ----------------
def do_chain_v3(mc, st):
    """2.0全链 → route2到区放球 → 空手回家待命。任何失败/急停就地中止, 绝不自动继续。"""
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
        print("!!! route2缺少end_odom/start_yaw(可能被旧版重录覆盖), 本次只跑2.0链路; 请用3.0按 T 重录route2", flush=True)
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
    print(f">>> 3.0全链路: 出生点({birth[0]:.3f},{birth[1]:.3f},{math.degrees(birth[2]):.1f}°)"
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
        mc.publish_progress(task="完美抓取3.0", state="回放中止·待命", arm="收起")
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
        mc.publish_progress(task="完美抓取3.0", state="抓取失败·待命", arm="收起",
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
        mc.publish_progress(task="完美抓取3.0", state="回程中止·待命", arm="搬运中",
                            cube=cube, ok=st["ok"], fail=st["fail"])
        return
    mc.wait_standstill()
    e_xy = math.hypot(gst._ODOM["x"] - birth[0], gst._ODOM["y"] - birth[1])
    e_yaw = abs(gst._wrap(gst._ODOM["yaw"] - birth[2]))
    print(f"[回家验收] 出生点回归误差: 位置{e_xy*100:.1f}cm 朝向{math.degrees(e_yaw):.1f}° (目标<5cm/<5°)", flush=True)
    # ⑤ 面向球群 (2.0继承)
    v2.face_balls(mc, st, cube)
    # ==================== 3.0新增: route2 投递段 ====================
    if not r2_ready:
        mc.publish_progress(task="完美抓取3.0", state=f"2.0完成✅({cube}在家)·route2未录", arm="搬运中",
                            cube=cube, ok=st["ok"], fail=st["fail"])
        gst.starbox([f"✅ 2.0链路完成: {cube} 已带回出生点",
                     "route2(家→放置区)未就绪 → 按 T 示教后, 下一轮G自动送到放置区"])
        return
    # ⑥⑦ 前往放置区 [v3.1核心改动]: 车头保持"面向球群"出发 —— 与上一段(回家+面向球群)
    #      结束时的朝向完全一致, 不再先背对球群对齐示教朝向。以当前朝向为基准做正交L型
    #      行驶(纵→横→最后才对准示教姿态), 终点=示教记住的end_odom, 闭环直驶不累积回放误差。
    if r2_l:
        mc.phase("前往放置区", arm="搬运中", cube=cube)
        print(f">>> 带球前往放置区: 保持面向球群出发, 正交L型直驶示教点"
              f"({e[0]:.2f},{e[1]:.2f},{math.degrees(e[2]):.0f}°)", flush=True)
        try:
            drive_to_pose(mc, e[0], e[1], e[2], label="家→放置区")
        except gst.Aborted:
            print(">>> 前往放置区被急停, 人工接管 (遥控器开回出生点, 车头朝原方向)", flush=True)
            mc.publish_progress(task="完美抓取3.0", state="route2中止·待命", arm="搬运中",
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
            mc.publish_progress(task="完美抓取3.0", state="route2中止·待命", arm="搬运中",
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
    mc.publish_progress(task="完美抓取3.0",
                        state=f"已放置✅({cube})" if ok else f"放置异常({cube})",
                        arm="收起", cube=cube, ok=st["ok"], fail=st["fail"])
    # ⑨ 空手回家 (臂已在HOME, 铁律满足) + 恢复出生朝向 → 待命下一轮G
    mc.phase("空手回出生点", arm="收起")
    if r2_l:
        try:
            drive_to_pose(mc, birth[0], birth[1], birth[2], label="放置区→家")
        except gst.Aborted:
            print(">>> 空手回家被急停, 请用遥控器开回出生点再按G", flush=True)
            mc.publish_progress(task="完美抓取3.0", state="回家中止·人工接管", arm="收起",
                                ok=st["ok"], fail=st["fail"])
            return
    else:
        stt = gst.exec_segments(mc, r2["segs"], reverse=True, label="route2逆向(区→家)")
        if stt != "done":
            print(f">>> 空手回家{('被急停' if stt == 'aborted' else '出错中止')}, 请用遥控器开回出生点再按G", flush=True)
            mc.publish_progress(task="完美抓取3.0", state="回家中止·人工接管", arm="收起",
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
    mc.publish_progress(task="完美抓取3.0", state="3.0完成✅·可按G再来一轮", arm="收起",
                        ok=st["ok"], fail=st["fail"])
    gst.starbox([
        f"✅ 完美抓取3.0 全链路完成: {cube} 已送达放置区, 机器人已回出生点待命",
        f"   回家误差 {e2_xy*100:.1f}cm / {math.degrees(e2_yaw):.1f}° | 按 G 开始下一轮",
    ])


# ---------------- 主循环 (与1.0/2.0同风格: 单线程 select+spin_once + 示教模态) ----------------
def main():
    # [信号屏蔽] 同1.0/2.0: 防终端会话/后台管理信号把rclpy上下文撂停
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    is_tty = sys.stdin.isatty()
    rclpy.init()
    mc = gst.MissionController()
    mc.create_subscription(Odometry, "/odom", _odom_cb_v3, 10)   # gst._ODOM + v2._REC2 + v3._REC3
    print(MENU, flush=True)
    st = {"holding": None, "ok": 0, "fail": 0,
          "align_ok": 0, "align_fail": 0, "place_ok": 0, "place_fail": 0,
          "busy": False, "ui": "menu", "teach_start": None,
          "routes": load_routes_v3(), "route_start": None}
    print("当前路线:\n" + routes_status_v3(st["routes"]), flush=True)
    print(">>> 启动自检: 等 gz真值/机械臂控制器/夹爪/吸附服务 ...", flush=True)
    err = gst.wait_ready(mc)
    if err:
        print(f"!!! 自检失败: {err}\n!!! 请确认【1. 仿真环境】页签Gazebo已完全加载后重启本主控台", flush=True)
    else:
        print(">>> 自检通过 ✅ (gz真值/臂控/夹爪/ATTACHLINK 全部在线) 可以开始!\n", flush=True)
    mc.publish_progress(task="完美抓取3.0", state="待命·按G开始", arm="收起")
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
            if now - last_hb > 1.0:          # 待命心跳: Foxglove面板持续在线
                last_hb = now
                if st["ui"] == "recording":
                    hb = "示教route2中(遥控器开车, 回本页签按E保存)"
                elif st["holding"]:
                    hb = f"已持球:{st['holding']}(按x放下)"
                else:
                    hb = "待命·按G开始全链路"
                mc.publish_progress(task="完美抓取3.0", state=hb,
                                    arm="搬运中" if st["holding"] else "收起",
                                    cube=st["holding"] or "--",
                                    ok=st["ok"], fail=st["fail"])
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
                        gst.run_action(st, do_chain_v3, mc, st)
                    elif k in ("t", "T"):
                        begin_teach(mc, st)
                    elif k in ("x", "X"):
                        gst.run_action(st, gst.do_place, mc, st)
                    elif k in ("h", "?"):
                        print(MENU, flush=True)
                        print("当前路线:\n" + routes_status_v3(st["routes"]), flush=True)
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
        if is_tty and old is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        try:
            mc.publish_progress(task="完美抓取3.0", state="主控台退出", arm="收起")
            mc.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        print("\n>>> 完美抓取3.0主控台已退出", flush=True)


if __name__ == "__main__":
    main()
