#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
perfect_grasp_v2.py —— 完美抓取2.0主控台 (抓取 + 带球回出生点 + 面向球群)
====================================================================
在 完美抓取1.0 (grasp_solo_test.py) 全链路基础上追加一段:
  抓取成功 → 沿外程逆向回放回出生点 (外程全程旁路记录, 含伺服修正)
           → 车头转向剩余红/蓝球群真值质心方向 → 停定展示。

复用方式: importlib 按路径加载 grasp_solo_test.py (gst), 全部原语零拷贝:
  exec_segments/yaw_turn (闭环回放+转向) · RouteRecorder (路径切段)
  do_grasp (身份锁定伺服 + 7.3深抱轻抓全闸) · do_place (放回) · wait_ready (自检)
  1.0 文件零改动, 7.3 后续热修自动同步到本主控台。

G键全链路:
  ① 记出生点(x,y,yaw) → ② 开录外程 → ③ 回放route1 → ④ 伺服+全闸抓取
  → ⑤ 成功才回程: 外程逆向回放 (臂保持LIFT搬运构型, 同7.3 NAV_ZONE官方姿势)
  → ⑥ 回家验收 (打印出生点回归误差) → ⑦ 面向剩余球群质心 + 残差验收
安全分支 (1.0家风): 急停/回放失败/抓取失败 → 绝不自动回程, 人工接管。
前提: 发车前机器人须停在示教起点(=出生点), route1 由1.0主控台录制(s/e向导)。
"""
import math
import sys
import time
import select
import importlib.util

import rclpy
from nav_msgs.msg import Odometry

# ---------- importlib按路径加载1.0主控台 (文件名可import化, 模块级只有import/常量/类/函数) ----------
GST_PATH = "/home/ros/Desktop/robot_auto/grasp_solo_test.py"
_spec = importlib.util.spec_from_file_location("gst", GST_PATH)
gst = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gst)          # gst模块级会顺链加载 grasp_test_7.3.py 并打好动作重试补丁

CN = gst.CN

MENU = """
============================================================
 完美抓取2.0 主控台 (抓取 + 带球回家 + 面向球群 全自动)
============================================================
  G : 一键全链路 —— 回放route1 → 锁第一颗球 → 正交对齐 →
      深抱轻抓(五道验收闸) → 带球回出生点 → 面向剩余球群
  x : 把爪里的球放在当前位置 (dead_place, 7.3原版)
  空格 : 自动运动中急停(最高优先)   h : 重显菜单   Ctrl+C : 退出
------------------------------------------------------------
 前提: 发车前机器人须停在示教起点(=出生点);
       route1 未录制时, 请先用 完美抓取1.0 主控台按 s 录制。
============================================================"""


# ==================== v2 专用外程记录器 (阈值调低: 伺服厘米级修正也全录) ====================
# 复用1.0 RouteRecorder, 覆盖4个阈值:
#   TURN_W 0.20→0.08: yaw_turn收尾角速度下限0.1, 默认0.20会把每次转向尾巴丢2~4°,
#                     回程累计朝向就差5~10°, 降到0.08保证转向全程积分;
#   MIN_LIN 0.02→0.005 / MIN_TURN 2°→0.5°: 伺服蠕行/微转修正常在1~3cm/1°量级, 不过滤;
#   LIN_V 0.03→0.02: 配合停车零速噪声更低(仿真odom静止~0), 蠕行0.08仍远高于阈值。
_REC2 = gst.RouteRecorder()
_REC2.TURN_W = 0.08
_REC2.LIN_V = 0.02
_REC2.MIN_LIN = 0.005
_REC2.MIN_TURN = math.radians(0.5)


def _odom_cb_v2(msg):
    """v2 /odom钩子: 喂 gst._ODOM (gst闭环原语的数据源) + v2外程记录器"""
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    gst._ODOM["x"], gst._ODOM["y"], gst._ODOM["yaw"] = p.x, p.y, yaw
    _REC2.feed(p.x, p.y, yaw,
               msg.twist.twist.linear.x, msg.twist.twist.angular.z,
               msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)


# ---------------- 面向剩余球群 (真值质心 + 相对转角, 与坐标系无关) ----------------
def face_balls(mc, st, held):
    """车头转向剩余红/蓝球群(排除爪里held)真值质心方向:
    方位角/需转角度全在world真值系内计算(相对转角与坐标系无关),
    执行用 gst.yaw_turn (/odom闭环P控制, 实测指令+57°物理+56.0°), 转完真值复验残差。"""
    pts = []
    for color in ("red", "blue"):
        for i in range(1, 6):
            name = f"{color}_cube_{i}"
            if name == held:
                continue                      # 排除爪里这颗(它在link6旁, 会带偏质心)
            q = mc.get_model_xyz(name)
            if q:
                pts.append((q[0], q[1]))
    if not pts:
        mc.get_logger().warn("[面向] 场上没有剩余球, 跳过转向")
        return
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    rp = mc.get_model_pose("six_arm")
    if not rp:
        mc.get_logger().warn("[面向] gz真值缺失, 跳过转向")
        return
    bearing = math.atan2(cy - rp[1], cx - rp[0])
    delta = gst._wrap(bearing - rp[2])
    mc.phase("面向球群", arm="搬运中", cube=held)
    mc.get_logger().info(f"[面向] 剩余{len(pts)}颗球质心({cx:.2f},{cy:.2f}) "
                         f"方位{math.degrees(bearing):.0f}°, 需转{math.degrees(delta):+.1f}°")
    gst.yaw_turn(mc, delta)
    mc.wait_standstill()
    rp2 = mc.get_model_pose("six_arm")
    if rp2:
        res = abs(gst._wrap(math.atan2(cy - rp2[1], cx - rp2[0]) - rp2[2]))
        print(f"[面向验收] 车头与球群质心方向残差 {math.degrees(res):.1f}° (目标<3°)", flush=True)


# ---------------- G键: 2.0全链路 ----------------
def do_chain_v2(mc, st):
    """回放route1 → 伺服+全闸抓取 → 成功才带球逆向回家 → 面向球群。失败/急停绝不自动回程。"""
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
    cn = CN[color]
    # ① 记出生点 (等/odom就绪; 前提: 当前即示教起点)
    t0 = time.time()
    while gst._ODOM["x"] is None and time.time() - t0 < 5.0:
        rclpy.spin_once(mc, timeout_sec=0.1)
    if gst._ODOM["x"] is None:
        print("!!! /odom无数据, 链路中止 (仿真未就绪?)", flush=True)
        return
    birth = (gst._ODOM["x"], gst._ODOM["y"], gst._ODOM["yaw"])
    print(f">>> 2.0全链路: 出生点({birth[0]:.3f},{birth[1]:.3f},{math.degrees(birth[2]):.1f}°)"
          f" → 抓{cn}球 → 带球回家 → 面向球群", flush=True)
    # ② 回放route1 (铁律: 底盘动, 臂必收拢)
    mc.phase(f"回放route1({cn}球)", arm="收起")
    mc.arm_move(gst.HOME, dur=2.0)
    st["route_start"] = (birth[0], birth[1])      # 供伺服选"离起点最近的第一颗球"
    _REC2.start()                                  # 开录外程(回放+伺服+重试全程)
    stt = gst.exec_segments(mc, r1["segs"], label="route1(家→球)")
    if stt != "done":
        _REC2.finish()
        st["route_start"] = None
        print(f">>> 回放{('被急停' if stt == 'aborted' else '出错中止')}, 链路中止, 人工接管", flush=True)
        mc.publish_progress(task="完美抓取2.0", state="回放中止·待命", arm="收起")
        return
    mc.wait_standstill()
    # ③ 伺服+全闸抓取 (1.0原版: 身份锁定伺服 + dead_grasp五道闸 + 3次重试闭环)
    try:
        gst.do_grasp(mc, st, color)
    finally:
        st["route_start"] = None
    out_segs = _REC2.finish()                      # 外程记录闭合(回程前停录, 不把回程录进去)
    cube = st["holding"]
    if not cube:
        print(">>> 未确认抓到球, 不自动回程 (可调整后再按 G)", flush=True)
        mc.publish_progress(task="完美抓取2.0", state="抓取失败·待命", arm="收起",
                            ok=st["ok"], fail=st["fail"])
        return
    if not out_segs:
        print("!!! 外程记录为空, 无法自动回程, 人工接管", flush=True)
        return
    # ④ 带球回出生点: 外程逆向回放 (正交路径天然可逆: 倒序+取反)
    mc.phase("带球回出生点", arm="搬运中", cube=cube)
    print(f">>> 抓取成功 ✅ 带球回家: 逆向回放 [{gst.RouteRecorder.brief(out_segs)}] (可随时空格急停)", flush=True)
    stt = gst.exec_segments(mc, out_segs, reverse=True, label="外程逆向(球→家)")
    if stt != "done":
        print(f">>> 回程{('被急停' if stt == 'aborted' else '出错中止')}, 人工接管", flush=True)
        mc.publish_progress(task="完美抓取2.0", state="回程中止·待命", arm="搬运中",
                            cube=cube, ok=st["ok"], fail=st["fail"])
        return
    mc.wait_standstill()
    # ⑤ 回家验收: 实际位姿 vs 出生点
    e_xy = math.hypot(gst._ODOM["x"] - birth[0], gst._ODOM["y"] - birth[1])
    e_yaw = abs(gst._wrap(gst._ODOM["yaw"] - birth[2]))
    print(f"[回家验收] 出生点回归误差: 位置{e_xy*100:.1f}cm 朝向{math.degrees(e_yaw):.1f}°"
          f" (目标<5cm/<5°)", flush=True)
    # ⑥ 面向剩余球群质心
    face_balls(mc, st, cube)
    mc.publish_progress(task="完美抓取2.0", state=f"2.0完成✅({cube}已带回家)", arm="搬运中",
                        cube=cube, ok=st["ok"], fail=st["fail"])
    gst.starbox([
        f"✅ 完美抓取2.0 全链路完成: {cube} 已带回出生点, 车头面向剩余球群",
        f"   回家误差 {e_xy*100:.1f}cm / {math.degrees(e_yaw):.1f}° | 按 x 放球, 按 G 再来一轮",
    ])


# ---------------- 主循环 (与1.0同风格: 单线程 select+spin_once) ----------------
def main():
    # [信号屏蔽] 同1.0: 防终端会话/后台管理信号把rclpy上下文撂停
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    is_tty = sys.stdin.isatty()
    rclpy.init()
    mc = gst.MissionController()
    mc.create_subscription(Odometry, "/odom", _odom_cb_v2, 10)   # gst._ODOM + v2记录器
    print(MENU, flush=True)
    st = {"holding": None, "ok": 0, "fail": 0,
          "align_ok": 0, "align_fail": 0, "place_ok": 0, "place_fail": 0,
          "busy": False, "routes": gst.load_routes(), "route_start": None}
    print("当前路线:\n" + gst.routes_status(st["routes"]), flush=True)
    print(">>> 启动自检: 等 gz真值/机械臂控制器/夹爪/吸附服务 ...", flush=True)
    err = gst.wait_ready(mc)
    if err:
        print(f"!!! 自检失败: {err}\n!!! 请确认【1. 仿真环境】页签Gazebo已完全加载后重启本主控台", flush=True)
    else:
        print(">>> 自检通过 ✅ (gz真值/臂控/夹爪/ATTACHLINK 全部在线) 按 G 开始全链路!\n", flush=True)
    mc.publish_progress(task="完美抓取2.0", state="待命·按G开始", arm="收起")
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
            if now - last_hb > 1.0:          # 待命心跳: Foxglove面板持续在线
                last_hb = now
                hb = f"已持球:{st['holding']}(按x放下)" if st["holding"] else "待命·按G开始全链路"
                mc.publish_progress(task="完美抓取2.0", state=hb,
                                    arm="搬运中" if st["holding"] else "收起",
                                    cube=st["holding"] or "--",
                                    ok=st["ok"], fail=st["fail"])
            if select.select([sys.stdin], [], [], 0)[0]:
                k = sys.stdin.read(1)
                if not k or k == "\x03":     # EOF 或 Ctrl+C
                    break
                try:
                    if k in ("g", "G"):
                        gst.run_action(st, do_chain_v2, mc, st)
                    elif k in ("x", "X"):
                        gst.run_action(st, gst.do_place, mc, st)
                    elif k in ("h", "?"):
                        print(MENU, flush=True)
                        print("当前路线:\n" + gst.routes_status(st["routes"]), flush=True)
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
            mc.publish_progress(task="完美抓取2.0", state="主控台退出", arm="收起")
            mc.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        print("\n>>> 完美抓取2.0主控台已退出", flush=True)


if __name__ == "__main__":
    main()
