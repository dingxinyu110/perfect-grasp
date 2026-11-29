#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
perfect_grasp_v5.05.py —— 完美抓取5.05主控台 (全球校园AI算法精英大赛·循环状态机)
====================================================================
接 /task_order 全自动循环: 逐题目条目 → 逐颗球
  S1 前往资源点 → S2 视觉校验(识别资源) → S3 抓取(gst.do_grasp全闸)
  → S4 外程逆放回起点 → S5 前往放置区 → S6 dead_place放置
  → S7 解析逆放回起点 → B1 原点吸附 → 下一颗。

【三大铁律(血泪教训, 违反即失败)】
  ① 封杀一切坐标直驶: 本文件【没有也绝不调用】 drive_to_pose;
  ② 底盘运动【只能】通过 gst.exec_segments(动作清单) 与 gst.orthogonal_lateral(正交平移);
  ③ 底层控制/视觉伺服/抓取全闸 全部原样调用, 一行未重构。

【加固继承(importlib加载4.0即生效, 磁盘零改动)】
  遥控器闭嘴① + P1位姿判停③ + P2段末刹车踢③ + 自动运动静默锁(run_action_v4)。

【四大特殊逻辑】
  C8 红蓝镜像: 蓝球路线 = route1 的 TURN全取反/LIN原样 (起步直线即对称轴, 零坐标运算);
  C4 同色多颗: route1终点用真值 front_center_cube 取横偏Δy(±0.10m截断) → orthogonal_lateral;
  C5 区域偏移: route2(A区)回放完, 原地拼常量正交段 B=[转-90°,LIN1.0,转+90°] C=[...2.0m];
  C6 同区纵深: 第K颗向前推 [("LIN", 0.12×(K-1))]。
"""
import math
import sys
import time
import select
import importlib.util

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool

# ---------- importlib按路径加载4.0主控台 (顺链带入3.0→2.0→1.0→7.3执行器, 加固全继承) ----------
V4_PATH = "/home/ros/Desktop/robot_auto/perfect_grasp_v4.py"
_spec = importlib.util.spec_from_file_location("v4", V4_PATH)
v4 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(v4)
v3, v2, gst, g73 = v4.v3, v4.v2, v4.gst, v4.gst.g73
CN = gst.CN

# ---------- importlib加载题目解析器 (validate_order/extract_json_array 单一事实源) ----------
PARSER_PATH = "/home/ros/Desktop/robot_auto/llm_task_parser.py"
_spec2 = importlib.util.spec_from_file_location("parser", PARSER_PATH)
parser = importlib.util.module_from_spec(_spec2)
_spec2.loader.exec_module(parser)               # 模块级只有常量/函数/类定义, main()有保护

# ==================== 拍板定死值 (文件头部常量, 随时可改) ====================
ZONE_SEGS = {                                   # [C5] 区域偏移正交常量段: route2回放完后原地拼接
    "A": [],
    "B": [("TURN", -math.pi / 2), ("LIN", 1.0), ("TURN", +math.pi / 2)],   # A→B 右移1.0m
    "C": [("TURN", -math.pi / 2), ("LIN", 2.0), ("TURN", +math.pi / 2)],   # A→C 右移2.0m
}
ZONE_DEEP_STEP = 0.12                           # [C6] 同区第K颗往区深处步进 (m/颗)
SAME_COLOR_STEP = 0.10                          # [C4] 同色第N颗横向偏移截断 (±m)
SNAP_XY_TOL = 0.05                              # [B1] 原点吸附位置阈值 (m)
SNAP_YAW_TOL = math.radians(5.0)                # [B1] 原点吸附朝向阈值
SNAP_MAX = 0.5                                  # [B1] 偏差超此值跳过吸附(防野值), 人工检查

MENU = """
============================================================
 完美抓取5.05 主控台 (大赛循环状态机 | 红蓝镜像+正交拼接)
============================================================
  全自动: 收到 /task_order 即开跑 (解析器发题后无需按键)
  G : 重跑当前题目 (题目已存时)     T/E/Q : 示教route2(家→A区)/保存/取消
  x : 把爪里的球放在当前位置        空格 : 自动运动中急停(最高优先)
  h : 重显菜单+路线/题目状态        Ctrl+C : 退出
------------------------------------------------------------
 单颗流程: S1前往资源点 → S2视觉校验 → S3全闸抓取 → S4倒放回家
         → S5回放route2+区域正交拼接 → S6放置 → S7倒放回家 → B1原点吸附
 铁律: 无drive_to_pose; 底盘只走 exec_segments/orthogonal_lateral
 前提: 机器人停在出生点; route1(1.0录制)/route2(已示教)在册
============================================================"""


# ==================== [C8] 红蓝镜像推导 (零坐标运算) ====================
def mirror_segs(segs):
    """以起步直线为对称轴镜像动作清单: TURN全取反(左↔右), LIN原样。
    route1去红球区(-1.6,+0.5)朝+y ↔ 镜像去蓝球区(-1.6,-0.5)朝-y, 伺服几何严格同构。"""
    return [(t, -v) if t == "TURN" else (t, v) for t, v in segs]


# ==================== [C4] 同色第N颗横向偏移 (真值定向, ±0.10m截断) ====================
def same_color_offset(mc, st, color):
    """route1终点: 真值front_center_cube选'离起点最近的剩余同色球'(与伺服同一锚点口径),
    取其车体系横偏left, ±0.10m截断 → orthogonal_lateral。外程记录器自动录入, 回程倒放。"""
    fc = gst.front_center_cube(mc, color, start=st.get("route_start"))
    if not fc:
        mc.get_logger().warn("[C4] 真值前方带内找不到同色球, 不偏移, 交给伺服目视搜索")
        return
    name, fwd, left = fc
    dy = max(-SAME_COLOR_STEP, min(SAME_COLOR_STEP, left))
    if abs(dy) < 0.02:
        mc.get_logger().info(f"[C4] 目标{name}横偏{left:+.3f}m 无需偏移")
        return
    mc.get_logger().info(f"[C4] 目标{name} 横偏{left:+.3f}m → 截断{dy:+.3f}m 正交平移")
    gst.orthogonal_lateral(mc, dy)


# ==================== [S2] 视觉校验 (识别资源; 相机+真值双口径) ====================
def vision_check(mc, color):
    """单拍校验目标色: 相机看到→✅; 相机未见但真值在前方带内→兜底✅(同7.3老路); 都没有→❌"""
    cn = CN[color]
    dets = gst.vision_snapshot(mc, color, timeout=3.0)
    if dets:
        print(f"[视觉校验] 看到{len(dets)}颗{cn}球 ✅", flush=True)
        return True
    fc = gst.front_center_cube(mc, color)
    if fc:
        print(f"[视觉校验] 相机未见{cn}球, 真值{fc[0]}在正前{fc[1]:.2f}m带内, 兜底继续 ✅", flush=True)
        return True
    print(f"[视觉校验] 相机与真值均未见{cn}球 ❌", flush=True)
    return False


def ensure_color(mc, color):
    """S2重试: 校验不过 → 正交微调再找(先右0.10m后左0.10m, ≤2次; 两次净位移=0自动回原位)"""
    if vision_check(mc, color):
        return True
    for direction in (-1, +1):
        print(f"[视觉校验] 横向微调{direction * SAME_COLOR_STEP:+.2f}m 再找...", flush=True)
        gst.orthogonal_lateral(mc, direction * SAME_COLOR_STEP)     # Aborted上抛给主链
        mc.wait_standstill()
        if vision_check(mc, color):
            return True
    return False


# ==================== [B1] 原点吸附 (极简正交段, 无新控制环) ====================
def origin_snap(mc, birth):
    """每轮回程后: 偏差>5cm分解为最多两段微正交(纵exec_segments/横orthogonal_lateral),
    >5°一段TURN回正; 偏差>0.5m跳过(防野值)。返回False=被急停(链路中止)。"""
    x, y, h = gst._ODOM["x"], gst._ODOM["y"], gst._ODOM["yaw"]
    dx, dy = birth[0] - x, birth[1] - y
    err = math.hypot(dx, dy)
    d_yaw = gst._wrap(birth[2] - h)
    if err <= SNAP_XY_TOL and abs(d_yaw) <= SNAP_YAW_TOL:
        print(f"[原点吸附] 偏差{err*100:.1f}cm/{math.degrees(abs(d_yaw)):.1f}° 免吸附 ✅", flush=True)
        return True
    ca, sa = math.cos(h), math.sin(h)
    fwd = ca * dx + sa * dy
    left = -sa * dx + ca * dy
    print(f"[原点吸附] 偏差{err*100:.1f}cm → 微正交: 纵{fwd:+.3f}m 横{left:+.3f}m", flush=True)
    if err > SNAP_MAX:
        print(f"!!! 偏差{err*100:.0f}cm > {SNAP_MAX*100:.0f}cm, 跳过吸附(防野值), 请人工检查", flush=True)
    else:
        if abs(fwd) > 0.02:
            stt = gst.exec_segments(mc, [("LIN", fwd)], label="原点吸附·纵")
            if stt != "done":
                return False
        if abs(left) > 0.02:
            try:
                gst.orthogonal_lateral(mc, left)
            except gst.Aborted:
                return False
        mc.wait_standstill()
    d2 = gst._wrap(birth[2] - gst._ODOM["yaw"])
    if abs(d2) > SNAP_YAW_TOL:
        stt = gst.exec_segments(mc, [("TURN", d2)], label="原点吸附·回正")
        if stt != "done":
            return False
        mc.wait_standstill()
    e2 = math.hypot(birth[0] - gst._ODOM["x"], birth[1] - gst._ODOM["y"])
    print(f"[原点吸附] 完成, 残余偏差{e2*100:.1f}cm ✅", flush=True)
    return True


# ==================== S1~S4: 抓一颗球并带回起点 ====================
def grab_one(mc, st, color, k, birth):
    """S1前往资源点(C8镜像/C4偏移) → S2视觉校验 → S3全闸抓取 → S4外程逆放。False=中止"""
    r1 = st["routes"]["route1"]
    if not r1:
        print("!!! route1(家→球区)未录制: 请先用 完美抓取1.0 主控台按 s 录制", flush=True)
        return False
    base_color = r1.get("color") or "red"
    mirrored = (color != base_color)
    segs = mirror_segs(r1["segs"]) if mirrored else list(r1["segs"])          # [C8]
    cn = CN[color]
    # ---- S1 前往资源点 ----
    mc.phase(f"前往资源点({cn}球区·第{k}颗)", arm="收起")
    # 【取证复测·用户拍板防弹衣】臂控4次重试仍抛异常时: 大字警告+链路中止待命, 绝不杀主控台进程
    try:
        mc.arm_move(gst.HOME, dur=2.0)                                # 铁律: 底盘动, 臂必收拢
    except Exception as e:
        print(f"\n{'!' * 64}\n!!! [防弹衣] 收臂 arm_move 连续失败已拦截: {e!r}\n"
              f"!!! 主控台保持存活, 链路中止待命 (人工处理后可按G重跑)\n{'!' * 64}\n", flush=True)
        return False
    st["route_start"] = (birth[0], birth[1])                      # 伺服锚点: 离起点最近的剩余同色球
    v2._REC2.start()                                              # 开录外程(回放+偏移+伺服全程)
    print(f">>> S1 回放route1({'镜像' if mirrored else '原路'}→{cn}球区): "
          f"[{gst.RouteRecorder.brief(segs)}]", flush=True)
    stt = gst.exec_segments(mc, segs, label=f"route1({'镜像' if mirrored else '原路'})")
    if stt != "done":
        v2._REC2.finish()
        st["route_start"] = None
        print(f">>> S1回放{('被急停' if stt == 'aborted' else '出错中止')}, 链路中止, 人工接管", flush=True)
        return False
    mc.wait_standstill()
    if k >= 2:                                                    # [C4] 同色第N颗
        try:
            same_color_offset(mc, st, color)
        except gst.Aborted:
            v2._REC2.finish()
            st["route_start"] = None
            print(">>> C4偏移被急停, 链路中止, 人工接管", flush=True)
            return False
        mc.wait_standstill()
    # ---- S2 视觉校验 (识别资源) ----
    mc.phase("识别资源(视觉校验)", arm="收起")
    try:
        okc = ensure_color(mc, color)
    except gst.Aborted:
        v2._REC2.finish()
        st["route_start"] = None
        print(">>> 视觉校验被急停, 链路中止, 人工接管", flush=True)
        return False
    if not okc:
        v2._REC2.finish()
        st["route_start"] = None
        print(">>> 视觉校验两次微调仍未找到目标色, 链路中止, 人工接管", flush=True)
        return False
    # ---- S3 抓取 (1.0原版全闸) ----
    mc.phase(f"抓取中({cn}第{k}颗)", arm="抓取中")
    try:
        gst.do_grasp(mc, st, color)
    finally:
        st["route_start"] = None
    out_segs = v2._REC2.finish()
    cube = st["holding"]
    if not cube:
        print(">>> 未确认抓到球, 链路中止 (可人工调整后再按G)", flush=True)
        return False
    if not out_segs:
        print("!!! 外程记录为空, 无法自动回程, 人工接管", flush=True)
        return False
    # ---- S4 返回起点 (外程倒着念, 含C4/微调/伺服全部修正) ----
    mc.phase("返回起点", arm="搬运中", cube=cube)
    print(f">>> S4 抓取成功✅ 带球回家: 逆向回放 [{gst.RouteRecorder.brief(out_segs)}]", flush=True)
    stt = gst.exec_segments(mc, out_segs, reverse=True, label="外程逆向(球区→家)")
    if stt != "done":
        print(f">>> S4回程{('被急停' if stt == 'aborted' else '出错中止')}, 人工接管", flush=True)
        return False
    mc.wait_standstill()
    e = math.hypot(gst._ODOM["x"] - birth[0], gst._ODOM["y"] - birth[1])
    print(f"[回家验收] 出生点回归误差: {e*100:.1f}cm", flush=True)
    return True


# ==================== S5~S7: 送一颗球到放置区并空手回家 ====================
def deliver_one(mc, st, region, k_placed, birth):
    """S5回放route2+C5区域偏移+C6纵深 → S6 dead_place → S7解析逆放。False=中止"""
    r2 = st["routes"]["route2"]
    if not r2:
        print("!!! route2(家→A区)未录制: 请按 T 示教后再来", flush=True)
        return False
    cube = st["holding"]
    zsegs = ZONE_SEGS[region]                                     # [C5] 常量正交段
    d_deep = ZONE_DEEP_STEP * k_placed                            # [C6] 纵深步进
    # ---- S5 前往放置区 ----
    mc.phase(f"前往放置区({region}区)", arm="搬运中", cube=cube)
    print(f">>> S5 回放route2(家→A区): [{gst.RouteRecorder.brief(r2['segs'])}]", flush=True)
    stt = gst.exec_segments(mc, r2["segs"], label="route2(家→A区)")
    if stt != "done":
        print(f">>> S5回放{('被急停' if stt == 'aborted' else '出错中止')}, 人工接管", flush=True)
        return False
    mc.wait_standstill()
    if zsegs:
        print(f">>> [C5] {region}区常量正交拼接: [{gst.RouteRecorder.brief(zsegs)}]", flush=True)
        stt = gst.exec_segments(mc, zsegs, label=f"A→{region}区偏移")
        if stt != "done":
            print(f">>> C5偏移{('被急停' if stt == 'aborted' else '出错中止')}, 人工接管", flush=True)
            return False
        mc.wait_standstill()
    if d_deep > 0.02:
        print(f">>> [C6] 本区第{k_placed + 1}颗, 向区深处推进{d_deep:.2f}m", flush=True)
        stt = gst.exec_segments(mc, [("LIN", d_deep)], label="同区纵深")
        if stt != "done":
            print(f">>> C6纵深{('被急停' if stt == 'aborted' else '出错中止')}, 人工接管", flush=True)
            return False
        mc.wait_standstill()
    # ---- S6 放置 ----
    mc.phase(f"放置中({cube}→{region}区)", arm="放置中", cube=cube)
    mc.wait_standstill()
    ok = mc.dead_place(cube)
    st["holding"] = None
    st["place_ok" if ok else "place_fail"] += 1
    if ok:
        cq = mc.get_model_xyz(cube)
        if cq:
            print(f"[落点验收] {cube} 落点({cq[0]:.2f},{cq[1]:.2f}) z={cq[2]:.3f}m"
                  + (" ✅" if cq[2] < 0.08 else " ⚠z偏高, 请检查"), flush=True)
    else:
        print(f"!!! 放置异常({cube}), 见日志; 仍按流程空手回家", flush=True)
    # ---- S7 返回起点 (解析逆放: 纵深→区域偏移→route2, 严格倒序取反) ----
    mc.phase("返回起点", arm="收起")
    back = ([("LIN", -d_deep)] if d_deep > 0.02 else []) \
        + gst.reverse_segments(zsegs) + gst.reverse_segments(r2["segs"])
    print(f">>> S7 空手回家: 逆向回放 [{gst.RouteRecorder.brief(back)}]", flush=True)
    stt = gst.exec_segments(mc, back, label=f"{region}区→家(逆向)")
    if stt != "done":
        print(f">>> S7回程{('被急停' if stt == 'aborted' else '出错中止')}, 人工接管", flush=True)
        return False
    mc.wait_standstill()
    return True


# ==================== 主状态机: 题目循环 ====================
def do_chain_v505(mc, st):
    """/task_order 全自动循环: 外层遍历任务条目, 内层逐颗 S1~S7+B1。失败/急停就地中止。"""
    order = st["order"]
    if not order:
        print("!!! 当前没有题目: 请先用 llm_task_parser 发题 (或粘贴JSON)", flush=True)
        return
    if st["holding"]:
        print(f"!!! 爪里已持球({st['holding']}), 先按 x 放下再开跑", flush=True)
        return
    t0 = time.time()
    while gst._ODOM["x"] is None and time.time() - t0 < 5.0:
        rclpy.spin_once(mc, timeout_sec=0.1)
    if gst._ODOM["x"] is None:
        print("!!! /odom无数据, 链路中止 (仿真未就绪?)", flush=True)
        return
    birth = (gst._ODOM["x"], gst._ODOM["y"], gst._ODOM["yaw"])
    st["birth"] = birth
    total = sum(it["count"] for it in order)
    st["done"], st["total"] = 0, total
    taken = {"red": 0, "blue": 0}                   # 各色已抓颗数 (C4序号)
    zone_k = {"A": 0, "B": 0, "C": 0}               # 各区已放颗数 (C6纵深序号)
    brief = ", ".join(f"{CN[it['color']]}×{it['count']}→{it['region']}区" for it in order)
    gst.starbox([f"🏁 题目开跑 ({total}颗): {brief}",
                 f"   出生点({birth[0]:.3f},{birth[1]:.3f},{math.degrees(birth[2]):.1f}°) | 空格=急停"])
    mc.publish_progress(task="完美抓取5.05", state="题目开跑", arm="收起",
                        done=0, total=total, ok=st["ok"], fail=st["fail"])
    try:
        for item in order:
            color, count, region = item["color"], item["count"], item["region"]
            for _ in range(count):
                taken[color] += 1
                k = taken[color]
                print(f"\n{'=' * 60}\n>>> 第{st['done'] + 1}/{total}颗: "
                      f"{CN[color]}第{k}颗 → {region}区(本区第{zone_k[region] + 1}颗)\n{'=' * 60}", flush=True)
                if not grab_one(mc, st, color, k, birth):
                    mc.publish_progress(task="完美抓取5.05", state="链路中止·人工接管", arm="收起",
                                        done=st["done"], total=total, ok=st["ok"], fail=st["fail"])
                    return
                if not deliver_one(mc, st, region, zone_k[region], birth):
                    mc.publish_progress(task="完美抓取5.05", state="链路中止·人工接管",
                                        arm="搬运中", cube=st["holding"] or "--",
                                        done=st["done"], total=total, ok=st["ok"], fail=st["fail"])
                    return
                zone_k[region] += 1
                mc.phase("原点吸附", arm="收起")                     # [B1]
                if not origin_snap(mc, birth):
                    print(">>> 原点吸附被急停, 链路中止, 人工接管", flush=True)
                    mc.publish_progress(task="完美抓取5.05", state="急停·人工接管", arm="收起",
                                        done=st["done"], total=total, ok=st["ok"], fail=st["fail"])
                    return
                st["done"] += 1
                mc.publish_progress(task="完美抓取5.05", state=f"已完成{st['done']}/{total}", arm="收起",
                                    done=st["done"], total=total, ok=st["ok"], fail=st["fail"])
    except gst.Aborted:
        print("\n■ 已急停! 题目链中止, 人工接管", flush=True)
        mc.publish_progress(task="完美抓取5.05", state="急停·人工接管", arm="收起",
                            done=st["done"], total=total, ok=st["ok"], fail=st["fail"])
        return
    gst.starbox([f"✅ 题目完成: {total}颗球全部送达 ({brief})",
                 f"   抓{st['ok']}成/{st['fail']}败 放{st['place_ok']}成/{st['place_fail']}败 | 待命下一题"])
    mc.publish_progress(task="完美抓取5.05", state="全部完成✅·待命下一题", arm="收起",
                        done=st["done"], total=total, ok=st["ok"], fail=st["fail"])


# ---------------- /task_order 接收 (闩锁兼容; 到达即自动开跑) ----------------
def make_order_cb(mc, st):
    def _cb(msg):
        order, err = parser.validate_order(parser.extract_json_array(msg.data))
        if not order:
            print(f"!!! /task_order 非法已忽略: {err}", flush=True)
            return
        st["order"] = order
        total = sum(it["count"] for it in order)
        brief = ", ".join(f"{CN[it['color']]}×{it['count']}→{it['region']}区" for it in order)
        if st["busy"] or st["ui"] == "recording":
            print(f">>> 题目已存({total}颗: {brief}), 当前忙碌/示教中, 忙完按G执行", flush=True)
            return
        if st["holding"]:
            print(f">>> 题目已存({total}颗: {brief}), 爪里持球, 按x放下后按G执行", flush=True)
            return
        gst.starbox([f"📜 新题目到达 ({total}颗): {brief}", "  机器人自动开跑! (空格=急停)"])
        st["kickoff"] = True            # 【S1修复·用户拍板】回调内只立开跑旗立即返回: 链条挪主循环执行, 根除回调嵌套spin饿死action应答 (主控台不再闪退)
    return _cb


# ---------------- 主循环 (与1.0~4.0同风格: 单线程 select+spin_once + 示教模态) ----------------
def main():
    # [信号屏蔽] 同1.0~4.0: 防终端会话/后台管理信号把rclpy上下文撂停 (⑤互杀名单兜底僵尸)
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    is_tty = sys.stdin.isatty()
    rclpy.init()
    mc = gst.MissionController()
    v4._AUTO["pub"] = mc.create_publisher(Bool, "/grasp_auto_active", 10)   # ①遥控器静默锁(必须接线!)
    qos = QoSProfile(depth=1)
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL                       # 补收闩锁题目
    qos.reliability = ReliabilityPolicy.RELIABLE
    st = {"holding": None, "ok": 0, "fail": 0,
          "align_ok": 0, "align_fail": 0, "place_ok": 0, "place_fail": 0,
          "busy": False, "ui": "menu", "teach_start": None,
          "routes": v3.load_routes_v3(), "route_start": None,
          "order": None, "done": 0, "total": 0, "birth": None, "kickoff": False}   # 【S2】kickoff=自动开跑旗(由_cb立, 主循环消费)
    mc.create_subscription(String, "/task_order", make_order_cb(mc, st), qos)
    mc.create_subscription(Odometry, "/odom", v4._odom_cb_v4, 10)   # gst._ODOM+_REC2+_REC4
    print(MENU, flush=True)
    print("当前路线:\n" + v4.routes_status_v4(st["routes"]), flush=True)
    print(">>> 5.05就绪: C8红蓝镜像 | C4同色偏移 | C5区域拼接 | C6纵深 | B1原点吸附 | 4.0加固①③", flush=True)
    print(">>> 启动自检: 等 gz真值/机械臂控制器/夹爪/吸附服务 ...", flush=True)
    err = gst.wait_ready(mc)
    if err:
        print(f"!!! 自检失败: {err}\n!!! 请确认【1. 仿真环境】页签Gazebo已完全加载后重启本主控台", flush=True)
    else:
        print(">>> 自检通过 ✅ (gz真值/臂控/夹爪/ATTACHLINK 全部在线) 等题目/按G!\n", flush=True)
    mc.publish_progress(task="完美抓取5.05", state="待命·等待题目", arm="收起", done=0, total=0)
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
            # 【S3修复·用户拍板】自动开跑旗在主循环消费: 与按键G完全同上下文(spin_once之外), 不再回调内嵌套spin
            if st["kickoff"] and not st["busy"] and st["ui"] != "recording":
                st["kickoff"] = False
                v4.run_action_v4(st, do_chain_v505, mc, st)
            now = time.time()
            if now - last_hb > 1.0:          # 待命心跳: Foxglove面板常亮 + 遥控器保持可用
                last_hb = now
                if st["ui"] == "recording":
                    hb = "示教route2中(遥控器开车, 回本页签按E保存)"
                elif st["holding"]:
                    hb = f"已持球:{st['holding']}(按x放下)"
                elif st["order"]:
                    hb = f"题目在册({st['total']}颗)·按G开跑"
                else:
                    hb = "待命·等待题目"
                mc.publish_progress(task="完美抓取5.05", state=hb,
                                    arm="搬运中" if st["holding"] else "收起",
                                    cube=st["holding"] or "--",
                                    done=st["done"], total=st["total"],
                                    ok=st["ok"], fail=st["fail"])
                v4._publish_auto(False)      # 待命期周期广播False: 遥控器晚启动也及时恢复
            if select.select([sys.stdin], [], [], 0)[0]:
                k = sys.stdin.read(1)
                if not k or k == "\x03":     # EOF 或 Ctrl+C
                    break
                try:
                    ui = st["ui"]
                    if ui == "recording":
                        if k in ("e", "E"):
                            v4.finish_teach(mc, st)
                        elif k in ("q", "Q", "\x1b"):
                            v4.cancel_teach(mc, st)
                        elif k and now - warn_t > 2.0:
                            warn_t = now
                            print("!!! 示教中... 到位停稳后请按 E 保存 (Q 取消, 其他键已锁)", flush=True)
                    elif k in ("g", "G"):
                        v4.run_action_v4(st, do_chain_v505, mc, st)
                    elif k in ("t", "T"):
                        v4.begin_teach(mc, st)
                    elif k in ("x", "X"):
                        v4.run_action_v4(st, gst.do_place, mc, st)
                    elif k in ("h", "?"):
                        print(MENU, flush=True)
                        print("当前路线:\n" + v4.routes_status_v4(st["routes"]), flush=True)
                        print("当前题目:", st["order"] or "(无)", flush=True)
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
        v4._publish_auto(False)              # 退出前把方向盘还干净
        if is_tty and old is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        try:
            mc.publish_progress(task="完美抓取5.05", state="主控台退出", arm="收起")
            mc.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        print("\n>>> 完美抓取5.05主控台已退出", flush=True)


if __name__ == "__main__":
    main()
