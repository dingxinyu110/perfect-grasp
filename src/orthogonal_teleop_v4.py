#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ============================================================
# 完美抓取4.0 · 正交直角遥控节点 (orthogonal_teleop_v4.py) 【闭嘴版】
# ------------------------------------------------------------
# 与3.0遥控器完全同手感: 直线(前/后) + 精确90°转向(左/右)
#   i / ,  : 前进 / 后退 (odom航向锁定, 自动走直线不跑偏)
#   j / l  : 精确左转90° / 精确右转90° (监听/odom偏航角闭环, 到位自停)
#   k/空格 : 停止
#   q / z  : 线速度 加/减 (默认0.15m/s)
#   w / s  : 角速度 加/减 (默认0.4rad/s)
#   Ctrl+C : 退出
#
# 4.0两条铁律 (根治3.0"两个司机抢一个方向盘"):
#   ① 空档(IDLE)彻底闭嘴: 不再以~25Hz周期发全零Twist (3.0的零速轰炸=急停风暴,
#      是触发Gazebo差速插件残余自转死态的头号元凶); 只在刹停那一瞬双发零速。
#   ② 主控台自动运动期间(/grasp_auto_active=True)整车静默: 已被强制停车并锁
#      行驶键(i/,/j/l), 自动运动一结束立即恢复。示教时主控台不发该标志,
#      遥控手感与3.0完全一致。
# ============================================================
import math
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

HELP = """
============================================================
 完美抓取4.0 正交直角遥控 (只走直线 + 精准90°) 【闭嘴版】
------------------------------------------------------------
   i : 前进 (直线锁定)      , : 后退 (直线锁定)
   j : 精确左转 90°         l : 精确右转 90°
   k / 空格 : 停止
   q / z : 线速度 加/减     w / s : 角速度 加/减
   Ctrl+C : 退出
------------------------------------------------------------
 空档静默: 不按键时本遥控器一条/cmd_vel都不发 (把方向盘让给主控台)
 联动静默: 主控台自动运动(G链路/放球)期间, 本遥控器强制停车+锁行驶键
============================================================"""

LIN_MIN, LIN_MAX, LIN_STEP = 0.05, 0.6, 0.05
ANG_MIN, ANG_MAX, ANG_STEP = 0.1, 1.0, 0.1


def wrap(a):
    """角度归一化到 [-pi, pi]"""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class OrthoTeleopV4(Node):
    TURN_TOL = 0.01      # 转向到位容差 rad (≈0.57°)
    TURN_KP = 2.0        # 转向比例增益
    TURN_MIN_W = 0.1     # 转向最小角速度 (克服静摩擦)
    HOLD_KP = 1.5        # 直线航向锁定增益
    HOLD_MAX_W = 0.3     # 直线最大修正角速度

    def __init__(self):
        super().__init__('orthogonal_teleop_v4')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        # [4.0铁律②] 主控台自动运动标志: True期间本遥控器强制停车+锁行驶键
        self.create_subscription(Bool, '/grasp_auto_active', self.auto_cb, 10)
        self.yaw = None                # 当前偏航角 (来自/odom)
        self.state = 'IDLE'            # IDLE / LINEAR / TURN
        self.lin_dir = 0               # +1前进 -1后退
        self.lin_speed = 0.15          # 线速度 m/s
        self.ang_speed = 0.4           # 角速度 rad/s
        self.heading_ref = 0.0         # 直线锁定的参考航向
        self.turn_target = 0.0         # 转向目标航向
        self._auto = False             # 主控台自动运动中
        self._auto_warn_t = 0.0        # 锁键提示节流

    def odom_cb(self, msg):
        self.yaw = yaw_from_quat(msg.pose.pose.orientation)

    def auto_cb(self, msg):
        """主控台自动运动联动: True瞬间若在开车则立即刹停, 自动运动期间锁行驶键"""
        active = bool(msg.data)
        if active and not self._auto:
            if self.state != 'IDLE':
                self.state = 'IDLE'
                self.pub.publish(Twist())
                self.pub.publish(Twist())           # 双发零速, 确保刹稳
                print('>>> 主控台开始自动运动, 遥控器已强制停车并静默 (自动结束后恢复)')
            else:
                print('>>> 主控台自动运动中, 遥控器静默待命 (仅 k/q/z/w/s 可用)')
        elif not active and self._auto:
            print('>>> 主控台自动运动结束, 遥控器恢复可用 (i/,/j/l/k)')
        self._auto = active

    # ---------------- 按键处理 ----------------
    def handle_key(self, k):
        if self.yaw is None:
            print('!!! 等待 /odom 数据中, 请确认 Gazebo 已启动...')
            return
        # [4.0铁律②] 自动运动期间锁行驶键 (k停/qzws调速仍可用)
        if self._auto and k in ('i', ',', 'j', 'l'):
            t = time.time()
            if t - self._auto_warn_t > 2.0:
                self._auto_warn_t = t
                print('!!! 主控台自动运动中, 行驶键已锁 (急停请到主控台页签按空格)')
            return
        if k in ('k', ' '):
            self.state = 'IDLE'
            self.pub.publish(Twist())
            self.pub.publish(Twist())               # 双发零速, 确保刹稳
            print(f'>>> 已停止 | 当前航向 {math.degrees(self.yaw):.1f}°')
        elif k in ('i', ','):
            if self.state == 'TURN':
                print('... 正在转向中, 到位后再走直线 ...')
                return
            self.state = 'LINEAR'
            self.lin_dir = 1 if k == 'i' else -1
            self.heading_ref = self.yaw   # 锁定当前航向, 走真直线
            d = '前进' if k == 'i' else '后退'
            print(f'>>> {d} | 速度 {self.lin_speed:.2f} m/s | 航向锁定 {math.degrees(self.heading_ref):.1f}° (再按 k 停止)')
        elif k in ('j', 'l'):
            if self.state == 'TURN':
                print('... 正在转向中, 请稍候 ...')
                return
            d = math.pi / 2.0 if k == 'j' else -math.pi / 2.0
            self.state = 'TURN'
            self.turn_target = wrap(self.yaw + d)
            side = '左转' if k == 'j' else '右转'
            print(f'>>> {side}90° 开始 | 当前 {math.degrees(self.yaw):.1f}° → 目标 {math.degrees(self.turn_target):.1f}° | 角速度 {self.ang_speed:.2f} rad/s')
        elif k == 'q':
            self.lin_speed = round(min(LIN_MAX, self.lin_speed + LIN_STEP), 2)
            print(f'>>> 线速度: {self.lin_speed:.2f} m/s')
        elif k == 'z':
            self.lin_speed = round(max(LIN_MIN, self.lin_speed - LIN_STEP), 2)
            print(f'>>> 线速度: {self.lin_speed:.2f} m/s')
        elif k == 'w':
            self.ang_speed = round(min(ANG_MAX, self.ang_speed + ANG_STEP), 2)
            print(f'>>> 角速度: {self.ang_speed:.2f} rad/s')
        elif k == 's':
            self.ang_speed = round(max(ANG_MIN, self.ang_speed - ANG_STEP), 2)
            print(f'>>> 角速度: {self.ang_speed:.2f} rad/s')

    # ---------------- 闭环控制 (~20Hz) ----------------
    def control_step(self):
        # [4.0铁律①] 空档彻底闭嘴: IDLE/无里程计时一条都不发 —— 3.0在这里以~25Hz
        # 周期发全零Twist, 与主控台指令互踩形成急停风暴, 是全线失控的总根源。
        if self.yaw is None or self.state == 'IDLE':
            return
        tw = Twist()
        if self.state == 'LINEAR':
            tw.linear.x = self.lin_dir * self.lin_speed
            err = wrap(self.heading_ref - self.yaw)
            tw.angular.z = max(-self.HOLD_MAX_W, min(self.HOLD_MAX_W, self.HOLD_KP * err))
        elif self.state == 'TURN':
            err = wrap(self.turn_target - self.yaw)
            if abs(err) < self.TURN_TOL:
                self.state = 'IDLE'
                self.pub.publish(Twist())
                self.pub.publish(Twist())   # 双发零速, 确保刹稳 (刹停瞬发, 之后闭嘴)
                print(f'>>> 转向完成 ✔ 到位航向 {math.degrees(self.yaw):.1f}° (误差 {math.degrees(abs(err)):.2f}°)')
                return
            w = self.TURN_KP * err
            w = math.copysign(min(self.ang_speed, max(self.TURN_MIN_W, abs(w))), w)
            tw.angular.z = w
        self.pub.publish(tw)


def main():
    if not sys.stdin.isatty():
        print('!!! 必须在终端窗口中运行 (需要键盘输入)')
        sys.exit(1)
    rclpy.init()
    node = OrthoTeleopV4()
    old_settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    try:
        print(HELP)
        print('>>> 等待 /odom ...', flush=True)
        t0 = time.time()
        while rclpy.ok() and node.yaw is None and time.time() - t0 < 10:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.yaw is not None:
            print(f'>>> 里程计就绪 ✔ 当前航向 {math.degrees(node.yaw):.1f}° (闭嘴版: 空档零发布)', flush=True)
        else:
            print('!!! 10秒未收到 /odom, 仍可按键但车辆不会动, 请检查 Gazebo\n', flush=True)

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if select.select([sys.stdin], [], [], 0)[0]:
                k = sys.stdin.read(1)
                if not k or k == '\x03':    # EOF 或 Ctrl+C
                    break
                node.handle_key(k)
            node.control_step()
            time.sleep(0.03)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        rclpy.shutdown()
        print('\n>>> 正交遥控(闭嘴版)已退出, 车辆已停止')


if __name__ == '__main__':
    main()
