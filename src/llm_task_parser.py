#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
llm_task_parser.py —— 完美抓取5.05 · API应答终端 (大模型题目解析·比赛展示版)
====================================================================
职责 (单一, 不越界):
  接收题目文本 → DeepSeek/智谱(OpenAI协议) → 严格校验的结构化JSON
  → /task_order (std_msgs/String, transient_local, 晚启动的主控台也能补收)

【2026-10-20 通信断层修复 (用户拍板)】
  ① 废除 _stdin_loop 多线程: 改主循环 spin_once + select 非阻塞读键盘,
     【解析+发布全部发生在主线程】, 根除DDS跨线程发布隐患;
  ② _publish 前 time.sleep(0.5) 确保DDS发现机制就绪, 启动再沉淀1.0s;
  ③ 发布后打印【DDS 发送确认】;
  ④ SYS_PROMPT 对齐比赛三种官方映射规则(见下);
  ⑤ 大字号打印: 【大模型响应】【任务下发】【提示】请主控台开始执行……
  ※ 主控台 perfect_grasp_v5.05.py / QoS配置 / 底层抓取逻辑 一行未动。

比赛官方映射规则 (三种题型全覆盖):
  R1 "x代表红色,y代表蓝色;数值大于等于3的去A区,其他颜色去C区"  (颜色直给, 区域按数值)
  R2 "xy中,数值大于等于3值的代表红色,否则代表蓝色;x去B区,y去A区"  (颜色按数值推导, 区域直给)
  R3 "蓝色去B区,红色去C区;xy中,数值大的是蓝色,数值少的是红色"   (颜色按大小推导, 区域按颜色)

配置 (环境变量):
  DEEPSEEK_API_KEY 或 LLM_API_KEY  (必填, 否则只能用[开头JSON手动兜底)
  LLM_BASE_URL  默认 https://api.deepseek.com
  LLM_MODEL     默认 deepseek-chat (智谱: LLM_BASE_URL=https://open.bigmodel.cn/api/paas/v4 LLM_MODEL=glm-4)
  ※ 启动脚本 perfect_grasp_v5.05.sh 顶部有【API KEY 配置区】, 也可直接 export。
"""
import json
import os
import re
import sys
import time
import select

import requests

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String

# ---------------- 配置 (环境变量, 与既有 task_parser 包同款) ----------------
API_KEY = os.environ.get("DEEPSEEK_API_KEY", "") or os.environ.get("LLM_API_KEY", "")
_BASE = os.environ.get("LLM_BASE_URL", "https://api.deepseek.com").rstrip("/")
URL = _BASE + "/chat/completions"
MODEL = os.environ.get("LLM_MODEL", "deepseek-chat")

VALID_COLORS = ("red", "blue")
VALID_REGIONS = ("A", "B", "C")
MAX_COUNT = 10                      # 数量上限 (场上每色只有5颗球, 留一倍余量)

# ---------------- 终端大字色 (仅提示用, 不依赖第三方库) ----------------
RED = "\033[91m"
GREEN = "\033[92m"
BOLD = "\033[1m"
RST = "\033[0m"

SYS_PROMPT = (
    "你是机器人抓取比赛的题目结构化助手。题目给出两种物品(记为x和y)及各自数量, "
    "以及一套映射规则(颜色映射+放置区映射)。把题目翻译成JSON数组, 只输出JSON, 不要任何解释/标记/注释。\n"
    "输出格式: [{\"color\":\"red\"|\"blue\", \"count\":整数(>=1), \"region\":\"A\"|\"B\"|\"C\"}, ...] "
    "每个物品一个元素, 顺序与题目中物品出现顺序一致。\n"
    "判定方法: 先按规则确定每个物品的颜色(红=red/蓝=blue; 可能直接指定, 也可能要按数量是否>=3或数量大小推导); "
    "再按规则确定每个物品的放置区(A/B/C; 可能直接指定, 也可能按颜色或数量推导); count=该物品数量。\n"
    "三种官方规则样例:\n"
    "题: 3件T恤,5条裤子;x代表红色,y代表蓝色;数值大于等于3的去A区,其他颜色去C区\n"
    "出: [{\"color\":\"red\",\"count\":3,\"region\":\"A\"},{\"color\":\"blue\",\"count\":5,\"region\":\"A\"}]\n"
    "(注: 两种数量都>=3故都去A; 若某色数量<3, 该色就去C区)\n"
    "题: 2件T恤,4条裤子;xy中,数值大于等于3的代表红色,否则代表蓝色;x去B区,y去A区\n"
    "出: [{\"color\":\"blue\",\"count\":2,\"region\":\"B\"},{\"color\":\"red\",\"count\":4,\"region\":\"A\"}]\n"
    "(注: T恤2<3→blue且按题去B; 裤子4>=3→red且按题去A)\n"
    "题: 5件T恤,2条裤子;蓝色去B区,红色去C区;xy中,数值大的是蓝色,数值少的是红色\n"
    "出: [{\"color\":\"blue\",\"count\":5,\"region\":\"B\"},{\"color\":\"red\",\"count\":2,\"region\":\"C\"}]\n"
    "(注: 5大→blue→B; 2少→red→C)\n"
    "只输出JSON数组, 不要任何其他文字。"
)


# ==================== 核心逻辑①: JSON提取 (铁律: 本函数一字未动) ====================
def extract_json_array(text):
    """从LLM回复中抠出第一个JSON数组 [...]; 容忍```json包裹/前后废话。失败返回None"""
    m = re.search(r"\[.*\]", text, re.S)
    if not m:
        return None
    try:
        return json.loads(m.group(0))
    except Exception:
        return None


# ==================== 核心逻辑②: 格式校验 (铁律: 本函数一字未动) ====================
def validate_order(obj):
    """严格校验: 返回 (规范化order, None) 或 (None, 错误描述)。
    规范化: color小写, region大写, count转int, 字段缺失/越界一律拒绝。"""
    if not isinstance(obj, list) or not obj:
        return None, "不是非空JSON数组"
    order = []
    for i, it in enumerate(obj):
        if not isinstance(it, dict):
            return None, f"第{i+1}项不是对象"
        color = str(it.get("color", "")).strip().lower()
        region = str(it.get("region", "")).strip().upper()
        try:
            count = int(it.get("count"))
        except Exception:
            return None, f"第{i+1}项count不是整数: {it.get('count')!r}"
        if color not in VALID_COLORS:
            return None, f"第{i+1}项color非法: {color!r} (只认red/blue)"
        if region not in VALID_REGIONS:
            return None, f"第{i+1}项region非法: {region!r} (只认A/B/C)"
        if not (1 <= count <= MAX_COUNT):
            return None, f"第{i+1}项count越界: {count} (1~{MAX_COUNT})"
        order.append({"color": color, "count": count, "region": region})
    return order, None


# ---------------- 大模型调用 (OpenAI协议, requests, 30s超时) ----------------
def call_llm(question, prev_err=None):
    """调一次大模型, 返回原文回复。prev_err非空=携带上一轮校验错误让模型重修。异常抛给上层。"""
    user = question if prev_err is None else (
        f"{question}\n\n(你上一轮的回答无法通过校验: {prev_err}。请重新只输出合法JSON数组。)")
    resp = requests.post(
        URL,
        headers={"Authorization": f"Bearer {API_KEY}", "Content-Type": "application/json"},
        json={"model": MODEL,
              "messages": [{"role": "system", "content": SYS_PROMPT},
                           {"role": "user", "content": user}],
              "temperature": 0.0},
        timeout=30)
    resp.raise_for_status()
    return resp.json()["choices"][0]["message"]["content"]


# ---------------- 节点 ----------------
class LLMTaskParser(Node):
    def __init__(self):
        super().__init__("llm_task_parser")
        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL      # 闩锁: 主控台晚启动也补收
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.pub = self.create_publisher(String, "/task_order", qos)
        self.create_subscription(String, "/task_text", self._topic_cb, 10)
        self._busy = False                                     # 主线程单发标志(无需锁)
        # ---------- 启动自检 (Key存在性大红字提示) ----------
        print("=" * 62, flush=True)
        print(f"{BOLD} 完美抓取5.05 · API应答终端 (大模型题目解析){RST}", flush=True)
        print("=" * 62, flush=True)
        if API_KEY:
            print(f"{GREEN}✅ 检测到 API Key，准备就绪。{RST}", flush=True)
            print(f"    端点: {_BASE} | 模型: {MODEL}", flush=True)
        else:
            print(f'{RED}{BOLD}⚠️ 警告: 未检测到 DEEPSEEK_API_KEY 环境变量！'
                  f'请在启动前执行 export DEEPSEEK_API_KEY="你的key"{RST}', flush=True)
            print(f"{RED}    (联网解析不可用; 仍可粘贴 [ 开头的JSON手动兜底发题){RST}", flush=True)
        print("-" * 62, flush=True)
        print("  用法: 粘贴【题目文本】回车 → 大模型自动解析下发", flush=True)
        print('        或粘贴 [ 开头的JSON → 跳过网络, 手动兜底直发', flush=True)
        print("  支持官方三种映射规则:", flush=True)
        print('   R1: x代表红色,y代表蓝色;数值>=3去A区,其他颜色去C区', flush=True)
        print('   R2: xy中数值>=3的代表红色,否则蓝色;x去B区,y去A区', flush=True)
        print('   R3: 蓝色去B区,红色去C区;xy中数值大的是蓝色,少的是红色', flush=True)
        print("=" * 62, flush=True)
        self.get_logger().info("llm_task_parser 就绪 (API应答终端·主线程发布版)")

    def _topic_cb(self, msg):
        self.handle_text(msg.data, source="/task_text")

    # ==================== 交互打印层 (本次大赛展示版; 核心①②未动; 主线程内调用) ====================
    def handle_text(self, text, source="键盘"):
        text = (text or "").strip()
        if not text:
            return
        if self._busy:
            print("!!! 上一题仍在解析中, 请稍候再试", flush=True)
            return
        self._busy = True
        try:
            # ---- 手动JSON兜底 (跳过网络) ----
            if text.startswith("["):
                order, err = validate_order(extract_json_array(text))
                if order:
                    print("✅ [手动兜底] 收到手动输入的 JSON，直接下发任务！", flush=True)
                    self._publish(order)
                else:
                    print(f"❌ [校验失败] 手动JSON不合法: {err}", flush=True)
                return
            # ---- 联网解析 ----
            if not API_KEY:
                print("❌ [网络错误] 未配置 DEEPSEEK_API_KEY，无法联网解析！"
                      "请手动输入 [ 开头的JSON兜底。", flush=True)
                return
            print(f">>> [题目接收] ({source}) {text}", flush=True)
            print(">>> [网络请求] 正在向大模型发送题目，请求解析...", flush=True)
            try:
                raw = call_llm(text)
            except Exception as e:
                print("❌ [网络错误] 大模型请求失败，请检查网络或 API Key！请手动输入JSON兜底。",
                      flush=True)
                self.get_logger().error(f"LLM调用异常: {e!r}")
                return
            print(">>> [收到响应] 已收到大模型回复，正在校验格式...", flush=True)
            order, err = validate_order(extract_json_array(raw))
            if not order:
                # 网络没问题, 只是格式不对 → 携错误让模型免费重修一次
                print(f">>> [收到响应] 首次校验未过({err}), 已要求大模型重修...", flush=True)
                try:
                    raw = call_llm(text, err)
                except Exception as e:
                    print("❌ [网络错误] 大模型请求失败，请检查网络或 API Key！请手动输入JSON兜底。",
                          flush=True)
                    self.get_logger().error(f"LLM重修异常: {e!r}")
                    return
                print(">>> [收到响应] 已收到重修回复，正在校验格式...", flush=True)
                order, err = validate_order(extract_json_array(raw))
                if not order:
                    print(f"❌ [校验失败] 大模型回复格式不正确: {err}。"
                          "请重新输入题目，或改用 [ 开头的JSON兜底。", flush=True)
                    return
            print("=" * 62, flush=True)
            print(f"【大模型响应】{raw.strip()}", flush=True)
            print(f"✅ [解析成功] 题目已结构化为: {json.dumps(order, ensure_ascii=False)}", flush=True)
            self._publish(order)
        finally:
            self._busy = False

    def _publish(self, order):
        data = json.dumps(order, ensure_ascii=False)
        total = sum(it["count"] for it in order)
        brief = ", ".join(f"{it['color']}×{it['count']}→{it['region']}区" for it in order)
        time.sleep(0.5)                        # 确保DDS发现机制就绪后再发 (防首发丢失)
        self.pub.publish(String(data=data))
        print(f"【任务下发】共{total}颗: {brief}", flush=True)
        print("🚀 [指令下发] 已将任务发送给主控台(/task_order)，机器人马上开始运动！", flush=True)
        print("【提示】请主控台开始执行……", flush=True)
        print("【DDS 发送确认】/task_order 已 publish，请查看主控台是否动作", flush=True)
        print("=" * 62, flush=True)
        self.get_logger().info(f"/task_order 已publish(DDS确认): {data}")


def main():
    rclpy.init()
    node = LLMTaskParser()
    time.sleep(1.0)                            # 启动沉淀: 让DDS发现机制先建立 (修复②)
    # 【修复①】废除_stdin_loop多线程: 主循环 spin_once + select 非阻塞读键盘,
    # 解析与发布全部发生在【主线程】—— 根除DDS跨线程发布隐患
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline()
                if not line:                                 # EOF (管道关闭)
                    break
                try:
                    node.handle_text(line, source="键盘")     # 主线程内解析+发布
                except Exception as e:
                    node.get_logger().error(f"题目处理异常: {e!r}")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
