#!/bin/bash
# ============================================================
# 完美抓取5.05.sh —— 全球校园AI算法精英大赛·一键开赛 (精简五页签版)
# ------------------------------------------------------------
# 链路: 大模型发题 → 主控台循环状态机(红蓝镜像+正交拼接) →
#       Eye-in-Hand视觉伺服 · 真值锚定粗定位 · 五道闸防虚空抓取 →
#       示教路线回放送达A/B/C区 → 空手回家 → 原点吸附 → 下一颗
#
# 灵魂护城河 (评委请看这里):
#   绝不盲抓! 每颗球 = 真值粗定位锚定 → Eye-in-Hand单拍校验 →
#   视觉伺服闭环精对准 → 五道物理验收闸(夹爪读数/末端距离/基准照对比/
#   吸附真成功/抬起验收) —— 任何一道不过都判负重试, 绝无虚空吸附。
#
# 铁律: 底盘唯一司机=主控台(动作清单exec_segments/正交平移);
#       无drive_to_pose坐标直飞; Nav2纯展示, cmd_vel已改道废话题;
#       遥控器闭嘴版空档零发布+自动运动强制静默。
#
# ==================== ★ API KEY 配置区 (赛前必查!) ====================
# 【4.API应答】页签联网解析题目需要 DEEPSEEK_API_KEY。两种配法(二选一):
#
#   配法一(推荐, 一劳永逸): 把下面这行的 sk-xxxx 换成你的真实key, 并【取消注释】。
#     本脚本export后, 全部页签自动继承, 一劳永逸。
export DEEPSEEK_API_KEY="sk-REPLACE_WITH_YOUR_KEY"
#
#   配法二(临时): 双击本图标【之前】, 先在任意终端执行:
#     export DEEPSEEK_API_KEY="sk-xxxxxxxxxxxxxxxx"
#
#   智谱用户: 取消下面三行注释并填你的key:
# export LLM_API_KEY="你的智谱key"
# export LLM_BASE_URL="https://open.bigmodel.cn/api/paas/v4"
# export LLM_MODEL="glm-4"
#
#   ※ 详细配置见 llm_task_parser.py 文件头; 断网时可在【4.API应答】
#     粘贴 [ 开头的JSON手动兜底发题。
# =====================================================================

echo "============================================================"
echo " 完美抓取5.05 | 全球校园AI算法精英大赛 (精简五页签)"
echo " 护城河: Eye-in-Hand视觉伺服 × 真值锚定 × 五道闸防虚空抓取"
echo "============================================================"

# ---- API Key 快速自检 (只提示, 不阻塞; 无Key也能用手动JSON兜底) ----
if [ -n "$DEEPSEEK_API_KEY$LLM_API_KEY" ]; then
    echo " ✅ 检测到 API Key, 【4.API应答】联网解析可用"
else
    echo " ⚠️ 未检测到 DEEPSEEK_API_KEY —— 联网解析将不可用!"
    echo "    请编辑本脚本顶部【API KEY 配置区】, 或开赛前 export;"
    echo "    断网时可在【4.API应答】粘贴 [ 开头的JSON手动兜底。"
fi

echo ">>> [完美抓取5.05] 清理残留进程 (互杀名单⑤: 1.0~5.05全清+Nav2/SLAM/RViz)..."
killall -9 gzserver gzclient ros2 rviz2 2>/dev/null
pkill -9 -f "component_container_isolated" 2>/dev/null
pkill -9 -f "ros2 launch" 2>/dev/null
pkill -9 -f "nav2_" 2>/dev/null
pkill -9 -f "lifecycle_manager" 2>/dev/null
pkill -9 -f "async_slam_toolbox" 2>/dev/null
pkill -9 -f "slam_toolbox" 2>/dev/null
pkill -9 -f "rosbridge_websocket" 2>/dev/null
pkill -9 -f "grasp_test" 2>/dev/null
pkill -9 -f "grasp_solo_test[.]py" 2>/dev/null          # 1.0主控台
pkill -9 -f "perfect_grasp_v2[.]py" 2>/dev/null         # 2.0主控台
pkill -9 -f "perfect_grasp_v3[.]py" 2>/dev/null         # 3.0主控台
pkill -9 -f "perfect_grasp_v4[.]py" 2>/dev/null         # 4.0主控台
pkill -9 -f "perfect_grasp_v5[.]05[.]py" 2>/dev/null    # 5.05主控台(只杀.py; 写"perfect_grasp_v5"会匹配本脚本自身→自杀闪退)
pkill -9 -f "llm_task_parser[.]py" 2>/dev/null          # 大模型解析器
pkill -9 -f "status_publisher[.]py" 2>/dev/null         # 状态发布器
pkill -9 -f "eye_in_hand" 2>/dev/null
pkill -9 -f "orthogonal_teleop" 2>/dev/null             # 历代遥控器(名字前缀一致)
pkill -9 -f "robot_state_publisher" 2>/dev/null
(bash -c "source /opt/ros/humble/setup.bash && ros2 daemon stop") >/dev/null 2>&1
pkill -9 -f "ros2-daemon" 2>/dev/null
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
sleep 2

SOURCE_CMD="source /opt/ros/humble/setup.bash && source $HOME/dev_ws/install/setup.bash"

echo ">>> 1/5 启动仿真环境 (Gazebo画面: 红5蓝5方块+放置区)..."
gnome-terminal --tab --title="1.仿真环境" -- bash -c "$SOURCE_CMD && cd $HOME/dev_ws && ros2 launch mybot gazebo_world2.launch.py; exec bash"
sleep 5
echo "    等待3D仿真就绪 (/odom 首帧, 最多60s)..."
if timeout 60 bash -c "source /opt/ros/humble/setup.bash && ros2 topic echo /odom --once >/dev/null 2>&1"; then
    echo "    ✅ 3D场景已就绪 (机器人已生成, /odom在走)"
else
    echo "    !!! 60s未等到/odom, 请检查【1.仿真环境】页签"
fi

echo ">>> 2/5 启动面子工程 (SLAM建图+Nav2展示+RViz | Nav2的cmd_vel已改道/nav_cmd_vel_unused废话题, 纯展示零驱动)..."
gnome-terminal --tab --title="2.面子-Nav2+SLAM+RViz" -- bash -c "$SOURCE_CMD && ros2 launch $HOME/Desktop/robot_auto/nav2_show_v505.launch.py; exec bash"
sleep 5

echo ">>> 3/5 启动 rosbridge (Foxglove 可视化通道, WebSocket 端口 9090)..."
gnome-terminal --tab --title="3.Foxglove桥" -- bash -c "$SOURCE_CMD && ros2 launch rosbridge_server rosbridge_websocket_launch.xml; exec bash"
sleep 2
IP=$(hostname -I 2>/dev/null | awk '{print $1}')
echo "    Foxglove 连接: ws://${IP:-localhost}:9090 (选 Rosbridge 方式; 布局可导入 ~/Desktop/robot_auto/junjun_7.2_foxglove.json)"

# ---------- 后台静默节点 (不占页签; 日志在 /tmp/v505_*.log) ----------
echo ">>> 后台静默拉起: Eye-in-Hand视觉 + 比赛状态发布 (日志: /tmp/v505_eye.log /tmp/v505_status.log)..."
nohup bash -c "$SOURCE_CMD && python3 $HOME/eye_in_hand_node.py --ros-args -p continuous:=false" > /tmp/v505_eye.log 2>&1 &
echo "    Eye-in-Hand视觉 PID=$! (单拍模式 | 护城河: 视觉伺服+五道闸防虚空抓取)"
nohup bash -c "$SOURCE_CMD && python3 $HOME/Desktop/robot_auto/status_publisher.py" > /tmp/v505_status.log 2>&1 &
echo "    比赛状态发布 PID=$! (/contest/task_info·robot_status·progress·path | 状态含护城河展示词)"
# ※ 遥控器(闭嘴版)不自动拉起: 它需要键盘tty, 后台运行会立即退出, 没有意义。
#    需要示教route2时, 请手动开一个终端执行:
#      python3 $HOME/Desktop/robot_auto/orthogonal_teleop_v4.py
sleep 2

echo ">>> 4/5 启动 API应答终端 (DeepSeek/智谱→/task_order | 粘贴题目或[开头JSON手动兜底)..."
gnome-terminal --tab --title="4.API应答" -- bash -c "$SOURCE_CMD && python3 $HOME/Desktop/robot_auto/llm_task_parser.py; exec bash"
sleep 1

echo ">>> 5/5 启动 完美抓取5.05主控台 (循环状态机: 红蓝镜像+正交拼接 | 收到题目自动开跑)..."
gnome-terminal --tab --title="5.完美抓取5.05主控台" -- bash -c "$SOURCE_CMD && python3 $HOME/Desktop/robot_auto/perfect_grasp_v5.05.py; exec bash"

echo ""
echo "============================================================"
echo " ✅ 完美抓取5.05 启动完毕 (五页签+两后台静默节点)!"
echo "   开赛: 【4.API应答】粘贴题目文本回车 (或粘贴[开头JSON)"
echo "         → 【5.主控台】收到 /task_order 自动开跑"
echo "   每颗球: 前往资源点→识别资源(单拍校验)→视觉伺服对准→"
echo "           五道闸抓取→回家→送A/B/C区→放置→空手回家→原点吸附"
echo "   评委看点: /contest/robot_status 实时展示"
echo "             \"视觉伺服对准中\" \"五道闸校验防虚空抓取\" 等字样"
echo "   后台日志: /tmp/v505_eye.log(视觉) /tmp/v505_status.log(状态发布)"
echo "   示教route2: 手动开终端 → python3 ~/Desktop/robot_auto/orthogonal_teleop_v4.py"
echo "   安全: 空格=急停(主控台页签) | Nav2纯展示(废话题隔离)"
echo "============================================================"
