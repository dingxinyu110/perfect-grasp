#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ============================================================
# nav2_show_v505.launch.py —— 完美抓取5.05 面子工程一体化launch
# ------------------------------------------------------------
# 一键拉起: SLAM Toolbox建图 + Nav2导航栈(纯展示) + RViz建图可视化
#
# 【致命冲突防范(用户死命令)】
#   Nav2 纯展示保活, 绝不许碰底盘! 本launch在最外层 GroupAction 施加
#   SetRemap('cmd_vel' → '/nav_cmd_vel_unused'):
#     - navigation_launch.py 默认 use_composition=False(本机已核实),
#       Nav2全部节点=普通进程, 组级remap规则对每个节点强制生效;
#     - controller_server 的硬编码 cmd_vel 输出(Humble无cmd_vel_topic参数,
#       已用strings核实) → 改道废话题;
#     - velocity_smoother 输入 / collision_monitor 输出 → 同步改道, 链路自洽;
#     - 底盘差速插件不在本组内, /cmd_vel 唯一指令源仍是 5.05 主控台。
#   效果: 评委在RViz里即使误点 "2D Nav Goal", Nav2也只会在废话题上空转,
#         机器人纹丝不动。
# ============================================================
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap

# 复用既有资产(原文件一行不动):
SLAM_PARAMS = "/home/ros/Desktop/robot_auto/slam_params.yaml"                       # auto_slam验证可用
NAV_PARAMS = os.path.join(get_package_share_directory("bot_navigation"),
                          "param", "originbot_nav2_2.yaml")                        # 俊俊同款Nav2参数
RVIZ_CFG = os.path.join(get_package_share_directory("bot_navigation"),
                        "rviz", "slam.rviz")                                       # 建图可视化专用配置


def generate_launch_description():
    return LaunchDescription([
        GroupAction([
            # ★ 铁律: Nav2一切 /cmd_vel 输出全部改道废话题, 底盘唯一司机=主控台 ★
            SetRemap("cmd_vel", "/nav_cmd_vel_unused"),

            # SLAM Toolbox 建图 (online_async: 对时钟滞后宽容, 本环境验证可用)
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    get_package_share_directory("slam_toolbox"),
                    "/launch", "/online_async_launch.py"]),
                launch_arguments={"slam_params_file": SLAM_PARAMS,
                                  "use_sim_time": "true"}.items(),
            ),

            # Nav2 导航栈 (SLAM模式, 无AMCL; 纯展示保活: 规划器/代价地图/RViz面板可视)
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    get_package_share_directory("nav2_bringup"),
                    "/launch", "/navigation_launch.py"]),
                launch_arguments={"use_sim_time": "true",
                                  "params_file": NAV_PARAMS,
                                  "autostart": "true",
                                  "use_composition": "false"}.items(),   # 普通进程=remap必生效
            ),
        ]),

        # RViz 建图可视化 (雷达扫图+实时地图+机器人模型; /contest/path可现场Add→Path添加)
        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", RVIZ_CFG],
             parameters=[{"use_sim_time": True}],
             output="screen"),
    ])
