# 完美抓取 · Perfect Grasp

> 一套跑在 **ROS 2 + Gazebo** 上的移动抓取系统：底盘自主导航到球前，Eye-in-Hand 视觉伺服对准，夹爪稳稳抓起，再送达到指定区域。
>
> 为「全球校园 AI 算法精英大赛」而写。湖南工程学院 · 北雁南飞队 · 2026。

![技术文档](docs/完美抓取_技术文档.pdf)

## 一句话说清它做了什么

**大模型发题 → 主控台状态机 → 视觉伺服抓取 → 送达 A/B/C 区 → 返回原点 → 下一颗。**

一颗球的全流程：真值锚定粗定位 → Eye-in-Hand 单拍校验 → 视觉伺服闭环对准 →
**五道物理验收闸** → 路线回放送达 → 空手回家。

## 核心设计：为什么它不"盲抓"

台上最怕的是**虚空吸附**——夹爪还没碰到球，程序就报"抓到了"。这套代码用五道闸把这件事堵死：

| 闸 | 判据 |
| --- | --- |
| ① 夹爪读数 | 手指实际闭合量在有效区间 |
| ② 末端距离 | TCP 与目标球心的距离小于阈值 |
| ③ 基准照对比 | 抓取前后图像差异达到吸附特征 |
| ④ 吸附真成功 | 服务返回真实成功，不是超时兜底 |
| ⑤ 抬起验收 | 抬起后球仍在夹爪中 |

**任何一道不过 → 判负、重试**，绝不往下走。

另有两条"铁律"写死在代码里：

- **底盘唯一司机是主控台**：动作清单 `exec_segments` + 正交平移，禁止坐标直飞；
- **Nav2 只做展示**：`cmd_vel` 改道到废话题，避免和主控台抢方向盘。

## 五页签链路

```
完美抓取5.05.desktop
  └─ perfect_grasp_v5.05.sh
       ├─ 页签1  Gazebo 仿真（mybot gazebo_world2.launch.py）
       ├─ 页签2  nav2_show_v505.launch.py（SLAM + Nav2 展示 + RViz）
       ├─ 页签3  rosbridge（Foxglove 桥）
       ├─ 页签4  llm_task_parser.py（API 应答发题）
       └─ 页签5  perfect_grasp_v5.05.py（主控台）
            后台：eye_in_hand_node.py + status_publisher.py
```

## 目录

| 文件 | 作用 |
| --- | --- |
| `src/perfect_grasp_v5.05.py` | 主控台 · 循环状态机 |
| `src/grasp_test_7.3.py` | 底层执行器 · 五道闸 |
| `src/eye_in_hand_node.py` | Eye-in-Hand 视觉节点 |
| `src/llm_task_parser.py` | 大模型发题解析 |
| `src/nav2_show_v505.launch.py` | Nav2 + SLAM 展示 launch |
| `src/slam_params.yaml` | SLAM Toolbox 参数 |
| `src/teach_routes.json` | 已录制路线数据 |
| `src/orthogonal_teleop_v4.py` | 正交遥控器（示教用） |
| `src/status_publisher.py` | 比赛状态发布 |
| `docs/完美抓取_技术文档.pdf` | 完整技术文档（14 页） |

> `perfect_grasp_v2/v3/v4/v5` 是历代主控台，保留用于对比演进。

## 运行

```bash
# 1) 配置 API Key（不要写死在脚本里，用环境变量）
export DEEPSEEK_API_KEY="sk-你的key"

# 2) 一键开赛
cd src
bash perfect_grasp_v5.05.sh
```

系统依赖：ROS 2（Humble 及以上）、Gazebo、Nav2、SLAM Toolbox、rosbridge。
`llm_task_parser.py` 只需标准库 + `requests`，换厂商改 `LLM_BASE_URL` / `LLM_MODEL` 即可。

## 演示视频

> 78 MB 的实机录屏不放在仓库里（会让 clone 变慢）。
> 已作为 **Release 附件** 上传：见仓库右侧 **Releases**。
>
> 也可以看 B 站：`（如果你上传了，把链接填这里）`

## 关于团队

| 角色 | 成员 |
| --- | --- |
| 队长 / 主控与视觉 | 丁鑫雨 |
| 队员 | 宋扬、席嘉璐 |

指导与支持：湖南工程学院

## License

[MIT](LICENSE)
