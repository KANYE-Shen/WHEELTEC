# WHEELTEC v2 · 建图与点选导航

[![离线回归](https://github.com/KANYE-Shen/WHEELTEC/actions/workflows/regression.yml/badge.svg)](https://github.com/KANYE-Shen/WHEELTEC/actions/workflows/regression.yml)　[架构](ARCHITECTURE.md) · [开发与运维](docs/DEVELOPER_WORKFLOW.md) · [历史复盘与恢复](docs/HISTORY.md) · [工程规则](AGENTS.md)

`main` 是 ROS 2 Humble **开发主线**，面向 WHEELTEC `mini_4wd`、RDK X5、N10Plus 雷达和 Astra Pro。先用 Gazebo Fortress 验证建图，再冷启动加载同一张图，最后检查网页点选导航和停车。控制台用 `8080`，不依赖在线 Agent。

> **有四档同图全程通过的记录，仍不放行实车运动。** 其他轮次仍会因低箱阻挡或行人折返而失败。`COMPLETED` 可能只表示到时保存；GitHub CI 不运行 Gazebo，也不检验实车制动。[仿真结果与失败对照](docs/mapping_trials.md#m4-run) · [历史复盘](docs/HISTORY.md#trials)

## 先跑离线回归

在 Ubuntu 22.04 / WSL2 的新终端进入仓库根目录。需要 Humble、colcon、编译和 Python 依赖，见[环境准备](docs/DEVELOPER_WORKFLOW.md#setup)。命令不启动底盘或仿真。

```bash
bash tools/check.sh
(cd web/frontend && npm ci && npm test && npm run build)
```

检查脚本在独立工作区发现、构建并测试三个 ROS 包，再跑后端、仿真指标和机器人配置测试。网页构建产物随 Git 提交，板端不需要 Node.js。

## 在本机仿真

已按[仿真工作区步骤](docs/DEVELOPER_WORKFLOW.md#simulation)构建并导出 `SIM_WS` 后：

```bash
bash sim/run_sim_ui.sh tier1_thin_legs false
```

在隔离网络的仿真机上打开 [localhost:8080](http://localhost:8080)。第二个参数 `true` 可打开 3D 窗口；也可选 `tier2_floor_clutter`、`tier3_dynamic_humans` 或 `tier4_extreme_lab`。

1. **建图**：点「开始全自动建图」。看终端里的停止原因、主动凝视和补扫率。需要时可手动保存。默认地图名前缀是 `lab_map`，再次保存会覆盖同名文件，请先备份。
2. **重载**：结束探索并等待保存完成。内置启动器只列出同名前缀下非空的 `.yaml`、`.pgm`、`.posegraph`、`.data` 四件套。点「载入并导航」会停掉当前栈并启动定位栈，**不是**在当前栈里打开一张图片。
3. **导航**：先核对地图、起点和朝向，再在已知空闲区域点选或拖动目标；位置不符先用「初始位姿」校准。空格键切换软件急停。必须另看急停后是否实际停稳。

`8080` 提供控制命令，默认监听所有网络接口，**没有旧网关的 SSH 会话认证**。仅在受信、隔离网络中使用，不能暴露到公网。`ROS_LOCALHOST_ONLY=1` 只隔离 ROS 通信。

## 让相机参与定位

Astra Pro 已有彩色和深度两路，原系统用它们做行人检测、避障和补图。要让相机也参与估计车身运动，先[装好 RTAB-Map 依赖](docs/DEVELOPER_WORKFLOW.md#visual-slam)，用下面这条命令**替换**上面的启动命令：

```bash
WHEELTEC_VISUAL_SLAM=true bash sim/run_sim_ui.sh tier1_thin_legs false
```

- **VO 与松耦合 VIO**：RGB-D 视觉里程计输出 `/vision/vo`。原有 EKF 融合视觉速度、轮速和 IMU，导航仍读 `/odom_combined`。
- **视觉回环与 RGB-D SLAM**：RTAB-Map 结合彩色、深度与静态激光建图。回环修正独立的 `/vision/map`，不改写导航 TF。网页保存、重载的仍是融合导航图及其激光位姿图。

旧入口默认关闭视觉。实车还要核验[彩色与深度标定、光学外参和帧间时差](docs/slip.md#vision)，不能直接套用仿真配准。

## 地图看起来有路，为什么不走？

在建图界面打开「净空」。**红色**表示离已知障碍太近，**黄色**表示可以通行但不宜停下来观察。图例随探索器最近一次选点变化：默认通行 / 停靠为 **22 / 32 cm**，窄门 16 / 32 cm，脱困时 13 / 20 cm。绕行和过街中转点另需 36 cm 转身空间。开关只控制显示。它画的是探索器的距离筛选，未着色不保证 Nav2 能通过。

![仿真存图：蓝点净空 30 厘米，可通行但不宜停靠观察](docs/figures/clearance.png)

上图蓝点距最近占用格中心 **30 cm**。它通过 22 cm 通行筛选，但离 32 cm 观察点要求还差 2 cm。不必为了在这里选点而缩小整张图的安全边界。

- **有前沿却没有目标**：检查是否隔墙、视线被挡，或附近的观察点刚失败。看「实时决策与状况监看」里的等待原因；`no viewpoint` 不代表已扫完。
- **有目标却不前进**：区分行人让行、定位滞后、路径跟踪或原地转向的碰撞预测。不要只凭「导航快速中止」缩小安全距离。建图时保留局部低箱观测，脱困不再凭后向雷达直接倒车。
- **地图出现黑点或转弯重影**：[清理对照](docs/mapping_trials.md)说明直接升阈值为什么会漏掉细腿。如果整面墙错开，先看[误回环的轨迹对照](docs/figures/loop-window.png)。用[激光、深度和里程计的同窗比较](docs/slip.md)检查时间偏差与滑移。
- **复盘失败**：Web 桥自动保存失败前最多 60 秒的 `flight_*.jsonl`。按[失败纠正指南](docs/failure_learning.md)给高层动作标注，合并多轮记录并留出整个场景比较；预测只用于离线评估。

## 怎么判断一次建图够不够用

在[开启视觉融合的四档仿真](docs/mapping_trials.md#m4-run)中，建图到时保存，导航图命中全部 49 根细腿和 15 个低箱。冷启动重载同一套地图后，**五点全部到达**，最大世界位置误差 **7.05 cm**。第六段运动急停，**0.350 仿真秒**内取消并停稳。两阶段共 21,975 个几何采样，足迹重叠为零。

本轮检测到一次视觉回环。视觉状态消息中仍有约四分之一报告跟踪丢失，不能只靠相机导航。

![视觉融合四档仿真：同图导航路线、每个目标的位置误差和急停记录](docs/figures/m4-visual.png)

## 从旧分支迁移

新工作用 `main`。有未提交修改或未推送提交时，另行克隆，不要重置旧目录。不要将线上代码直接覆盖到正在运行的旧版服务。

```bash
git clone --branch main https://github.com/KANYE-Shen/WHEELTEC.git WHEELTEC-main
```

| 需要查看的版本 | 只读入口 |
| --- | --- |
| 6.2Sol、原 Windows 8766 网关、回放与历史验收 | [archive/legacy-6.2sol](https://github.com/KANYE-Shen/WHEELTEC/tree/archive/legacy-6.2sol) |
| 厂家 RRT、网页 `/simulation`，旧架构上的 [PR #1](https://github.com/KANYE-Shen/WHEELTEC/pull/1) | [archive/vendor-web-pr1](https://github.com/KANYE-Shen/WHEELTEC/tree/archive/vendor-web-pr1) |
| 本次整理前的 v2 | [archive/v2-clean](https://github.com/KANYE-Shen/WHEELTEC/tree/archive/v2-clean) |

硬件资产见[采集快照](docs/robot_inventory.md)。[M1–M5 工单](docs/work_orders/)记录设计来源，当前行为看架构、测试和复盘。
