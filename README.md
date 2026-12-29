# WHEELTEC v2 · 建图与点选导航

[![离线回归](https://github.com/KANYE-Shen/WHEELTEC/actions/workflows/regression.yml/badge.svg)](https://github.com/KANYE-Shen/WHEELTEC/actions/workflows/regression.yml)　[架构](ARCHITECTURE.md) · [开发与运维](docs/DEVELOPER_WORKFLOW.md) · [历史复盘与恢复](docs/HISTORY.md) · [工程规则](AGENTS.md)

`main` 是 ROS 2 Humble **开发主线**，面向 WHEELTEC `mini_4wd`、RDK X5、N10Plus 雷达和 Astra Pro。先用 Gazebo Fortress 验证建图，再冷启动加载同一张图，最后检查网页点选导航和停车。控制台用 `8080`，不依赖在线 Agent。

> **有四档同图全程通过的记录，仍不放行实车运动。** 其他轮次仍会因低箱阻挡或行人折返而失败。`COMPLETED` 可能只表示到时保存；GitHub CI 不运行 Gazebo，也不检验实车制动。[仿真结果与失败对照](docs/mapping_trials.md#open-routes) · [历史复盘](docs/HISTORY.md#trials)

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

## 自动建图先去哪儿？

**先从已知空地看进大片未知区，再补细节。** 白色是已知空地，灰色是未知区，黑色是已知障碍。小车不需要把每块白地都走一遍，也不会把灰色当成可通行的捷径。

- 启动环视后，第一段仍从深度相机看清的地面斜向出发。之后对比安全观察点朝向前沿的视野，按能新看到多少平方米选方向。长而窄的缝不再因为边界长就占先。
- 收益接近时先扫行人通道这一侧，对面明显更大时才值得过街。近处有人先停车。首选路线受阻时，先找同侧另一个能安全接近的大开口，再考虑复查、补扫或等待。到达观察点后仍会用深度相机确认细腿、低箱。
- 「当前判断」里的**预计可新扫**是从最终观察点估算的未知面积，不保证实际增量。右侧的**深度相机盲区补扫率**只描述相机对已知区域的覆盖。[看四档对照与失败记录](docs/mapping_trials.md#open-routes)

## 地图看起来有路，为什么不走？

**绿线只表示规划器找到了路径。** 跟踪器还得知道车在这条路径上的实时位置。12 月 28 日的实车日志里，57 个目标有 51 个失败：49 个最后因取不到对应时刻的定位变换（TF）中止跟踪，另 2 个是规划或跟踪请求应答超时。远处目标已经被选中过，改前沿权重不能修好这一步。

建图时让激光匹配和栅格重绘分开执行；RDK 在轮速和陀螺仪确认静止后，抑制停车偏航漂移。控制台区分 TF 中止、预测碰撞和请求应答超时。[查看实车记录、回放对照与局限](docs/mapping_trials.md#tf-freshness)

![隔离回放：大图制图不再阻塞定位，停车偏航从 6.60° 降至 0.75°](docs/figures/tf-freshness.png)

在建图界面打开「净空」。**红色**表示离已知障碍太近，**黄色**表示可以通行但不宜停下来观察。图例随探索器最近一次选点变化：默认通行 / 停靠为 **22 / 32 cm**，窄门 16 / 32 cm，脱困时 13 / 20 cm。绕行和过街中转点另需 36 cm 转身空间。开关只控制显示。它画的是探索器的距离筛选，未着色不保证 Nav2 能通过。

![仿真存图：蓝点净空 30 厘米，可通行但不宜停靠观察](docs/figures/clearance.png)

上图蓝点距最近占用格中心 **30 cm**。它通过 22 cm 通行筛选，但离 32 cm 观察点要求还差 2 cm。不必为了在这里选点而缩小整张图的安全边界。

- **有前沿却没有目标**：检查是否隔墙、视线被挡，或附近的观察点刚失败。看「实时决策与状况监看」里的等待原因；`no viewpoint` 不代表已扫完。
- **有绿线却不前进**：绿线是当前目标的全局路径。先看「速度指令」：线速为零、角速度非零时可能在对齐；两项为零表示最近指令为零或接近零；「—」表示没有新指令。取消、到达或让行后旧路线不再显示。
- **跟踪中止**：若提示 TF 不可用，检查扫描原始时间和定位变换的最新时间，不只看频率。若提示预测碰撞，看车体转弯时会扫过的低箱、细腿和[迎面过街的行人](docs/mapping_trials.md#crossing)。建图脱困保留局部障碍，不凭后向雷达直接倒车。
- **地图出现黑点或转弯重影**：[清理对照](docs/mapping_trials.md)说明直接升阈值为什么会漏掉细腿。如果整面墙错开，先看[误回环的轨迹对照](docs/figures/loop-window.png)。用[激光、深度和里程计的同窗比较](docs/slip.md)检查时间偏差与滑移。
- **复盘失败**：Web 桥自动保存失败前最多 60 秒的 `flight_*.jsonl`。按[失败纠正指南](docs/failure_learning.md)给高层动作标注，合并多轮记录并留出整个场景比较；预测只用于离线评估。

## 怎么判断一次建图够不够用

先看同样时间里还有多少未知区，再看墙和小障碍是否画对，最后用原图验证导航。仅看深度相机补扫率，容易把局部反复观察当成整张图的进展。

[本次四档整轮验收](docs/mapping_trials.md#open-routes)（`tf_views4`）：固定 8 × 8 m 区域 114.98 s 达到 95%，250 s 时已知 **99.08%**，剩余 0.5875 m² 未知。墙距 P95 为 4.14 cm，细腿 49/49，低箱 15/15。重载原图后 **5/5 到点**，最大地图 TF / 世界误差 5.72 / 8.78 cm。第六段急停 0.284 仿真秒后取消并停稳，两阶段 22,287 个足迹样本零重叠。

![相同四档场景：首选路线受阻时保留同侧备选，实际轨迹与已知面积随时间变化](docs/figures/frontier-options.png)

<details>
<summary>上一版：先按未知面积选点的对照</summary>

[上一版面积优先对照](docs/mapping_trials.md#area-first)（`areaBase4` → `areaAlign4`）：固定 8 × 8 m 区域达到 95% 已知所需时间从 **125.06 s 降到 81.83 s**。250 s 时，前者还剩 1.595 m² 未知，后者在该区域已无未知格，墙距误差 P95 为 2.25 cm，识别 49/49 根细腿、15/15 个低箱。

[旧版与面积优先的实际轨迹和未知面积](docs/figures/frontier-area.png)

同一轮冷启动重载，**五点全到**，最大地图 TF / 仿真世界误差为 6.25 / 5.20 cm；第六段急停后 0.278 仿真秒内取消并停稳。两阶段共 22,003 次足迹采样，重叠为零。[查看逐点误差和轨迹](docs/figures/m4-area.png)

`areaAlign4` 使用深度补图，未开启额外的视觉里程计和 RTAB-Map。[此前开启视觉的独立验收](docs/mapping_trials.md#m4-run)另有记录。

</details>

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
