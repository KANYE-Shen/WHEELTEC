# WHEELTEC v2 · 建图与点选导航

[![离线回归](https://github.com/KANYE-Shen/WHEELTEC/actions/workflows/regression.yml/badge.svg)](https://github.com/KANYE-Shen/WHEELTEC/actions/workflows/regression.yml)　[架构](ARCHITECTURE.md) · [开发与运维](docs/DEVELOPER_WORKFLOW.md) · [历史复盘与恢复](docs/HISTORY.md) · [工程规则](AGENTS.md)

`main` 是 ROS 2 Humble **开发主线**，面向 WHEELTEC `mini_4wd`、RDK X5、N10Plus 雷达和 Astra Pro。先用 Gazebo Fortress 验证建图，再冷启动加载同一张图，最后检查网页点选导航和停车。控制台用 `8080`，不依赖在线 Agent。

> **当前不放行实车运动。** Tier 4 复测出现低箱足迹重叠、墙面误差超限或漏检。`COMPLETED` 可能仅表示时间已到并完成了保存；离线 CI 也不覆盖 Gazebo 闭环或实车制动。[查看分项结果和未通过条件](docs/HISTORY.md#trials)。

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
