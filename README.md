# WHEELTEC v2 — RDK X5 全自动多模态建图与点选导航系统

面向 **WHEELTEC `mini_4wd` + D-Robotics RDK X5 + `ls_N10Plus` 2D 雷达 + Orbbec Astra Pro 深度相机** 的极简高效 ROS 2 Humble 架构，专为**杂乱、含细椅子腿、地面散落实验器材且有人持续走动**的极端实验室场景设计。

> 历史 6.2Sol 完整版本已封存于 Git Tag `archive/legacy-6.2sol`。当前分支 `refactor/v2-clean` 为全面瘦身重构版。

## 核心特性

- **Stage 1 从头全自动建图与优化**：ESDF 向量化极速前沿探索（<15 ms）+ Astra Pro 黄金视距凝视主动观测 + 静/动分离双层融合（RDK X5 10 TOPS BPU 实时剔除走动行人鬼影，保留细椅子腿与低矮地面实验器材且防雷达射线擦除）。
- **Stage 2 一键切换定位与网页点选导航**：在网页端一键从建图切换到定位模式，加载融合 2D 地图与 `.posegraph`，浏览器单击/拖拽地图即下发 Nav2 导航目标（默认巡航 `0.45 m/s`，转向 `1.20 rad/s`）。
- **>300% 系统性能提升**：Composable C++ 零拷贝容器 + `twist_mux` & `collision_monitor` 极简安全链 + Astra 2D 深度图空间滤波 + 单 WebSocket 二进制 PNG 差分地图（带宽节省 >95%）。
- **完全脱离 Agent 运行**：实车开机自启 `wheeltec-web.service`，手机或电脑连上小车热点后，直接浏览器打开 `http://<小车IP>:8080` 即可完成全自动建图、保存地图、切换定位、点选导航、WASD 遥控、相机监看和急停。

---

## 快速上手 1：本地仿真 3D 界面 + 网页控制台（WSL2）

在 Windows PowerShell 中启动 WSL2 仿真（默认打开 Gazebo Fortress 3D 窗口 + 网页控制台）：

```powershell
wsl.exe -d WHEELTEC-Ubuntu-22.04 -u wheeltec -- bash -lc "bash '/mnt/d/虚拟c盘/WHEELTEC/sim/run_sim_ui.sh' tier4_extreme_lab true"
```

- **场景档位**（第 1 参数）：`tier1_thin_legs` / `tier2_floor_clutter` / `tier3_dynamic_humans` / `tier4_extreme_lab`（最复杂极端实验室）
- **3D 窗口开关**（第 2 参数）：`true`（弹出 Gazebo 3D 图形界面）或 `false`（无头模式）
- 启动后在 Windows 浏览器打开 **`http://localhost:8080`**：
  1. **Stage 1 自动建图**：点击右侧 **Start auto-map**，小车自动在复杂实验室探索建图并自动保存 `lab_map`（也可随时点保存图标手动保存）。
  2. **Stage 2 点选导航**：在右侧 **Navigate** 地图列表中点击 `lab_map` 旁的 **Navigate** 按钮自动切换到定位模式，用鼠标在地图上点击/拖拽设定目标位置和朝向即可导航；按 **Space** 随时急停。

---

## 快速上手 2：实车一次部署 + 连热点脱离 Agent 使用（RDK X5）

1. **在电脑端将仓库（含已构建的 `web/frontend/dist/`）同步到小车**：
   ```powershell
   # 若修改过前端，先在 Windows 执行一次构建
   cd D:\虚拟c盘\WHEELTEC\web\frontend; npm run build
   # 同步到小车（以 192.168.0.100 为例）
   scp -r D:\虚拟c盘\WHEELTEC wheeltec@192.168.0.100:~/WHEELTEC
   ```
2. **SSH 登录小车执行一次安装与开机自启配置**（先 `--check-only` 可做只读硬件体检）：
   ```bash
   cd ~/WHEELTEC
   bash robot/deploy_rdk.sh --check-only      # 只读检查底盘/雷达/Astra 设备与 USB 带宽
   bash robot/deploy_rdk.sh --install-service # 安装依赖、编译 C++ 包并开启开机自启
   ```
3. **日常零 Agent 使用（无需 SSH、无需打开电脑端 Agent）**：
   - 小车上电启动 → 手机或电脑连接小车热点 → 浏览器访问 **`http://192.168.0.100:8080`**（或小车热点网关 IP `:8080`）。
   - 页面默认进入 **Stage 1 建图模式**：点 **Start auto-map** 自动扫描房间，或用 **WASD（Fast 0.45 / Slow 0.25 挡）** 手动开着建图，完成后点保存。
   - 建图后点地图列表旁的 **Navigate** 一键切换 **Stage 2 导航模式**，点击地图即可让实车避障导航到目标点；点击 **Camera** 可按需打开 Astra 彩色画中画，按 **Space** 一键急停。

---

## 文档索引

- **团队日常开发、首次上车与无 Agent 运维手册**：[docs/DEVELOPER_WORKFLOW.md](docs/DEVELOPER_WORKFLOW.md)
- 架构与 ROS 2 契约：[ARCHITECTURE.md](ARCHITECTURE.md)
- 实车 SSH 摸底硬件与资产档案：[docs/robot_inventory.md](docs/robot_inventory.md)
- Agent 工程守则：[AGENTS.md](AGENTS.md)
- 施工任务单：[docs/work_orders/](docs/work_orders/)
