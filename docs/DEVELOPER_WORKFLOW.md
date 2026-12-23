# WHEELTEC v2 团队协作与实车运维标准工作流（零 Agent 依赖）

本文档面向实验室全体成员，定义**不依赖任何 AI Agent** 的日常实车使用、首次部署、多人协同开发与故障排查闭环。

---

## 1. 首次实车部署（仅需做一次，约 3–5 分钟）

> **前提**：电脑与小车在同一局域网或已连接小车 Wi-Fi 热点（默认 IP `192.168.0.100`，账号 `wheeltec`）。`web/frontend/dist/` 已随 Git 仓库预构建提交，**车端无需安装 Node.js / npm**。

### Step 1：将代码上车（二选一）
- **方式 A（推荐，车端可连外网/代理时直接 Git 拉取，后续更新只需 `git pull`）**：
  ```bash
  ssh wheeltec@192.168.0.100
  git clone -b refactor/v2-clean https://github.com/KANYE-Shen/WHEELTEC.git ~/WHEELTEC
  ```
- **方式 B（纯内网热点离线直传，在电脑 PowerShell 执行 — 自动打包 210 KB 有效代码并绕开 Windows `scp.exe` 中文路径与 `node_modules` 软链报错）**：
  ```powershell
  powershell -ExecutionPolicy Bypass -File "D:\虚拟c盘\WHEELTEC\robot\sync_to_robot.ps1"
  ```

### Step 2：车端只读硬件体检（确认无旧进程占串口）
```bash
ssh wheeltec@192.168.0.100
cd ~/WHEELTEC
bash robot/deploy_rdk.sh --check-only
```
确认输出中：
- `/dev/wheeltec_controller`、`/dev/wheeltec_lidar`、`/dev/astra_pro`、`/dev/astrauvc` 均为 `[OK]`；
- 无旧的 `turn_on_wheeltec` / `lslidar` / `astra_camera` 残留进程占用串口（若有旧进程，先 `pkill -f turn_on_wheeltec` 或停掉旧自启服务）。
- *(可选安全加固)* 若原厂 `~/wheeltec_ros2/src/turn_on_wheeltec_robot` 尚未打 0.3s 串口超时刹停补丁，可执行一次：
  ```bash
  cd ~/wheeltec_ros2/src/turn_on_wheeltec_robot && git apply ~/WHEELTEC/robot/driver/command-expiry.patch
  cd ~/wheeltec_ros2 && colcon build --packages-select turn_on_wheeltec_robot
  ```

### Step 3：一键编译安装 + 开启开机自启（自动识别离线热点 / 联网模式）
```bash
cd ~/WHEELTEC
# 方式 1（无需 sudo 密码，推荐）：注册用户级开机自启（crontab @reboot + XFCE 桌面自启）并立即后台启动
bash robot/deploy_rdk.sh --install-user-autostart
# 方式 2（有 sudo 密码可选）：注册系统级 systemd 服务 wheeltec-web.service
bash robot/deploy_rdk.sh --install-service
```
- **联网模式**：自动安装 `ros-humble-twist-mux` 与 `ros-humble-spatio-temporal-voxel-layer` 及 Python 依赖、编译 `src/` 并启动服务。
- **纯离线热点模式（小车未连外网）**：自动跳过 `apt-get`（不会卡 DNS 或被系统后台 `apt-daily` 锁死），自动启用内置 `nav2_costmap_2d::ObstacleLayer` 持久化层与 `robot/scripts/twist_mux_fallback.py`，离线编译 `~/wheeltec_v2_ws` 并启动 Web 控制台。
- **注意浏览器地址区分**：连接实车热点控制真机请访问 **`http://192.168.0.100:8080`**；在自己电脑跑 WSL2 本地仿真时才访问 `http://localhost:8080`。

---

## 2. 日常实车使用（开机 → 连热点 → 网页操作，零命令行）

1. **上电即用**：打开小车电源，等待约 15–20 秒系统启动，`wheeltec-web.service` 自动拉起 Web 控制台与 Stage 1 待命栈。
2. **连接打开网页**：手机、平板或电脑连接小车热点，浏览器访问 **`http://192.168.0.100:8080`**。
3. **30 秒上路前快检**：
   - 点右下角 **`Camera`** 确认 Astra Pro 画面正常（不用时关掉可省电省带宽）；
   - 在 **Manual drive** 切 **`Slow (0.25)`** 轻按 `W / A / D` 确认底盘响应正常，再切回 **`Fast (0.45)`**；按 **`Space`** 测试急停锁死与解除。
4. **Stage 1 未知环境全自动建图**：
   - 点击绿色 **`Start auto-map`**，小车自动完成前沿探索 + Astra 深度相机补扫细椅子腿与 `<15 cm` 地面器材 + BPU 动态剔除走动行人；
   - 进度达标后自动保存至 `/home/wheeltec/maps/lab_map`（也可随时点 `Stop` + 保存按钮手动存图）。
5. **Stage 2 已有地图点选导航**：
   - 在右侧 **Navigate** 地图列表中点击对应地图旁的 **`Navigate`** 按钮，后台自动热切换为定位导航栈；
   - 若小车当前摆放位置偏离起点，点地图上方 **`Initial pose`** 在地图上拖拽对齐一次位姿；
   - 切回 **`Navigate`**，在地图任意可达位置**单击或拖拽方向箭头**，小车即以 `0.45 m/s` 自主规划并实时避让行人与新增低矮障碍物。

### 8080 控制台：出发前自检，卡在拐角时看哪里？

- **顶栏「整备自检」**：出发前先看异常项。需要重启时，停车后点「一键自愈重整」，待自检通过再出发。网页通过时钟偏移自动对齐时间，不改车端系统时钟。建图中不要执行 `date -s`，以免时间跳变导致 TF 查询失败。
- **底部「实时决策与状况监看终端」**：查看 `/explore/events` 的中文记录。Stage 1 连续 8 秒无进展会取消当前动作；若几乎没挪动或连续两次规划被拒，按以下顺序尝试脱困：
  - **L1**：清理全局和局部代价地图，放宽选点条件后重试。
  - **L2**：检查后方雷达，净空足够时低速后退 0.22 m；否则朝开阔方向转向或短移。
  - **L3**：首次屏蔽受阻目标 90 秒，尝试转向净空最大的方向，再选新目标。

---

## 3. 团队多人协同开发与调试标准闭环

所有成员遵循 **“本机仿真改代码 → 跑通自动门禁 → Git 提交 → 车端一键拉取重启”** 四步标准流程：

### 第一步：本地流畅仿真开发（WSL2 + RTX 独显 3D 加速）
- **带 3D 画面交互联调**（Gazebo Server 跑 16 线程 AVX2，3D 窗口独立跑 Windows NVIDIA D3D12 独显 60 FPS）：
  ```powershell
  wsl.exe -d WHEELTEC-Ubuntu-22.04 -u wheeltec -- bash -lc "bash '/mnt/d/虚拟c盘/WHEELTEC/sim/run_sim_ui.sh' tier4_extreme_lab true"
  ```
- **极速纯网页 2D 联调**（不弹 Gazebo 3D 窗口，CPU 占用最低，直接看 `http://localhost:8080`）：
  ```powershell
  wsl.exe -d WHEELTEC-Ubuntu-22.04 -u wheeltec -- bash -lc "bash '/mnt/d/虚拟c盘/WHEELTEC/sim/run_sim_ui.sh' tier4_extreme_lab false"
  ```

### 第二步：代码修改后的编译与回归门禁（提交 PR 前必跑）
- **修改了 C++ / Python ROS 节点 (`src/`)**：
  ```bash
  cd /home/wheeltec/wheeltec_sim_ws
  colcon build --base-paths /mnt/d/虚拟c盘/WHEELTEC/src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 colcon test --base-paths /mnt/d/虚拟c盘/WHEELTEC/src --packages-select wheeltec_fusion wheeltec_explore wheeltec_slam
  colcon test-result --verbose
  ```
- **修改了 Web 后端或实车配置 (`web/backend/`, `robot/`)**：
  ```bash
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest web/backend/test_backend.py robot/tests/test_robot_configs.py -v
  ```
- **修改了前端界面 (`web/frontend/src/`)**：
  在 Windows 下运行 `cd web/frontend && npm run build`，并将更新后的 `web/frontend/dist/` 一并 `git add` 提交（保证车端无需装 Node）。

### 第三步：实车同步更新与现场调试常用命令
代码合入 Git（或 `scp` 同步）后，SSH 到小车只需 3 条标准 Linux 命令：

| 调试场景 | 车端标准命令 |
| --- | --- |
| **拉取最新代码并增量重编重启** | `cd ~/WHEELTEC && git pull && cd ~/wheeltec_v2_ws && colcon build --base-paths ~/WHEELTEC/src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release && sudo systemctl restart wheeltec-web` |
| **仅改了 YAML 参数 / Python / 前端** | `cd ~/WHEELTEC && git pull && sudo systemctl restart wheeltec-web`（无需重编，3 秒生效） |
| **实时查看车端运行日志排查问题** | `journalctl -u wheeltec-web -f` |
| **临时停掉后台服务改用前台终端单步调参** | `sudo systemctl stop wheeltec-web` → 前台直接跑 `bash ~/WHEELTEC/robot/run_robot_ui.sh`（调完再 `sudo systemctl start wheeltec-web`） |
| **导出最近 60 秒黑匣子飞行记录** | 直接在网页右下角点 **`Save flight snapshot`**，在车端 `~/maps/flight_*.jsonl` 查看位姿、导航状态与急停事件序列 |

---

## 4. 关键模块速查地图（新人 5 分钟上手改代码）

- **调速度 / 膨胀半径 / 局部避障手感**：`robot/config/nav2_rdk.yaml`（基础）、`robot/config/explore_rdk.yaml`（建图期）、`robot/config/nav2_localize_rdk.yaml`（导航期）。
- **调急停框 / 减速框物理尺寸**：`robot/config/collision_monitor_rdk.yaml`（`StopZone` / `SlowdownZone`）。
- **改 Astra 深度地面滤波 / 椅子腿提取 / 静态地图融合**：`src/wheeltec_fusion/src/{dynamic_mask,astra_filter,map_fuser}.cpp`。
- **改自主探索前沿评分 / 凝视动作策略**：`src/wheeltec_explore/wheeltec_explore/{esdf_planner,explorer_node}.py`。
- **改 BPU 行人检测框置信度与深度取样**：`robot/scripts/bpu_person_bridge.py`（`min_score`、`pad_px`）。
- **改网页功能与快捷键**：后端 `web/backend/bridge.py`，前端 `web/frontend/src/{App,MapCanvas}.jsx`。
