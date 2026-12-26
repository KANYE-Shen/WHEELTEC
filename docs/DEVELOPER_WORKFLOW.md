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

### Step 3：一键编译安装并开启自启（以下两种方式只选一种）
```bash
cd ~/WHEELTEC
# 方式 1（默认推荐）：启用并启动 systemd 用户服务，XFCE 登录时也会启动同一个服务
bash robot/deploy_rdk.sh --install-user-autostart
# 方式 2（有 sudo 密码可选）：注册系统级 systemd 服务 wheeltec-web.service
bash robot/deploy_rdk.sh --install-service
```
- **联网模式**：安装系统依赖需要 sudo。脚本自动安装 `ros-humble-twist-mux` 与 `ros-humble-spatio-temporal-voxel-layer` 及 Python 依赖、编译 `src/` 并启动服务。
- **纯离线热点模式（小车未连外网）**：自动跳过 `apt-get`（不会卡 DNS 或被系统后台 `apt-daily` 锁死），自动启用内置 `nav2_costmap_2d::ObstacleLayer` 持久化层与 `robot/scripts/twist_mux_fallback.py`，离线编译 `~/wheeltec_v2_ws` 并启动 Web 控制台。
- **注意浏览器地址区分**：连接实车热点控制真机请访问 **`http://192.168.0.100:8080`**；在自己电脑跑 WSL2 本地仿真时才访问 `http://localhost:8080`。

---

## 2. 日常实车使用（开机 → 连热点 → 网页操作，零命令行）

1. **上电即用**：打开小车电源，等待约 15–20 秒系统启动，`wheeltec-web.service` 自动拉起 Web 控制台与 Stage 1 待命栈。
2. **连接打开网页**：手机、平板或电脑连接小车热点，浏览器访问 **`http://192.168.0.100:8080`**。
3. **出发前快检**：
   - 确认顶栏「整备就绪」。若显示「需关注」，点开查看异常项，处理后再出发。
   - 点「开启相机画面」确认 Astra Pro 画面正常，不用时点「关闭相机画面」。
   - 在「手动遥控」点挡位按钮，在「低速挡 (0.25)」与「高速挡 (0.45)」之间切换。先选低速挡，确认周围空旷后轻按 `W / A / D` 试车。按空格键急停，确认安全后再按一次解除。
4. **Stage 1：在新环境建图**。把小车放到平地。若画面还留着搬动前的旧图，先点「清空重绘」，以当前位置为新原点。点「开始全自动建图」，探索完成后自动保存到 `~/maps/`。想提前存图，先点「停止」，再点「保存」。
5. **Stage 2：用已有地图导航**。在「定点导航与地图库」找到地图，点「载入并导航」。若地图上的车位或朝向不对，点地图上方的「初始位姿」，从小车实际位置朝车头方向拖出箭头，校准初始位姿。切回「点选导航」，单击可达位置设定目标，或拖出箭头指定到达时的朝向。

### 2.1 连上热点后访问 http://192.168.0.100:8080 显示「拒绝连接」怎么办？（零 Agent 30 秒排查与自救）

1. **刚开机未满 20 秒？** 上电后，Linux 桌面和 `wheeltec-web` 用户服务通常需要 15–20 秒才能让 8080 端口开始监听。再等 10 秒，刷新网页。
2. **确认电脑 Wi-Fi 和小车在同一网段。** 在电脑 PowerShell 运行 `ipconfig`，查看 Wi-Fi 的 IPv4 地址是否为 `192.168.0.x`，再运行 `ping 192.168.0.100`。若超时，确认连的是小车热点，并检查全局 TUN/VPN 是否接管了局域网路由。
3. **能 ping 通但网页仍拒绝连接？** 确认小车已停车，在电脑 PowerShell 执行以下命令，重启并查看车端用户服务（无需 sudo 密码）：

   ```powershell
   ssh wheeltec@192.168.0.100 'export XDG_RUNTIME_DIR=/run/user/$(id -u); systemctl --user restart wheeltec-web.service && systemctl --user status wheeltec-web.service --no-pager'
   ```

   看到 `active (running)` 后等几秒再刷新。若提示找不到 `wheeltec-web.service`，旧版用户自启需先同步新版脚本，按第 1 节 Step 3 的方式 1 安装一次；若已装系统级服务，按第 3 节的系统级命令重启。若服务反复重启或网页仍打不开，查看最近 40 行用户服务日志：

   ```powershell
   ssh wheeltec@192.168.0.100 "tail -n 40 ~/maps/web_ui.log"
   ```

### 2.2 网页能打开，出发前自检或卡在拐角时看哪里？

- **顶栏「整备就绪」或「需关注」**：点开查看「整备自检」。需要重启时，停车后点「一键自愈重整（不移动底盘）」，待自检通过再出发。网页通过时钟偏移自动对齐时间，不改车端系统时钟。建图中不要执行 `date -s`，以免时间跳变导致 TF 查询失败。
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
先停车，再通过 SSH 登录小车。按第 1 节选用的安装方式重启，**只操作已安装的那一套服务**。更新命令成功后再执行对应的重启命令。

| 调试场景 | 车端标准命令 |
| --- | --- |
| **更新代码并增量重编** | `cd ~/WHEELTEC && git pull && cd ~/wheeltec_v2_ws && colcon build --base-paths ~/WHEELTEC/src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release` |
| **仅更新 YAML 参数 / Python / 前端** | `cd ~/WHEELTEC && git pull`（已用 `scp` 同步则跳过） |
| **重启用户级服务（默认，无需 sudo）** | `systemctl --user restart wheeltec-web` |
| **重启系统级服务（仅限 --install-service）** | `sudo systemctl restart wheeltec-web` |
| **实时查看运行日志** | 用户级：`tail -f ~/maps/web_ui.log`；系统级：`journalctl -u wheeltec-web -f` |
| **临时改用前台调参** | 用户级先执行 `systemctl --user stop wheeltec-web`，系统级则执行 `sudo systemctl stop wheeltec-web`。再运行 `bash ~/WHEELTEC/robot/run_robot_ui.sh`，调完按 `Ctrl+C`，按上表重启对应服务。 |
| **导出最近 60 秒黑匣子飞行记录** | 在网页右下角点「导出飞行记录快照」，在车端 `~/maps/flight_*.jsonl` 查看位姿、导航状态与急停事件序列。 |

---

## 4. 关键模块速查地图（新人 5 分钟上手改代码）

- **调速度 / 膨胀半径 / 局部避障手感**：`robot/config/nav2_rdk.yaml`（基础）、`robot/config/explore_rdk.yaml`（建图期）、`robot/config/nav2_localize_rdk.yaml`（导航期）。
- **调急停框 / 减速框物理尺寸**：`robot/config/collision_monitor_rdk.yaml`（`StopZone` / `SlowdownZone`）。
- **改 Astra 深度地面滤波 / 椅子腿提取 / 静态地图融合**：`src/wheeltec_fusion/src/{dynamic_mask,astra_filter,map_fuser}.cpp`。
- **改自主探索前沿评分 / 凝视动作策略**：`src/wheeltec_explore/wheeltec_explore/{esdf_planner,explorer_node}.py`。
- **改 BPU 行人检测框置信度与深度取样**：`robot/scripts/bpu_person_bridge.py`（`min_score`、`pad_px`）。
- **改网页功能与快捷键**：后端 `web/backend/bridge.py`，前端 `web/frontend/src/{App,MapCanvas}.jsx`。
