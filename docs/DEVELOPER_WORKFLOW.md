# 开发、仿真与 8080 自救

建图与导航从 [main](../README.md) 开始。**可以做离线回归和隔离仿真。[四档同图建图、五点、急停与清场已有整轮通过记录](mapping_trials.md#m4-run)，仍有失败反例，实车运动未放行。** 下面的 OS 安装和车端操作只给具备相应权限的维护者。使用网页和运行检查都不需要 Agent。

<a id="setup"></a>
## 1. 在空环境确认拿对了代码

有本地实验、未推送提交或仍在服务的目录，保留原样，另起目录。原版 8766 控制台不支持直接覆盖升级。用新的 Ubuntu 22.04 / WSL2 终端，不加载另一份 WHEELTEC 的 `install/setup.bash`。

```bash
git clone --branch main https://github.com/KANYE-Shen/WHEELTEC.git WHEELTEC-main
cd WHEELTEC-main
git status -sb
git log -1 --oneline
```

已安装 ROS 2 Humble 并配置其 apt 源后，按需补齐以下依赖。前端另需 Node.js 24 和 npm。CI 的基准环境为 [Humble ros-base + Jammy](../.github/workflows/regression.yml)。

```bash
sudo apt-get update
sudo apt-get install -y build-essential git python3-colcon-common-extensions python3-venv \
  libopencv-dev nlohmann-json3-dev python3-opencv python3-scipy python3-pytest \
  ros-humble-ament-cmake-gtest ros-humble-nav2-msgs ros-humble-robot-localization \
  ros-humble-slam-toolbox ros-humble-tf2-geometry-msgs ros-humble-twist-mux
python3 -m venv --system-site-packages ../wheeltec-tests
source ../wheeltec-tests/bin/activate
python -m pip install -r web/backend/requirements-test.txt
bash tools/check.sh
(cd web/frontend && npm ci && npm test && npm run build)
git status --short -- web/frontend/dist
```

- [检查脚本](../tools/check.sh)在新临时工作区按名字查找 `wheeltec_slam`、`wheeltec_fusion`、`wheeltec_explore`，构建、运行测试、逐包检查非空结果，再跑机器人配置、Web 后端和仿真指标。失败保留路径；修正后从仓库根目录重跑。不要拿另一个目录的 `test-result` 补证据。
- 保留系统 ROS Python 包，Web 测试依赖装在单独环境。脚本禁用 pytest 插件自动发现，避免桌面环境的 anyio、launch_testing 或 timeout 插件抢先崩溃。不要全局升级系统 pytest 或跨 NumPy ABI 混装。
- [离线回归](https://github.com/KANYE-Shen/WHEELTEC/actions/workflows/regression.yml)在 PR 和推送 `main` 时运行，不连硬件、不启动仿真。前端改动要提交源文件、必要的锁文件和重建后的 `dist`；若新资产未跟踪或旧文件残留，CI 应失败。
- 涉及算法、运行状态或安全边界，先留下失败用例和原门槛。静态检查不代替接下来的仿真，仿真也不代替现场验收。

<a id="simulation"></a>
## 2. 同一份源码跑 Gazebo Fortress

使用安装了 Fortress 的 Humble 主机。先执行 `source /opt/ros/humble/setup.bash`，再用 `ros2 pkg xml rclcpp_components | grep '<version>'` 确认仿真环境为 **16.0.22 或更新的 Humble 修订版**（本轮 16.0.23）。16.0.21 有[已知 isolated 退出死锁](https://github.com/ros2/rclcpp/pull/3282)。经授权可在仿真机更新 `ros-humble-rclcpp-components`。仅升级还可能在析构时卸载行为插件过早；[仿真 launch](../sim/launch/sim_stack.launch.py) 只让 Nav2 容器保持三个系统插件加载至退出。不要给整个终端设置 LD_PRELOAD。

按需安装 `ros-humble-ros-gz`、`ros-humble-navigation2`、`ros-humble-nav2-bringup`、`ros-humble-nav2-collision-monitor`、`ros-humble-spatio-temporal-voxel-layer`。确认 `ign gazebo --versions` 为 Fortress 6.x。WSL2 用 Ogre 1。下面在已激活上节环境的**仓库根目录**执行，新建仅供本次仿真的工作区；下次可重新指定已有的同源码工作区。

```bash
source /opt/ros/humble/setup.bash
export SIM_WS="$(mktemp -d /tmp/wheeltec-sim.XXXXXXXX)"
repo="$PWD"
(cd "$SIM_WS" && colcon build --base-paths "$repo/src" --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release) || exit 1
source "$SIM_WS/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=78 IGN_IP=127.0.0.1
ros2 pkg executables wheeltec_explore  # 应有 explorer_node 和 traffic_map
export SIM_MAP_DIR="$SIM_WS/maps"
echo "SIM_WS=$SIM_WS"
bash sim/run_sim_ui.sh tier1_thin_legs false
```

从只含 `explorer_node` 的旧工作区升级时，即使使用 `--symlink-install`，也要重新构建 `wheeltec_explore` 并加载新的 `install/setup.bash`。否则建图能启动，切到定位却没有 `traffic_map` 可执行文件。

`SIM_MAP_DIR` 默认在临时目录；要长期留图，请指定自己的独立持久目录。打开 [http://localhost:8080](http://localhost:8080)，先看整备自检，再按[主页](../README.md)走建图、保存、重载、点选。切模式会重启栈；不要在保存中切换。结束用当前前台终端 Ctrl+C，查清本次进程是否退出。交互入口默认相机俯仰误差 0°、建图预算 300 s；`SIM_PITCH_ERR=1.5` 可做偏差诊断，不能冒充 M4。

在仿真网页可用「开启相机画面」检查预览；「手动遥控」切换低速挡 (0.25) 和高速挡 (0.45)，W/A/S/D 控制，空格键切换急停。切回自动建图前先松开按键并确认停稳。用「导出飞行记录快照」保留现场。

**有路为什么不过去？** 建图时开「净空」，红色表示离已知障碍太近，黄色可通行但不够停下来观察。默认通行 / 观察阈值 22 / 32 cm，窄门 16 / 32 cm，脱困放宽 13 / 20 cm。绕行和过街中转点另需 36 cm 转身空间。候选格是距离、净空、访问记录和行人条件初筛后的格子数，不是可达前沿数。未着色仍可能被视线、未知区、动态障碍或 Nav2 代价阻挡。这不是 Nav2 膨胀层的截图。建图全局膨胀半径 36 cm 表示路径代价影响范围，不是硬禁行距离，切换显示不改参数。

若仍有前沿但无观察点，看 `no viewpoint`；等待时查 `wait_cause`。若绿线出现后跟踪中止，查 `tf_error`、`action_ack_timeout`、`collision_prediction`。用里程计源时间对齐 `map → odom_combined`：只计消息条数会把同一时间戳的重复广播当成更新。详见[0.4 s 窗口对照](mapping_trials.md#tf-freshness)。失败与脱困会自动保存飞行记录；按[失败纠正](failure_learning.md)标注并留出整个场景评估。要区分轮滑与时戳偏差，使用[同窗激光对齐](slip.md)。

定位时若没有全局路径，先用 `ros2 topic info -v /explore/navigation_map` 查发布者是否为 `traffic_map`。建图时发布者是 `explorer_node`。怀疑雷达没进 Nav2 时，在同一仿真域读取生效参数，不要只看话题有订阅：

```bash
for name in local_costmap global_costmap; do
  ros2 param get "/$name/$name" obstacle_layer.scan.max_obstacle_height  # 1.8 m
  ros2 param get "/$name/$name" static_layer.map_topic
done
```

局部 `static_layer` 应读 `/map`，全局静态层应读 `/explore/navigation_map`。只在定位模式再查 `ros2 param get /local_costmap/local_costmap crossings.map_topic`，应为 `/explore/navigation_map`。局部用 `use_maximum: true` 合并，致命阈值 99；全局为 100。历史通道只影响全局绕行，不保存到地图。若重载后停着不走，除了查当前路径上的障碍，还应核对行人经过后 99 格是否已消退。

**不要同时跑网页和验收脚本。** 使用空闲本机 ROS 域；M1、M2 固定域 77，M3 默认 78，M4 固定 79。每条命令单独判断结果，失败时保留首行目录和日志。可按档单独重放，例如 `python3 sim/eval/verify_explore_m3.py 3`。

```bash
python3 sim/eval/verify_sim_m1.py            # 四场景的传感器、时间和外参
python3 sim/eval/verify_fusion_m2.py 1 2 3   # 融合对照、低障碍和动态掩膜
python3 sim/eval/verify_explore_m3.py 1 2 3 4
python3 sim/eval/verify_e2e_m4.py            # 重新跑第四档、冷启动原图、五点、急停
```

记录提交、环境版本、档位、出生点、种子、噪声、时间源、停止原因、样本量和四个地图文件。保留 `trajectory.npy`、`launch.log` 和实际产生的 `localization.log`、`bridge.log`、`stage2.npy`。按[原门槛](../ARCHITECTURE.md#gates)分开判定：传感器、建图质量、五点导航、急停和清场。父进程正常退出不抵消子进程崩溃或强杀。出现 `CRITICAL FAILURE: SERVER` 先查该节点心跳和生命周期日志，再分析选点循环。

**遇到足迹重叠**，先看 `overlap` 行。M2 第二档到达评分步骤时会打印 `trajectory` 文件路径，M3 用 `trajectory.npy`，M4 重载后用 `stage2.npy`。每行位姿为世界坐标 x、y（m）、航向（rad）和仿真时间（s）；M2 时间来自最近的 `/clock`，M3 / M4 优先用位姿时间戳。每条日志给出同一物体的连续样本段和从 0 开始的闭区间下标；同一帧碰到两个物体，逐物体打印两行，评分仍计一个样本。回看原始位姿与当时的动作，分开检查转弯、原地旋转和倒车。不要把帧数当事故数，或用最终地图替代当时的局部代价地图。

<a id="visual-slam"></a>
### 可选：在隔离仿真中开启视觉融合与 RGB-D SLAM

默认关闭。在上面的 Humble 仿真环境中补装依赖，**用第二条命令替换原网页启动行**，不要同时启动两套栈。

```bash
sudo apt-get install -y ros-humble-rtabmap-odom ros-humble-rtabmap-slam
WHEELTEC_VISUAL_SLAM=true bash sim/run_sim_ui.sh tier1_thin_legs false
```

直接调用 [sim_stack.launch.py](../sim/launch/sim_stack.launch.py) 时可改用 `visual_slam:=true`。主栈启动时才会给原 EKF 加入视觉速度。单独运行 [visual_slam.launch.py](../robot/launch/visual_slam.launch.py) 只启动视觉节点，不会改变已运行的 EKF。

在同一仿真域检查 `ros2 param get /ekf_filter_node odom1`，应为 `/vision/vo`。再看 `/vision/vo` 是否持续出帧、`/odom_combined` 是否更新。重访场景时看 `/vision/info` 的 `loop_closure_id`，非零表示 RTAB-Map 报告回环；仅有 `/vision/map` 不能证明回环发生。视觉图默认只在内存中，网页仍保存原导航图。

Astra 离线数据另需 `ros-humble-image-proc` 和 `ros-humble-depth-image-proc` 做校正与配准。实车在[标定和同步核验](slip.md#vision)前保持关闭。

## 3. 8080 拒绝连接：先定位哪一层断了

下列板端地址为原始热点示例，按实际配置替换。**仅在受信、隔离的网络使用**：8080 默认对所有网卡监听，含控制接口，无旧版 SSH 网关认证。连接实车、修改服务和运动测试需要分别获准。

1. **没有网络**：电脑检查 `ipconfig`，核对热点网段及 VPN/TUN 路由。PowerShell 用 `Test-NetConnection 192.168.0.100 -Port 8080`。能 ping 通不表示端口在监听。刚上电须等用户会话或系统服务启动，不承诺固定秒数。
2. **端口拒绝**：获准登录后，在板端检查 `ss -ltnp 'sport = :8080'`，再对照下表确认是哪套服务。用户总线找不到时先核实当前用户和 `/run/user/$(id -u)`，目录存在才设置 `export XDG_RUNTIME_DIR=/run/user/$(id -u)`。不要双开服务。
3. **端口有响应**：先在板端读 `curl -fsS http://127.0.0.1:8080/api/health`，再读 `curl -fsS http://127.0.0.1:8080/api/preflight`。前者仅说明 Web 桥在响应。后者检查 TF、雷达、彩色帧、导航接口、时钟、磁盘等。未读取电量不是满电，看到相机不表示 BPU 已输出，看到导航接口不表示生命周期全部激活。
4. **网页能开但任务不动**：点「整备就绪 / 需关注」，查看「实时决策与状况监看」中的等待原因、脱困级别和异常。先导出飞行记录快照 `~/maps/flight_*.jsonl`，保留栈日志。确认停车、停止任务且获准后，只重启所属服务；无需为 8080 改动 SSH 密码或全局清理进程。

| 操作 | 用户服务（`--install-user-autostart`） | 系统服务（`--install-service`） |
| --- | --- | --- |
| 看状态 | `systemctl --user status wheeltec-web --no-pager` | `systemctl status wheeltec-web --no-pager` |
| 看日志 | `tail -n 40 ~/maps/web_ui.log` | `journalctl -u wheeltec-web -n 40 --no-pager` |
| 停车后按需重启 | `systemctl --user restart wheeltec-web` | `sudo systemctl restart wheeltec-web` |

「一键自愈重整」会停掉本控制台的栈并重建；有任务或子进程未退出时先处理冲突。浏览器提供时间偏移；系统时间早于 2025 年且已有改钟权限时，部署或停车自愈路径可能调用 `sudo -n date`。不会新装免密规则。**运行中不要手动跳时**，尤其是建图、保存和 TF 查询期间。

## 4. 经授权维护 RDK X5

- **更新前**：停车，确认没有任务，记下运行提交、服务作用域、工作区和回退目录，备份 `~/maps`。旧系统若在用 8766，先保留完整旧环境；不要在其上直接 `git pull`。新工作放在独立目录。板端从 Git 更新时只在干净 main 上快进，编译和服务目录必须指向同一版本。
- **离线传输**：Windows 仓库根目录可用 `powershell -File .\robot\sync_to_robot.ps1`。先读[脚本](../robot/sync_to_robot.ps1)确认目标：它打包 **Git HEAD**，不包括未提交文件；上传到板端默认 `~/WHEELTEC` 并直接解压，**不删除已淘汰文件，也不创建 Git 工作树**。优先用 `-RemoteDir` 指定全新、无空格的绝对路径。静态资源和 Python 原生依赖要分开核验。
- **只读检查**：在板端仓库根目录运行 `bash robot/deploy_rdk.sh --check-only`。核对控制器、雷达、深度和 RGB 四个设备链接、进程提示和磁盘。进程名不是占用证明；有冲突时查设备所有者，只停止已确认归属的服务。不要全局杀进程或删除共享内存。
- **编译与自启**：[部署脚本](../robot/deploy_rdk.sh)不带参数安装依赖并构建，指定一种安装方式会同时启用并启动服务。默认工作区 `~/wheeltec_v2_ws`。联网安装系统包需要 sudo；探测不到镜像时跳过 apt，仍需已有 ROS、厂家包和 Web 依赖。缺 STVL 或原生 mux 时走[有限降级](../ARCHITECTURE.md)，须记录实际加载的插件。不要把离线等同于完整功能。
- **更新建图与定位**：同一提交重建 `wheeltec_fusion`、`wheeltec_slam`、`wheeltec_explore`，同步 launch、YAML 和 Web 桥。仅换 YAML 会让旧 EKF 等不到新 IMU 输入。获准更新且保持停车后，用 `ros2 component list` 核对感知容器里的 `stationary_imu`，用 `ros2 param get /ekf_filter_node imu0` 核对唯一 EKF 订阅 `/imu/stationary_corrected`，对照 `/imu/data_raw` 的原始时间戳与 `/odom`。仿真仍直接用原始 IMU。板端建图用 `ros2 param get /bt_navigator default_server_timeout` 核对 80 ms；定位模式不使用该覆盖。
- **只装一套**：用户方式 `bash robot/deploy_rdk.sh --install-user-autostart` 由 systemd 用户管理器和 XFCE 启动同一个单元，只迁移本目录旧安装器生成的那条 cron。用户服务依赖用户管理器运行；用 `loginctl show-user "$USER" -p Linger` 核实无人登录时是否可用。系统方式 `bash robot/deploy_rdk.sh --install-service` 需要 sudo。切换作用域前由维护者停用旧单元，确认端口和设备已释放。
- **上线前**：驱动 [0.3 s 失联停车补丁](../robot/driver/command-expiry.patch)不会随上述编译自动安装到厂家工作区，必须核验运行中的驱动版本和独立停车证据。桌面待命、搬动检测及落差警告不是防坠保护。建图、导航、急停须经现场分项验证，不凭网页颜色放行。

## 5. 修改入口

- [真机装配](../robot/launch/robot_stack.launch.py)、[仿真装配](../sim/launch/sim_stack.launch.py)、[板端覆盖参数](../robot/config/)与[仿真参数](../sim/config/)：核对最后生效的参数，不能只看基础 YAML。
- [融合](../src/wheeltec_fusion/src/)、[探索与恢复](../src/wheeltec_explore/wheeltec_explore/)、[SLAM 门限](../src/wheeltec_slam/README.md)、[BPU 桥](../robot/scripts/bpu_person_bridge.py)。
- [Web 桥](../web/backend/bridge.py)、[地图与控制台](../web/frontend/src/)；[工程规则](../AGENTS.md)、[复盘与版本恢复](HISTORY.md)。
