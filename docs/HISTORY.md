# WHEELTEC 复盘：从 6.2Sol 到一条开发主线

**保留 v2，封存旧网关，把“完成”的每个条件拆开验。** 这次最容易重复付钱的地方，是在一个层面看到好信号，就以为下一个层面已经正常。能看到设备，不代表格式合适；收到图，不代表能定位；动作返回，不代表到了真实位置；父进程退出，也不代表节点正常退出。

- [分支取舍与恢复](#branches) · [设计来历](#decisions) · [两周改动账本](#twoweeks) · [测试中的返工](#rework) · [仿真反例](#trials) · [已落地的预防措施](#rules)
- **结论适用范围**：可以合并开发历史。第四档尚未通过，不能据此发布实车运动版本。最新操作步骤见[开发与运维](DEVELOPER_WORKFLOW.md)，实际接口和阈值见[架构](../ARCHITECTURE.md)。
- **取样**：截至 2026-12-26 15:40（UTC+8），按五个远端分支和标签可达的不同提交计，共 **81** 个，覆盖 10 月 22 日至 12 月 26 日，0 个双亲或多亲合并提交。另看 GitHub 全状态 PR 和 Issue、树差异、旧验收记录、可用的构建和测试日志，并对关键假设做隔离复测。本文不把未发布工作树当作 GitHub 版本，也不把下文的新实验倒算成历史故障。

<a id="branches"></a>
## 1. 五个分支，只有两条开发路径

```text
6418c9e … 50d25eb ─ f3ad1cf ─ 2ca3d0e  旧 main / archive/legacy-6.2sol
                              ├─ c220286 ─ 9aef887  PR #1 / archive/vendor-web-pr1
                              └─ ecd4f7a … 699419b ─ 53a0406  archive/v2-clean → main
```

| 原远端分支 | 末端 | 判据与处置 |
| --- | --- | --- |
| `main` | [`2ca3d0e`](https://github.com/KANYE-Shen/WHEELTEC/commit/2ca3d0e19e02403756387d5709cf16b8dd1925b9) | 53 个提交。是 v2 的直接祖先，快进即可保留历史，不用强推、压缩或伪造合并。 |
| `work/irregular-frontiers-20261027` | [`50d25eb`](https://github.com/KANYE-Shen/WHEELTEC/commit/50d25eb192dce583023bf1f38cd1890af302683d) | 已在旧 main 中，比它早两笔。删分支引用即可。 |
| `refactor/v2-clean` | [`53a0406`](https://github.com/KANYE-Shen/WHEELTEC/commit/53a04065d2e0cb59c8275f43b04407d9eb3d78f3) | 连续 26 笔。纳入 main；归档标签固定整理前状态。扫描开始后新到的一笔自启修复也在其中。 |
| `work/vendor-web-exploration-20261108` | [`c220286`](https://github.com/KANYE-Shen/WHEELTEC/commit/c22028626065ebedcd4fd7da5d8ded98723ad1fb) | PR 头的直接父提交。归档 PR 头已能恢复它，不另设维护线。 |
| `refactor/vendor-interfaces-web-simulation` | [`9aef887`](https://github.com/KANYE-Shen/WHEELTEC/commit/9aef887e98bfba46f0013761aa176859401cf5d0) | 从 [`2ca3d0e`](https://github.com/KANYE-Shen/WHEELTEC/commit/2ca3d0e19e02403756387d5709cf16b8dd1925b9) 分叉，两笔独有提交。保留代码、基准和失败记录，关闭草稿而不并入 v2。 |

### 唯一的 PR #1 为何保留而不合并

[草稿 #1：复用厂家探索接口并接入网页仿真](https://github.com/KANYE-Shen/WHEELTEC/pull/1)（11 月 21 日），对当时的 main 改动 61 个文件，+3,037 / −1,364 行。盘点时没有评审、讨论或检查结果，也没有独立 Issue 可作为事故计数。该试验让厂家 RRT 提供候选，项目继续管净空、目标和残余判定；给原 Windows / SSH 控制台加 `/simulation`。61 条变更路径中，v2 仍同名的只有两个根文档和探索包的 `package.xml`、`setup.py`。**这是平行试验，不是 v2 采用 RRT 后又回滚。**

[当时的验收记录](https://github.com/KANYE-Shen/WHEELTEC/blob/9aef887e98bfba46f0013761aa176859401cf5d0/setup/verification/2026-11-21-vendor-interfaces-web-simulation.md)给出了可复用的反例：92 项探索回归、17 项前端测试通过，机器人走了 5.56 m，但返航时地图校正 3.191 m 超过 0.50 m，中止。第一张保存图在名义起点约 0.085 m 处有占据格，规划拒绝；成功重载的是**另一张图**。保留厂家接口试验和原图重载用例，比把旧协议并回主线更有用。

### 找回任一版本

在克隆目录执行。用新目录检查旧版，不重置当前工作树；标签固定的是代码，不包含未提交文件、地图或已经安装的车端环境。

```bash
git fetch origin --tags
git worktree add --detach ../WHEELTEC-legacy archive/legacy-6.2sol
git worktree add --detach ../WHEELTEC-rrt archive/vendor-web-pr1
git worktree add --detach ../WHEELTEC-v2-before archive/v2-clean
```

只想查看中间版本可用 `git show 50d25eb`、`git show c220286`。需要继续开发时从对应标签另建**本地**分支，先移植最小差异和回归用例。

<a id="decisions"></a>
## 2. 哪些是设计，哪些只属于当年的环境

| 时期与证据 | 当时要解决什么 | 现在的取舍 |
| --- | --- | --- |
| 10/22–24 · [`6418c9e`](https://github.com/KANYE-Shen/WHEELTEC/commit/6418c9e7c0ec9171f948ea7283aeabee39c8d3c0) [`3da7006`](https://github.com/KANYE-Shen/WHEELTEC/commit/3da700601cfb95fc0fdc4315ec27beb5b6dab1fa) [`656ab13`](https://github.com/KANYE-Shen/WHEELTEC/commit/656ab1339d4866c96b9d55aef191e063d2e44249) [`91fd942`](https://github.com/KANYE-Shen/WHEELTEC/commit/91fd942360cd20709f30236eb9a094cdc4bc4d09) [`0869548`](https://github.com/KANYE-Shen/WHEELTEC/commit/086954855307f209c8ee890a9fd18f2ef0655697) [`d86747d`](https://github.com/KANYE-Shen/WHEELTEC/commit/d86747d50b382b96e39d9b7206a68f54afed87f6) | 从仿真起步，串联建图、存图、定位、探索、返航和键盘接管；随后修渲染闪烁、加入陌生房间回放。 | 保留“存完必须能重新用”和失败回放。旧场景、快捷启动脚本和默认返航不再定义 v2 行为。 |
| 10/27 · [`16a3076`](https://github.com/KANYE-Shen/WHEELTEC/commit/16a3076e93022b8ec1f593827f6beeba89dafb21) [`f6aeb3d`](https://github.com/KANYE-Shen/WHEELTEC/commit/f6aeb3dbd5e6f2150506599f99461a5331cec0b4) [`88292a4`](https://github.com/KANYE-Shen/WHEELTEC/commit/88292a4a1e9ed525553ae322374a22ff3f8bcba5) [`62297d0`](https://github.com/KANYE-Shen/WHEELTEC/commit/62297d04db5bcb44f0bd1ccce6ca9ff1af47e2d3) | 没候选不等于探索完成；ROS 时钟尚未初始化、数据过期和真正的残余前沿是三类问题。 | 保留源时间、任务原因和独立质量判定。v2 的 `COMPLETED` 仍可能是预算用尽，不能反推覆盖率。 |
| 10/27 · [`c7cc8cf`](https://github.com/KANYE-Shen/WHEELTEC/commit/c7cc8cf1ac77203e02bf9d7d4db98066ac1d7e60) [`5ac0d4a`](https://github.com/KANYE-Shen/WHEELTEC/commit/5ac0d4a455d87f0ee2ea4b5d3ee25aeff38a7f85) [`e306158`](https://github.com/KANYE-Shen/WHEELTEC/commit/e306158a421034f26fd22442517e2cd5385a9c73) [`2ea054e`](https://github.com/KANYE-Shen/WHEELTEC/commit/2ea054e8c4d1b59cde78a89a67445a001eb3ee44) | 带种子的现实误差、隔离里程计、成对批次；没有运动样本就推迟调参。 | 保留同种子对照和独立真值。单次复现只证明那个场景发生过，不证明是某个参数造成。 |
| 10/27–28 · [`170cc13`](https://github.com/KANYE-Shen/WHEELTEC/commit/170cc13b7dc6eae9b1b3bc443800c80a59dbaddc) [`e795bfd`](https://github.com/KANYE-Shen/WHEELTEC/commit/e795bfdc037f78b6434b5d4c7b495d4bdabe0196) [`84d4b70`](https://github.com/KANYE-Shen/WHEELTEC/commit/84d4b70ea6ae3a9c1eaf0928015a16f141601035) [`0bdd91e`](https://github.com/KANYE-Shen/WHEELTEC/commit/0bdd91ef91d1218965044b8142ae4b133d818e81) [`c9fc976`](https://github.com/KANYE-Shen/WHEELTEC/commit/c9fc976514c8652364b1ef9632c59f09d9a8a82d) | 可视性选点在合成样例局部收益 60/60 提升，正式批次却是原策略 0/10、新策略 0/10，均未发目标。40 个首末快照的最近安全中心在 0.292–0.381 m，超过 0.15 m 吸附距离。[完整对照](https://github.com/KANYE-Shen/WHEELTEC/blob/2ca3d0e19e02403756387d5709cf16b8dd1925b9/setup/verification/2026-10-27-irregular-frontier-results.md) | 当年没有升级候选策略是有依据的。先证明机器人能起步，不能拿没执行到的选点效率定输赢。重新引入清场后检查，旧定时续跑和固定批次目录留在归档。 |
| 10/27–30 · [`53ccb23`](https://github.com/KANYE-Shen/WHEELTEC/commit/53ccb233720b130fc8fd8e1579bd207b20c26827) [`d631f18`](https://github.com/KANYE-Shen/WHEELTEC/commit/d631f1856d7104d0bf6aa1b3253e3415cc84b2c9) [`d5ca8f4`](https://github.com/KANYE-Shen/WHEELTEC/commit/d5ca8f41b0d582d5a340f079f31491bcb8bef747) [`da9fd16`](https://github.com/KANYE-Shen/WHEELTEC/commit/da9fd16abd2d30d9aebd9d9ac79aef14e394f624) [`e3e7f7a`](https://github.com/KANYE-Shen/WHEELTEC/commit/e3e7f7a8617331a8312a246b972859f070da3c48) [`3b2c099`](https://github.com/KANYE-Shen/WHEELTEC/commit/3b2c0992a07e8e1b3b33e3b3733eb1aead0c1463) [`56d26eb`](https://github.com/KANYE-Shen/WHEELTEC/commit/56d26ebad6c77825843d89dda6c41e74e6b56837) [`d9c3abb`](https://github.com/KANYE-Shen/WHEELTEC/commit/d9c3abb6c6422538089d525b4d063faf527f5718) | SSH 验证、停车准备、观测与接管；从 G0–G5 收敛到三阶段，保留停车失败。 | 旧会话、常驻代理和准入表是那套控制面的实现。保留真实停车、设备归属、主动观测与拒绝假通过的要求。**8080 没有继承 8766 的认证。** |
| 10/29–31 · [存图后 TF](https://github.com/KANYE-Shen/WHEELTEC/blob/2ca3d0e19e02403756387d5709cf16b8dd1925b9/setup/verification/2026-10-29-debug-save-tf-stale.md)、[静止和相位对照](https://github.com/KANYE-Shen/WHEELTEC/blob/2ca3d0e19e02403756387d5709cf16b8dd1925b9/setup/verification/2026-10-31-debug-map-reset-and-slam.md) | 外层只看平移。要保留原地转向，又要避免静止重复入图。静止 19 帧变 1 帧；固定 TF 相位时队列 1 零交付，队列 3 有交付。 | 保留小型 [SLAM 扩展](../src/wheeltec_slam/README.md)：外层距离 0、内层 3 cm 或 0.1 rad、队列 3。不能用改时间戳来替代。 |
| 11/01–06 · [计算阻塞](https://github.com/KANYE-Shen/WHEELTEC/blob/2ca3d0e19e02403756387d5709cf16b8dd1925b9/setup/verification/2026-11-01-debug-planning-starvation.md)、[参考点](https://github.com/KANYE-Shen/WHEELTEC/blob/2ca3d0e19e02403756387d5709cf16b8dd1925b9/setup/verification/2026-11-01-debug-map-correction-reference.md)、[接收积压](https://github.com/KANYE-Shen/WHEELTEC/blob/2ca3d0e19e02403756387d5709cf16b8dd1925b9/setup/verification/2026-11-05-debug-console-receive-backlog.md)、[`50d25eb`](https://github.com/KANYE-Shen/WHEELTEC/commit/50d25eb192dce583023bf1f38cd1890af302683d) [`f3ad1cf`](https://github.com/KANYE-Shen/WHEELTEC/commit/f3ad1cf7333fdaacc6ddb186321af216af8a1f35) [`2ca3d0e`](https://github.com/KANYE-Shen/WHEELTEC/commit/2ca3d0e19e02403756387d5709cf16b8dd1925b9) | 候选计算阻塞 4.639 s，消费端报 TF 和扫描过期；独立观察最大年龄却仅 0.1792 / 0.1193 s。另一次校正比较了里程计原点而非车体；网页启动另有排队问题。 | 同样的“过期”要分传感器、传输、消费和参考系。保留向量化、源时间和车体参考点，旧版本[发布](https://github.com/KANYE-Shen/WHEELTEC/blob/2ca3d0e19e02403756387d5709cf16b8dd1925b9/setup/verification/2026-11-05-main-release.md)与[SSH 停车准备](https://github.com/KANYE-Shen/WHEELTEC/blob/2ca3d0e19e02403756387d5709cf16b8dd1925b9/setup/verification/2026-11-06-web-auto-prepare.md)只作历史证据。 |
| 11/08–21 旁线；12/22 主线 · [`c220286`](https://github.com/KANYE-Shen/WHEELTEC/commit/c22028626065ebedcd4fd7da5d8ded98723ad1fb) [`9aef887`](https://github.com/KANYE-Shen/WHEELTEC/commit/9aef887e98bfba46f0013761aa176859401cf5d0) [`ecd4f7a`](https://github.com/KANYE-Shen/WHEELTEC/commit/ecd4f7aefb046f9a9925b2f35c5cb4010c520d2c) | PR 复用厂家候选；v2 另从旧 main 主动封存 6.2Sol，先仅留 14 条路径，包括 SLAM 的 6 个文件和命令超时补丁。 | v2 是有意换架构。旧树 1,442 条路径中 `setup/` 占 1,102、`replay buffer/` 占 89，v2 整理前 104 条。不能把归档的证据行数算成删掉的产品代码。 |

### 对现存“看着多余”的东西逐项判断

| 判定 | 对象 | 原因与边界 |
| --- | --- | --- |
| 已清除 | 无匹配的旧验收目录属性、回放目录属性和 `*.cmd` 规则；Web 只写不读的状态、冗余字段；运行依赖中的测试插件 | 目标目录、启动方式或读取者已经不存在。历史版本仍按各自的属性签出。pytest、httpx 仅留在[测试环境](../web/backend/requirements-test.txt)。 |
| 已替换 | 全局按进程名杀节点、清共享内存、删全局 ROS 日志、部署器自动放开改钟权限 | 冲突和磁盘压力仍然存在，但这些做法会影响其他工作区。改为角色锁、归属进程组、设备占用提示和独立日志保留；不再写免密规则。**不会撤销旧设备已有设置。** |
| 不再复活 | 旧 SSH 网关、历史自动续作脚本、从 cron 和 XFCE 分别拉起同一控制台 | 旧方案的前提已经消失。现由同一用户服务承接自启，安装时只迁移本目录旧生成行；无登录冷启动仍取决于用户管理器。 |
| 有意保留 | `web/frontend/dist`、Windows 归档同步、TF2 的 `.h/.hpp` 分支、离线 mux 与 ObstacleLayer | 板端不依赖 Node；中文路径与离线热点、板端头文件版本差异仍然存在。只有部署基线保证可用且现场回归通过后，才能移除兼容路径。ObstacleLayer 不等同 STVL。 |
| 有意保留 | 原始和静态两路障碍、融合栅格与位姿图、两套有差异的 YAML、驱动超时补丁 | 静态图不留人，局部避障必须留人；导航看融合栅格，SLAM 定位读位姿图。两端时钟、帧率和暂停策略不同。仓库有补丁不代表实车已安装。 |
| 暂不删、也不宣称修好 | 恢复策略、安全边界、Nav2 隔离容器、旧失败样本 | 恢复配置的因果尚未分离；退出异常在最小对照中出现。不能把撤回一套参数、降低阈值或替换容器当成清理历史包袱。 |

<a id="twoweeks"></a>
## 3. 两周内的返工，集中在接入真机之后

**窗口**：提交者时间 [2026-12-12 15:40, 2026-12-26 15:40)，UTC+8，排除本次整理。任务开始时是 25 笔，纳入 12/26 15:30 的 [`53a0406`](https://github.com/KANYE-Shen/WHEELTEC/commit/53a04065d2e0cb59c8275f43b04407d9eb3d78f3) 后为 **26 笔**：12/22 有 8 笔，12/23 有 16 笔，12/24、12/26 各 1 笔。标题类型为 12 fix、8 feat、4 docs、1 perf、1 chore。12 笔 fix 中，11 笔碰到 `robot/`；只有 [`3c25bd7`](https://github.com/KANYE-Shen/WHEELTEC/commit/3c25bd706b313de2a25b459651f398f8c82e9adb) 同笔改了测试文件。这不等于只有一次跑过测试，也不等于恰好有 12 个缺陷。

排除整树封存 [`ecd4f7a`](https://github.com/KANYE-Shen/WHEELTEC/commit/ecd4f7aefb046f9a9925b2f35c5cb4010c520d2c)、生成世界 `sim/worlds/` 和提交的前端产物 `web/frontend/dist/`，按“提交 × 路径”计一次触达，不折叠重命名。剩余 25 笔涉及 **84** 条路径，合计 **166** 次触达，**39** 条改过两次以上，首次之后再触达 **82** 次。部署脚本 9 次、Web 启动器 7 次、实车 launch 与开发指南各 6 次、Web 桥 5 次。配置、代码和指南同时反复改，说明必须一起核对**最终生效值**。

| 日期及提交 | 发生的改变 | 返工、撤回或仍有风险的前提 |
| --- | --- | --- |
| 12/22 · [`ecd4f7a`](https://github.com/KANYE-Shen/WHEELTEC/commit/ecd4f7aefb046f9a9925b2f35c5cb4010c520d2c) [`479a2cf`](https://github.com/KANYE-Shen/WHEELTEC/commit/479a2cfecc1bd5fb1f978bc622f6a885fc97ee2d) | 主动封存旧体系，重建 M1 四档数字孪生、滑移和相机误差。 | 属于架构换代，不当作事故回滚。仿真投影框不是 BPU 的实测精度。 |
| [`9ce216b`](https://github.com/KANYE-Shen/WHEELTEC/commit/9ce216bd8155633b8e4951a8b3b18846d5939c6c) [`b0830d3`](https://github.com/KANYE-Shen/WHEELTEC/commit/b0830d3f72419e70578b57c48731f1a66c8132c6) | M2 工单与实现。C++ 融合、静态与实时双通路、组合 Nav2 与 STVL。 | 识别率与及时制动是不同的验收项。必须在证据中区分“看见”与“避开”。 |
| [`106a8e2`](https://github.com/KANYE-Shen/WHEELTEC/commit/106a8e254d4f9f13cdcf7ec606d34db143211de3) [`178992d`](https://github.com/KANYE-Shen/WHEELTEC/commit/178992d79b3e5ef375a10bbb0006d77848e51673) | M3 工单与实现。距离场选点、凝视、行人让行、分段穿越。 | 提交只显示一个功能，日志却有多次 WAIT / RECHECK 回改，见下节。 |
| [`99b424e`](https://github.com/KANYE-Shen/WHEELTEC/commit/99b424eb9ef520d0f68858a076834a5f96d51f7b) [`2d51f81`](https://github.com/KANYE-Shen/WHEELTEC/commit/2d51f81f605eed8be60dae07f7a6dc9035ce2932) | M4 定位、网页二进制地图、切栈和 M5 板端接入、提速集中交付。 | 动作成功、地图 TF 与世界真值没有被独立证明；环境差异在第二天集中暴露。 |
| 12/23 · [`ba376eb`](https://github.com/KANYE-Shen/WHEELTEC/commit/ba376eb78a8248e3f346b57f6d606757b9564f1e) | 拆分 Gazebo 服务端渲染与 GUI，补工作流。 | 默认交互与带俯仰误差的验收使用不同渲染路径；标题里的 1.00× RTF 不可通用。 |
| [`833b931`](https://github.com/KANYE-Shen/WHEELTEC/commit/833b931c02792dcfb93f52843ef86119ca3a9b67) [`1af890c`](https://github.com/KANYE-Shen/WHEELTEC/commit/1af890c552f6b4eb41694d763381a19687f3097f) | 中文路径加依赖目录导致逐文件 scp 失败，改为 ASCII 路径的 Git 归档；加离线时钟和进程处理。 | 归档取 HEAD，未提交代码不随包走，覆盖解压也不清掉旧文件。无 RTC 与进程占用要分开处理。 |
| [`9436a36`](https://github.com/KANYE-Shen/WHEELTEC/commit/9436a36ba0df273576c8e86ec291228a0a628a0c) [`7e291cd`](https://github.com/KANYE-Shen/WHEELTEC/commit/7e291cd1d2e3ed6a5bc2de31296ede68192e2e46) [`2c88cd4`](https://github.com/KANYE-Shen/WHEELTEC/commit/2c88cd4a98e81c6d9dbf10f1c3f1361ed9474432) | 热点离线时跳过联网安装，增加 mux 和障碍层降级、更新说明，兼容 TF2 头文件。 | “能编译”“能启动”“与原生行为相同”要分别判断。此前备用 mux 在解除急停后会重放短时缓存。 |
| [`7438c35`](https://github.com/KANYE-Shen/WHEELTEC/commit/7438c35c39e875b8022f11ae517b459b35f9e818) [`befec65`](https://github.com/KANYE-Shen/WHEELTEC/commit/befec6520e4e561a3e5e060ac8485dd6c0d5e3b5) | 实车从 15 改请求 30 Hz，初版 RGB8 接 TROS；引入 XFCE 和 cron，约 84 秒后修正 crontab 并非必有。 | 板端能力和登录环境不是开发机的镜像；原库存表和启动输出仍写 15 Hz。 |
| [`d0983fc`](https://github.com/KANYE-Shen/WHEELTEC/commit/d0983fc1caa3adac4963fb33148bca4d5dcef190) [`863579f`](https://github.com/KANYE-Shen/WHEELTEC/commit/863579f90d1dac4a8460049e654ae3ed1f604297) | 改用 JPEG 解码到 NV12，继续处理残留进程；中文化控制台。 | BPU 输入与预览是两条链。界面术语改变后，旧英文操作步骤也需更新。 |
| [`3c25bd7`](https://github.com/KANYE-Shen/WHEELTEC/commit/3c25bd706b313de2a25b459651f398f8c82e9adb) [`9cc0751`](https://github.com/KANYE-Shen/WHEELTEC/commit/9cc07514b09acf2d2ed815e71027c8027d66c6de) [`c989e3b`](https://github.com/KANYE-Shen/WHEELTEC/commit/c989e3b94291fe6063e081022ba11383814482c1) | 清理占用 USB 的旧相机进程、Web 改 JPEG 透传；撤回按需反复建订阅，改单次订阅；取消局部 DDS 配置差异并规范 `/image_jpeg`。 | 提交说明把卡住归因于 FastDDS/GIL；历史没有独立竞态追踪可证明唯一原因。可执行约束是订阅生命周期、格式、话题和降级路径。 |
| [`820495c`](https://github.com/KANYE-Shen/WHEELTEC/commit/820495c742ed6badeb87d94fb0306b93793208de) [`cc0f268`](https://github.com/KANYE-Shen/WHEELTEC/commit/cc0f268ea6ee06228b2a7885b07625400b4fd300) | 首次指定 localhost、尝试清进程，随后把变量移到所有 setup 之后。 | 前面设对、后面被覆盖；只读脚本里的 export 不够，测试要实际加载会改值的 overlay。 |
| [`b6af4d1`](https://github.com/KANYE-Shen/WHEELTEC/commit/b6af4d15a49efcba95da4a3c8066cfd341dfb0d5)（夹在上两笔之间） | 一笔 20 文件：L1–L3 脱困、监看、自愈和时钟，同改速度相关配置与安全区。无进展 12→8 s，停车框前界 0.225→0.195 m，`max_points` 2→3；建图全局 padding 仿真 0.085→0.015 m、板端 0.060→0.015 m。 | 原恢复覆盖层会把 0.35 m 内的未知格、0.18 m 内的占据格变为 0。这个可分离的错误已修；其余参数不凭一次试验一起退回。 |
| 12/24 · [`699419b`](https://github.com/KANYE-Shen/WHEELTEC/commit/699419b93ca074174e15908d702916eb6ecd8def) | 增加桌面待命、搬运与落差提示，串联多层重绘。 | “已发请求”不能触发清图；服务中途失败可能只重置了一部分。提交名中的 6 ms 不能代表每次端到端重绘。 |
| 12/26 · [`53a0406`](https://github.com/KANYE-Shen/WHEELTEC/commit/53a04065d2e0cb59c8275f43b04407d9eb3d78f3) | 以 systemd 用户服务接管启动，XFCE 只启动同一单元，补 8080 自救。 | 保留这一修复。迁移旧 cron 曾按脚本名宽匹配，可能删除别的目录的作业。已限定为同一目录生成的原始整行；未做真机冷启动验证。 |

### 没有 Revert，就没有回滚吗？

全部 81 笔中没有标准 `Revert` 或 `This reverts commit` 记录。可见的一次 12/22 本地 `reset HEAD` 前后同为 [`2ca3d0e`](https://github.com/KANYE-Shen/WHEELTEC/commit/2ca3d0e19e02403756387d5709cf16b8dd1925b9)，不能算代码退版。功能层面确有撤换：RGB8 → JPEG/NV12、临时订阅 → 常驻、独立 DDS 配置 → 统一、双启动 → 用户服务。它们是前向修正；不从 Git 猜测未记录的部署或手工撤销。也不把旧 8766 的连接问题算成当期 8080 的已修故障。

以 `ecd4f7a` 为起点，逐版比较上述 39 条反复修改路径的 Git 文件内容，**没有整文件改回旧版**。其中反复修改的 YAML 按“文件 + 完整键名”统计，列表整体算一个值，排除首次定义和注释。53 个键发生 55 次变化，无一精确恢复旧值。其中仅两个键改了两次，分别是[仿真停车和减速区域](../sim/config/collision_monitor.yaml)的两个多边形：从 `b0830d3` 到 `178992d` 再到 `b6af4d1`，前界分别是 0.180 → 0.225 → 0.195 m 和 0.320 → 0.420 → 0.350 m。它们先扩大、再收窄，没有回到原点。

**55 次中有 47 次集中在 `b6af4d1`**。这笔提交还同时改变了脱困逻辑、部署和界面。仿真与板端同名参数分开计，这不是 47 个独立策略，也不是 47 个 Bug。要判断哪项改变了行为，先拆开核对最终生效的参数，再做单项对照。整笔退回会同时换掉被比较的算法和安全边界。

<a id="rework"></a>
## 4. Git 之前还有 47 次测试现场

可读的本地 colcon 记录中，仿真工作区有 46 次 `test_*`，另一个源码目录有 1 次。按一次调用归类，不按错误行数计；时间沿用日志目录名。它们是开发中间状态，没有逐轮提交号，不能强配给最近一次 commit。

| 结果 | 次数 | 证据、影响与处理 |
| --- | ---: | --- |
| 所运行的包未报错 | 31 | 有的只跑两包或一包，不能写成 31 次全套通过。 |
| 零包 | 3 | 12/22 11:10:05、11:47:51、13:32:38；另有 31 次构建中 13:32:37 也是零包。命令成功退出不代表测到了目标。 |
| 错工作区 | 1 | 15:54:51 探索包 28 项通过，另外两个 C++ 包未构建。这一轮不能并入通过项。 |
| 插件不匹配 | 7 | anyio 找不到 `_pytest.scope` 4 次、launch_testing 的 `path` 参数与 hookspec 不符 2 次、pytest-timeout 缺 `StashKey` 1 次。测试收集先失败，不能据此改探索算法。 |
| 行为断言失败 | 5 | 7 个失败断言，集中在近期行人、通道复查和恢复通行的语义。 |

**最有价值的 5 轮**都在 12/22。14:46:15 暴露“近期位置还是整段往返历史”的区别；16:08:02 期望 RECHECK 实得 WAIT，另有 FRONTIER / COVERAGE 两个用例等待过久；16:09:18 和 16:10:27 又在预期 RECHECK 时得到 COVERAGE；16:11:36 一度通过，16:21:11 预期 WAIT 却得 RECHECK。期间用例名称、预期和总数在变，不能称为同版本随机失败。

这组返工的共同点是**把现在有人、过去有人、目标被暂时屏蔽、值得重新观察混在一个“等”里**。现保留可执行的正反边界：近人 0.89 s 时等待、0.90 s 时重新评估；绕行和穿越分别检查；目标屏蔽过期后才能判结束。状态增加 `wait_cause`，让观察者能区分等待原因和下一步选择。[选择器测试](../src/wheeltec_explore/test/test_esdf_planner.py) · [状态测试](../src/wheeltec_explore/test/test_explorer_node.py)

11 次环境或发现问题与 5 次断言问题需要不同的修法。第一类靠隔离工作区、证明包被执行和控制插件；第二类靠输入、时序边界和失败轨迹。**16/47 不是产品 Bug 率，也不是工时。**

<a id="trials"></a>
## 5. 复测：到了终态，为什么还不能发车

以下为这次整理期间的**新实验**，不是历史 PR 的结果。WSL2 Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress 6.18，ROS 仅本机，独立工作区，无实车。用 [M1](../sim/eval/verify_sim_m1.py) / [M2](../sim/eval/verify_fusion_m2.py) / [M3](../sim/eval/verify_explore_m3.py) / [M4](../sim/eval/verify_e2e_m4.py) 脚本及[几何指标](../sim/eval/metrics.py)。各轮条件和阶段不同，不合并成总体通过率。

### 一条低箱轨迹，比“28 次碰撞”更能解释问题

第四档，固定世界、出生点 (−2, 0)、种子 0、俯仰误差 1.5°、雷达丢束 3%、滑移噪声系数 1.0。建图到时设为 250 s，外部预算 260 s。五轮均以 `time budget` 保存。表中墙距 P95 为厘米；规划为**单次计算均值**和样本数，非全栈延迟。补扫率为 `astra_coverage_ratio`，不同于腿和地杂召回。

| 第四档单轮 | 补扫 / 凝视 | 规划 ms × n | 墙距 P95 | 腿 / 地杂召回 | 鬼影 | 足迹重叠 / 样本 | 先失败在哪 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| [`699419b`](https://github.com/KANYE-Shen/WHEELTEC/commit/699419b93ca074174e15908d702916eb6ecd8def) 原基线 | 82.3% / 9 | 6.146 × 33 | 12.63 | 97.96% / 93.33% | 0% | 28 / 14,850 | 墙距、重叠 |
| 仅将仿真建图全局 padding 还原为 0.085 m | 42.1% / 2 | 4.161 × 222 | 81.99 | 97.96% / 73.33% | 0.4997% | 286 / 14,698 | 墙距、地杂、重叠 |
| [`820495c`](https://github.com/KANYE-Shen/WHEELTEC/commit/820495c742ed6badeb87d94fb0306b93793208de) 脱困改动之前的完整提交 | 74.1% / 5 | 3.430 × 44 | 6.16 | 95.92% / 86.67% | 0.0554% | 0 / 14,672 | 建图分项过，重载第 5 点净空不足 |
| 只允许恢复层放宽附加代价后的候选 | 39.1% / 1 | 5.805 × 335 | 85.40 | 91.84% / 60.00% | 0.3094% | 0 / 14,786 | 凝视、墙距、地杂 |
| 加等待原因记录后再跑 | 67.2% / 10 | 4.980 × 30 | 17.55 | 95.92% / 80.00% | 0% | 0 / 14,780 | 墙距、地杂 |

1. **原基线**在 250.90 s 报 `COMPLETED`。28 个重叠样本连续落在 90.076–90.520 s，同一只 6 cm 低箱 `case_5`；不是 28 起独立事故。181 s 后底盘 x/y 极差约 4.8 / 2.4 mm。高召回和一张已存的图，不能证明避障及时或后段还在推进。
2. **不盲目回滚**。单改 padding 仍重叠，涉及 `case_5` 和 `case_13`；不能解释为“把旧值改回去就好”。退到整个 [`820495c`](https://github.com/KANYE-Shen/WHEELTEC/commit/820495c742ed6badeb87d94fb0306b93793208de) 时，建图分项通过，但原图第 5 个目标 (−1.05, 3.27) m 净空约 0.21 m，要求 >0.24 m，**尚未下发任何点**。这是重载预检失败，不是跑了五个点失败五次。
3. **不把保守等同于成功**。修正覆盖层后的第一轮约在 86.6 s 进入等待，几乎原地到时；加诊断后的下一轮没有重现同样轨迹。固定随机种子不锁定线程和 ROS 消息顺序。各轮不是配对统计，不能断言改动修好或导致了全部碰撞，也不能从下一轮反推上一轮在等谁。

### 同样是低箱，转弯和倒车要分开查

- **前进转向**：原基线的 28 个样本，车身左前角越过 `case_5` 边界的最大距离约 0.184 mm。按平地、记录的 x/y/航向和 1.5° 安装误差，把箱体八角投影到相机光轴。首次重叠前 8 s 至末次重叠，共 505 个位姿，最远角的光轴深度也只有 0.545 m，低于[仿真深度有效下限](../sim/scripts/sim_sensor_adapter.py) 0.60 m。要查更早的观测和[局部体素层](../sim/config/nav2_v2.yaml)是否还保留了它，不能只看最后两秒。8 s 是配置的衰减时间，不是体素实际消失的证据。
- **后退脱困**：单改 padding 那轮分别在 102.00、246.00 s 报 `RECOVERING backup`，102.292、246.202 s 开始与 `case_5`、`case_13` 重叠。两次首次重叠前的 0.25 s 内，位移沿车头方向的投影合计分别约 −36、−24 mm。`178992d` 为避开低障碍禁用了默认后退行为；`b6af4d1` 将后退交给[探索器](../src/wheeltec_explore/wheeltec_explore/explorer_node.py)检查。但后向雷达有限读数最小值 >0.28 m，并不能证明高约 0.161 m 的扫描面下方没有 6–10 cm 低箱。要核对清图、重新观测与后退的先后次序。原基线那次发生在第一次脱困之前，不能都归因于倒车。
- **计分边界**：以上是仿真平面几何，不是撞击强度。用双精度分离轴另算矩形相交，原基线仍是 28 个样本；单改 padding 那轮为 288，对照 OpenCV 的 286，多出的两帧投影重叠均不足 0.0001 mm。保留原计分器和零重叠要求。两种算法均未放行，不能把这些临界帧分拆成事故。

### 第一个目标剩余 0 m，为什么仍然失败？

单独用 [`699419b`](https://github.com/KANYE-Shen/WHEELTEC/commit/699419b93ca074174e15908d702916eb6ecd8def) 保存的那张图检查定位链。**这是诊断，不替换前一轮失败的原图，也不算 M4 通过。** 冷启动可读，五点净空预检通过；PNG 像素与地图相符，PNG 1,890 字节，对照 JSON 93,873 字节。首个目标 (0.32, −0.78, −1.57) 的 `distance_remaining=0.0`，但 Nav2 返回 `FAILED`。末样本世界位置误差约 0.045 m，航向差约 0.795 rad（配置容差 0.12 rad），并有碰撞预测和无进展记录。整段几何重叠 0/8,848。目标 2–5、运动中急停及后续快照没有执行。

[M4 原工单](work_orders/M4_stage2_navigation_and_web_ui.md)要求真值误差 <0.15 m，原脚本仅查地图 TF。现同时算 TF 与独立世界误差；测试覆盖 TF 恰好为 0、世界仍差 0.20 m，以及缺少同期真值的情形。估计位姿不能给自己打分。

### 其他档位和退出链

- **M1 传感器**：四档均完成并正常退出。每档约 12 s，深度成对帧数为 182、182、181、182。它只验证输入与 TF。
- **M2 融合**：第一档可观测的 4 条细腿，融合 4/4 对雷达 2/4；第二档 7 个地杂，融合 7/7 对雷达 0/7，但足迹重叠 **21/2,507**。首末重叠姿态在 38.528 和 38.882 s，均与 10 cm 低箱 `case_6` 相交。第三档鬼影 0.274%，未掩膜 0.986%。三轮清场都升级到 SIGKILL，不能记为整轮通过。
- **M2 第二档独立重跑**：首轮只留下首末姿态，不能还原中间过程。补上轨迹保存和分段日志后，7/7 对 0/7 再现。旋转期间 `case_6` 连续重叠 **24/2,477**（37.938–38.336 s），随后最后一个导航动作返回成功，清场仍需强杀。保留两次结果，不以新轨迹代替首轮。
- **M3 第一、二档**：93.8 / 92.3 s 巡检结束，补扫 96.3% / 95.2%，墙距 P95 为 2.98 / 3.18 cm，重叠 0/5,219 与 0/5,411。两次**分数**通过，但清场时出现子进程 SIGKILL。
- **M3 第三档**：首轮 `collision_monitor` 失去心跳 4,000 ms，生命周期管理器进入恢复，Nav2 容器随后以 −11 退出。此后反复凝视不能直接归为选点器故障。增加退出检查后复测，170.7 s 到时，近人等待后可再次选点，零重叠（9,498 样本），但墙距 8.68 cm 超过 8 cm，清场强杀再次被捕获。
- **退出反例**：上述五轮第四档也都在清场时发现嵌套强杀。Humble `rclcpp_components` 16.0.21 下，用同一 Talker 做无运动对照：空 isolated 容器约 0.114 s 退出，加载组件后 4 s 仍未退出；先卸载再关约 0.114 s。mt 加载组件约 0.115 s，但完整栈换成 mt 或尝试不同卸载顺序又出现 −11。保留原架构，不用替换执行器掩盖故障。最小试验缩小了定位范围，尚不能把所有异常归给同一依赖。

<a id="rules"></a>
## 6. 以后在哪一步拦住它

对应改动：[启动与仲裁](https://github.com/KANYE-Shen/WHEELTEC/commit/965200b537654e6d4a32e4bbd1d05a93d59d2edc) · [探索与恢复](https://github.com/KANYE-Shen/WHEELTEC/commit/6e5b1ea1cb918765ed608d5f2bfc01c1e3bae2f9) · [仿真判据](https://github.com/KANYE-Shen/WHEELTEC/commit/f810ee630c4e18350fbc970c8bc83b0b47d91d5e) · [网页反馈](https://github.com/KANYE-Shen/WHEELTEC/commit/68d89c4476cbf018972a6f0c7ab1936e12ee27c2) · [离线检查](https://github.com/KANYE-Shen/WHEELTEC/commit/e064951b4ddf4dc03194b863d7351e483c4a74e0)。

| 共性根因 | 已经改变的行为 | 防回归入口 |
| --- | --- | --- |
| 用开发机条件代替目标环境 | 所有 overlay 加载后再钉 ROS 本地通信；实车即使未启用或缺少 BPU 包也能装配压缩预览；测试用户服务迁移、角色锁、缺原生 mux / STVL 的路径。 | [运行时](../robot/tests/test_runtime.py) · [板端与仿真配置](../robot/tests/test_robot_configs.py) |
| 把历史状态当成新命令或新观测 | 备用 mux 在急停时清除两路缓存，锁定期间丢弃输入，解锁后要有新指令。过期 TF、空扫描和缺少 JPEG 首尾标记的帧不再刷新就绪状态；不把动作接口可见写成全栈就绪。 | [仲裁](../robot/scripts/twist_mux_fallback.py) · [后端](../web/backend/test_backend.py) |
| 所有权不明时靠扩大清理范围救场 | 启动按工作区和角色互斥，Web 只管理自己启动的进程组，组长已死但仍有子进程时拒绝重启和改钟。探测到设备占用时停止而非强夺。 | [启动环境](../robot/scripts/ros_env.sh) · [服务安装](../robot/scripts/install_user_service.sh) · [桥接器](../web/backend/bridge.py) |
| 恢复层混淆真实障碍与策略代价 | 恢复时仅放宽额外行人代价，不消除底图未知或占据；区分近人、绕行、穿越、临时屏蔽四类等待。停止原因与保存路径一起保留。 | [探索器](../src/wheeltec_explore/wheeltec_explore/explorer_node.py) · [规划回归](../src/wheeltec_explore/test/) |
| 把命令发出、受理、完成混为一件事 | 清图等服务确认，拒绝迟到的旧 PNG；探索或保存时拒绝切模式；内置重载要求四文件非空；网页显示“时间已到”而非自动报成功。 | [Web 协议测试](../web/frontend/test/) · [地图和切栈测试](../web/backend/test_backend.py) |
| 只查外层返回码或中间指标 | 按包核验非空测试结果，前端核对构建产物；M1–M4 在清场后查子进程，M4 检查真实目标误差。离线 CI 与仿真、实车结论分开。 | [检查脚本](../tools/check.sh) · [Actions](../.github/workflows/regression.yml) · [退出检查](../sim/eval/test_launch_health.py) · [真值测试](../sim/eval/test_metrics.py) |

[项目规则](../AGENTS.md)要求有失败样例、有相反边界、有相同条件下的对照。开发者按[工作流](DEVELOPER_WORKFLOW.md)执行。本次干净工作区的 colcon 报告为 47 项、0 失败、0 跳过；另有 79 项 pytest 和前端协议回归。colcon 数字含 CTest 包装记录，不与 pytest 相加宣称独立场景数。

**下一步先分开复现转弯、原地旋转与后退，再改安全参数。** [评分器](../sim/eval/metrics.py)现按物体打印连续重叠段，保留原始样本下标。针对 `case_5`、`case_6` 和 `case_13`，从最后一次有效观测前开始，对齐深度、实时点云、局部代价、清图请求及完成时间、车身扫过的区域、碰撞监测输入输出和真实位姿。先分辨观测缺口、更新延迟和转向或倒车净空不足。并行的独立问题是空闲与满载容器的退出。修正后仍须按同一张图跑完冷启动、五点、运动中急停和干净退出，不能靠换地图、改点击点或放宽阈值过关。
