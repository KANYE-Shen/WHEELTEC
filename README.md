# WHEELTEC v2 — RDK X5 全自动多模态建图与点选导航系统

面向 **WHEELTEC `mini_4wd` + D-Robotics RDK X5 + `ls_N10Plus` 2D 雷达 + Orbbec Astra Pro 深度相机** 的极简高效 ROS 2 Humble 架构，专为**杂乱、含细椅子腿、地面散落实验器材且有人持续走动**的极端实验室场景设计。

> 历史 6.2Sol 完整版本已封存于 Git Tag `archive/legacy-6.2sol`。当前分支 `refactor/v2-clean` 为全面瘦身重构版。

## 核心特性

- **Stage 1 从头全自动建图与优化**：ESDF 向量化极速前沿探索（<15 ms）+ Astra Pro 黄金视距凝视/弧线视差主动观测 + 静/动分离双层融合（RDK X5 10 TOPS BPU 实时剔除走动行人鬼影，保留细椅子腿与低矮地面实验器材且防雷达射线擦除）。
- **Stage 2 一键切换定位与网页点选导航**：加载融合优化 2D 地图与 `.posegraph`（含向量化自动全局重定位），浏览器单击/拖拽地图即下发 Nav2 导航目标并实时显示路径与动态避障。
- **>300% 系统性能提升**：Composable C++ 零拷贝容器 + `twist_mux` & `collision_monitor` 极简安全链 + Astra 2D 深度图空间滤波 + 单 WebSocket 二进制 PNG 差分地图。
- **4 级渐进仿真先验验证**：在 WSL2 Gazebo Fortress 6.18 中先通过 Tier 1（细椅子腿）→ Tier 2（地面器材与窄道）→ Tier 3（动态走动行人）→ Tier 4（极端混沌 Stage 1→Stage 2 全闭环）后，再部署实车。

## 文档索引

- 架构与 ROS 2 契约：[ARCHITECTURE.md](ARCHITECTURE.md)
- 实车 SSH 摸底硬件与资产档案：[docs/robot_inventory.md](docs/robot_inventory.md)
- Agent 工程守则：[AGENTS.md](AGENTS.md)
- 施工任务单：[docs/work_orders/](docs/work_orders/)
