# Unitree G1 导览讲解机器人 — 项目架构文档

> 基于入口脚本 `scripts/run_robot_navigation.sh` 的全项目架构分析。

---

## 一、项目概述

本项目是基于宇树 Unitree G1 人形机器人二次开发的**3D SLAM 建图 + 2D 导航 + 语音交互 + 运动控制**集成系统，用于语音导览讲解机器人场景。

核心能力：
- **3D SLAM**：基于 FAST-LIO2 的激光-惯性里程计与建图
- **重定位**：基于双重 ICP（粗匹配+精匹配）的全局重定位
- **2D 导航**：A\* 全局规划器 + TEB 局部规划器
- **机器人控制**：集成 Unitree SDK，通过 DDS 通信下发运动指令
- **应用层**：语音助手 + 信号导航服务 + 巡航模式

---

## 二、入口脚本：`run_robot_navigation.sh`

[scripts/run_robot_navigation.sh](file:///home/unitree/Unitree_G1_Navigation/scripts/run_robot_navigation.sh) 是导航系统的启动入口，执行流程如下：

```
┌─────────────────────────────────────────────────┐
│ 1. 设置环境变量                                   │
│    ROS_MASTER_URI, ROS_IP, PYTHONPATH           │
├─────────────────────────────────────────────────┤
│ 2. source ROS noetic + G1Nav2D workspace         │
├─────────────────────────────────────────────────┤
│ 3. 启动 navigation.launch (rviz:=false)          │
│    → 导航定位全栈节点                              │
├─────────────────────────────────────────────────┤
│ 4. 等待 ROS master 就绪 (最多 30s)                │
├─────────────────────────────────────────────────┤
│ 5. 启动 g1_control.py (G1 机器人运动控制桥接)      │
│    → 订阅 /cmd_vel → Unitree LocoClient.Move()   │
└─────────────────────────────────────────────────┘
```

**关键环境变量：**
| 变量 | 默认值 | 说明 |
|------|--------|------|
| `ROBOT_IP` | `192.168.1.103` | 机器人端 ROS master IP |
| `ROS_MASTER_PORT` | `11311` | ROS master 端口 |
| `NETWORK_INTERFACE` | `eth0` | 网络接口（可通过命令行参数指定） |

---

## 三、目录结构总览

```
Unitree_G1_Navigation/
├── scripts/                          # 启动脚本集合
│   ├── run_robot_navigation.sh       # ★ 导航系统入口
│   ├── run_local_rviz.sh             # 本地 Rviz 可视化
│   ├── all.sh / begin.sh / sdk.sh    # 其他辅助脚本
│   └── ...
├── G1Nav2D/                          # ★ ROS 导航工作空间
│   ├── src/                          # 源码
│   │   ├── fastlio2/                 # FAST-LIO2 SLAM + 定位
│   │   ├── movebase/                 # xju_pnc: move_base 封装
│   │   ├── velocity_smoother_ema/    # 速度平滑滤波器
│   │   ├── pointcloud_to_laserscan/  # 点云转激光扫描
│   │   ├── tool/                     # 工具集 (坐标变换/滤波/示教)
│   │   ├── ros_map_edit/             # 地图编辑 + 位姿管理 + 信号导航
│   │   ├── geometry2/                # TF2 库
│   │   ├── libg2o/                   # 图优化库
│   │   ├── navigation/               # AMCL 等导航组件
│   │   ├── octomap_*/                # OctoMap 3D 地图
│   │   └── teb_local_planner/        # TEB 局部规划器
│   ├── build/                        # CMake 构建目录
│   ├── devel/                        # ROS devel 空间
│   └── client/                       # HTTP 客户端
│       ├── DogControllerSDK.py       # 机器人 HTTP API SDK
│       ├── YgClient.py               # 替代 cmd_vel 控制器
│       └── clientTrue.html           # Web 控制界面
├── unitree_sdk2_python/              # Unitree G1 Python SDK
│   └── example/g1/high_level/
│       └── g1_control.py             # ★ ROS→G1 运动控制桥接
├── Livox-SDK2/                       # 览沃 LiDAR SDK
└── reference/                        # 项目文档
```

---

## 四、系统架构：分层详解

### 4.1 完整数据流

```
┌─────────────────────────────────────────────────────────────────────┐
│                     Livox MID-360 激光雷达                            │
│                         (硬件层)                                      │
└───────────────────────────┬─────────────────────────────────────────┘
                            │ UDP 点云数据
                            ▼
┌─────────────────────────────────────────────────────────────────────┐
│                 livox_ros_driver2                                    │
│        （激光雷达 ROS 驱动 → /livox/lidar, /livox/imu）               │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼
┌─────────────────────────────────────────────────────────────────────┐
│                    定位层 (fastlio2)                                  │
│  ┌─────────────────┐    ┌─────────────────────────┐                  │
│  │  LIO Builder     │    │  ICP Localizer          │                  │
│  │  (激光惯性里程计) │    │  (全局重定位 + 回环)     │                  │
│  │  频率: ~30Hz     │    │  频率: ~1Hz              │                  │
│  └────────┬────────┘    └───────────┬─────────────┘                  │
│           │ local_odom               │ global_pose                   │
│           └──────────┬───────────────┘                               │
│                      ▼                                               │
│              /slam_odom (里程计) + /tf (map→body→base_link)          │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼
┌─────────────────────────────────────────────────────────────────────┐
│                    感知处理层                                         │
│  ┌──────────────────────┐   ┌──────────────────────────────┐        │
│  │ body2any_pointcloud   │   │ pointcloud_to_laserscan      │        │
│  │ (坐标系转换)          │   │ (3D点云 → 2D激光扫描)        │        │
│  │ /velodyne_points      │   │ /base_link_cloud → /scan     │        │
│  │ → /base_link_cloud    │   │                              │        │
│  └──────────────────────┘   └──────────────────────────────┘        │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼
┌─────────────────────────────────────────────────────────────────────┐
│                    导航层 (move_base + xju_pnc)                       │
│  ┌─────────────────────┐   ┌────────────────────────────┐           │
│  │ GlobalPlanner (A*)   │   │ TebLocalPlannerROS (TEB)   │           │
│  │ 全局路径规划          │   │ 局部轨迹优化               │           │
│  │ frequency: 2Hz       │   │ frequency: 2Hz             │           │
│  └─────────────────────┘   └──────────────┬─────────────┘           │
│                                           │                          │
│                                    /cmd_vel_raw                      │
└───────────────────────────────────────────┬─────────────────────────┘
                                            │
                                            ▼
┌─────────────────────────────────────────────────────────────────────┐
│              速度平滑层 (velocity_smoother_ema)                       │
│           EMA 指数移动平均滤波 → /cmd_vel                              │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼
┌─────────────────────────────────────────────────────────────────────┐
│              机器人控制桥接 (g1_control.py)                            │
│  订阅 /cmd_vel → Unitree SDK LocoClient.Move(vx, vy, wz)             │
│              DDS 通信 → G1 机器人执行运动                              │
└─────────────────────────────────────────────────────────────────────┘
```

### 4.2 各模块详解

#### 4.2.1 启动入口 `navigation.launch`

文件：[G1Nav2D/src/fastlio2/launch/navigation.launch](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/launch/navigation.launch)

该 launch 文件按顺序启动以下节点：

| 序号 | 节点 | 功能 |
|------|------|------|
| 1 | `static_transform_publisher` | 发布 `body` → `base_link` 的静态 TF 变换 |
| 2 | `livox_ros_driver2` | MID-360 激光雷达 ROS 驱动 |
| 3 | `localizer_node` | FAST-LIO2 定位节点（LIO + ICP） |
| 4 | `slam_reloc` | SLAM 重定位服务（Python 脚本） |
| 5 | `gridmap_load` | 加载 2D 栅格地图（`/home/unitree/hri.yaml`） |
| 6 | `downsample_pointcloud` | 加载并下采样地面点云（PCD → 体素滤波） |
| 7 | `move_base` (xju_pnc) | 导航栈（全局/局部规划器 + 代价地图） |
| 8 | `pointcloud_to_laserscan` | 3D 点云 → 2D 激光扫描 |
| 9 | `body2any_pointcloud` | 坐标系点云转换 |
| 10 | `velocity_smoother_ema` | 速度命令平滑滤波 |
| 11 | `save_pose` | 位姿保存 |
| 12 | `signal_pose_nav_service` | 信号导航服务 |
| 13 | `rviz` | 可视化（仅在 `rviz:=true` 时启动） |

#### 4.2.2 FAST-LIO2 定位系统

核心源码：[G1Nav2D/src/fastlio2/src/localizer_node.cpp](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/src/localizer_node.cpp)

**架构：双线程设计**

```
主线程 (LocalizerROS):
  ├── 初始化 LIO Builder (激光惯性里程计)
  ├── 初始化 ICP Localizer (全局定位)
  ├── 启动 LocalizerThread (ICP 线程)
  └── 循环: 接收 IMU/LiDAR → LIO → 发布 /slam_odom, /tf

ICP 线程 (LocalizerThread):
  └── 循环: 当前点云 × 预建地图 → ICP 匹配 → 修正全局位姿
```

**关键组件：**
- **LIO Builder** ([lio_builder.cpp](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/src/lio_builder/lio_builder.cpp))：基于 FAST-LIO2 的紧耦合激光-惯性里程计，输出高频局部里程计
- **ICP Localizer** ([icp_localizer.cpp](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/src/localizer/icp_localizer.cpp))：双重 ICP（粗分辨率 + 精分辨率）与预建 3D 点云地图匹配，实现全局重定位
- **ikd-Tree**：增量 KD 树数据结构，用于高效点云管理

**配置文件**：[localize.yaml](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/config/localize.yaml)

```yaml
map_frame: map          # 全局坐标系
local_frame: local      # 局部里程计坐标系
body_frame: body        # 机器人机体坐标系
local_rate: 30.0        # LIO 频率
loop_rate: 1.0          # ICP 回环检测频率

lio_builder:
  det_range: 100.0      # 检测范围
  cube_len: 500.0       # 地图立方体边长
  resolution: 0.2       # 体素分辨率
  align_gravity: true   # 重力对齐

localizer:
  rough_resolution: 0.5 # ICP 粗匹配分辨率
  refine_resolution: 0.2 # ICP 精匹配分辨率
  thresh: 0.15          # 匹配阈值
```

**坐标系关系：**
```
map (全局地图) ──ICP修正──→ body (机体/LiDAR) ──static_tf──→ base_link (机器人基座)
```

#### 4.2.3 建图系统（离线）

文件：[mapping.launch](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/launch/mapping.launch)

用于预先建立 3D 点云地图，核心节点 `map_builder_node`（[map_builder_node.cpp](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/src/map_builder_node.cpp)）：
- 使用 GTSAM 进行位姿图优化
- 支持回环检测
- 保存为 PCD 格式点云
- 同时生成 OctoMap 3D 占据地图

#### 4.2.4 SLAM 重定位

文件：[slam_reloc.py](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/scripts/slam_reloc.py)

监听 RViz 的 `/initialpose` 话题，调用 `/slam_reloc` 服务实现手动重定位。

#### 4.2.5 导航系统 (move_base)

文件：[move_base.launch](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/movebase/launch/move_base.launch)

**核心配置：**
| 参数 | 值 | 说明 |
|------|------|------|
| `base_global_planner` | `global_planner/GlobalPlanner` | A\* 全局路径规划器 |
| `base_local_planner` | `teb_local_planner/TebLocalPlannerROS` | TEB 局部轨迹优化 |
| `controller_frequency` | 2.0 Hz | 控制频率 |
| `planner_frequency` | 2.0 Hz | 规划频率 |
| `cmd_vel_topic` | `/cmd_vel_raw` | 原始速度输出（经平滑后使用） |
| `odom_topic` | `slam_odom` | 里程计来源 |
| `recovery_behaviors` | `clear_costmap` + `rotate_recovery` | 恢复行为 |

**TEB 局部规划器参数**（[teb_local_planner_params.yaml](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/movebase/param/teb_local_planner_params.yaml)）：
| 参数 | 值 | 说明 |
|------|------|------|
| `max_vel_x` | 0.3 m/s | 最大前向线速度 |
| `max_vel_y` | 0.0 m/s | 禁止侧向移动（双足约束） |
| `max_vel_theta` | 0.3 rad/s | 最大角速度 |
| `acc_lim_x` | 0.1 m/s² | 线加速度限制 |
| `acc_lim_theta` | 0.2 rad/s² | 角加速度限制 |
| `footprint_model` | circular, radius=0.25 | 圆形底盘模型 |
| `xy_goal_tolerance` | 0.25 m | 目标位置容差 |
| `yaw_goal_tolerance` | 0.55 rad | 目标姿态容差 |
| `min_obstacle_dist` | 0.12 m | 最小障碍物距离 |

**代价地图**（[costmap_params.yaml](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/movebase/param/costmap_params.yaml)）：
- **全局代价地图**：静态层（2D 地图）+ 障碍物层（3D 点云 + 2D 激光）+ 膨胀层
- **局部代价地图**：障碍物层 + 膨胀层
- 传感器源：`base_link_cloud`（3D 点云）+ `scan`（2D 激光扫描）
- 底盘轮廓：六边形多边形

**costmap_clear 节点**（[costmap_clear.cpp](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/movebase/src/costmap_clear.cpp)）：当接收到 `/initialpose` 时自动清除代价地图。

#### 4.2.6 感知处理工具

**velocity_smoother_ema**（[velocity_smoother_ema.launch](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/velocity_smoother_ema/launch/velocity_smoother_ema.launch)）：
- 对 move_base 输出的 `/cmd_vel_raw` 进行指数移动平均（EMA）平滑
- 配置（[smoother.yaml](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/velocity_smoother_ema/param/smoother.yaml)）：`alpha_v=0.3, alpha_w=0.3, 频率=20Hz`
- 输出：`/cmd_vel`（最终发给 G1 的速度指令）

**pointcloud_to_laserscan**（[point_to_scan.launch](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/pointcloud_to_laserscan/launch/point_to_scan.launch)）：
- 将 `/base_link_cloud` 3D 点云转为 2D 激光扫描 `/scan`
- 高度截取：`min_height=-1m, max_height=0.15m`
- 用于 2D 代价地图的障碍物感知

**tool 工具集**：
- `body2any_pointcloud`：点云坐标系变换（`body` → `base_link`）
- `downsample_pointcloud`：PCD 地图体素下采样

#### 4.2.7 机器人控制桥接：g1_control.py

文件：[unitree_sdk2_python/example/g1/high_level/g1_control.py](file:///home/unitree/Unitree_G1_Navigation/unitree_sdk2_python/example/g1/high_level/g1_control.py)

核心职责：ROS 导航指令 → Unitree G1 机器人运动控制

**订阅话题：**
| 话题 | 类型 | 用途 |
|------|------|------|
| `/cmd_vel` | `Twist` | 速度指令（来自平滑后输出） |
| `/move_base/GlobalPlanner/plan` | `Path` | 全局路径 |
| `/move_base/current_goal` | `PoseStamped` | 当前导航目标 |
| `/move_base_simple/goal` | `PoseStamped` | 用户设定导航目标 |

**核心逻辑：**
```
流程图:
┌─────────────────────────────────────────────────────┐
│              收到 cmd_vel                            │
│                  │                                   │
│      ┌───────────▼────────────┐                      │
│      │ 是否已达目标阈值?      │──是──→ Stop + Cancel  │
│      │ (xy≤0.25m, yaw≤0.55rad)│        move_base     │
│      └───────────┬────────────┘                      │
│                  │否                                  │
│      ┌───────────▼────────────┐                      │
│      │ cmd_vel 是否全零?      │──是──→ Stop           │
│      └───────────┬────────────┘                      │
│                  │否                                  │
│      ┌───────────▼────────────┐                      │
│      │ can_move 标志是否允许? │──否──→ 忽略           │
│      └───────────┬────────────┘                      │
│                  │是                                  │
│      ┌───────────▼────────────┐                      │
│      │ LocoClient.Move(vx,vy,wz)                     │
│      │ → DDS 发送给 G1 机器人  │                      │
│      └────────────────────────┘                      │
└─────────────────────────────────────────────────────┘
```

**安全机制：**
- **目标到达检测**：通过 TF 查询当前位姿与目标位姿的偏差
- **空路径保护**：全局路径为空时不响应 cmd_vel
- **can_move 标志**：必须同时收到目标位姿和有效路径才允许运动
- **超小速度过滤**：极小速度指令被视为停止

#### 4.2.8 应用层：信号导航服务

文件：[signal_pose_nav_service.py](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/ros_map_edit/scripts/signal_pose_nav_service.py)

提供基于信号的导航服务，支持预定义位姿巡航：

**接口：**
| 接口 | 类型 | 说明 |
|------|------|------|
| `/signal_pose_nav_service` | ROS Service | 信号导航服务调用 |
| `/signal_pose_nav` | Topic (Int32) | 信号导航话题触发 |

**信号定义：**
| Signal | 行为 |
|--------|------|
| 0 | 导航到位姿 8 → 等待 5s → 回到位姿 0 → 恢复巡航 |
| 1 | 导航到位姿 1 → 位姿 5 → 位姿 6 → 恢复巡航 |
| 2 | 开启自动巡航（位姿 0 ↔ 位姿 6 往返） |
| 3 | 关闭巡航 |

**位姿管理**：[save_pose.py](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/ros_map_edit/scripts/save_pose.py)
- 将当前机器人位姿保存到 JSON 文件（`hri_point.json`）
- 支持固定槽位管理（最多 10 个位姿）
- 通过 `/save_pose` 服务或 `/save_pose_index` 话题保存

---

## 五、离线阶段：建图流程

建图模式使用 [mapping.launch](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/launch/mapping.launch)：

```bash
roslaunch fastlio mapping.launch
```

```
livox_ros_driver2 → /livox/lidar, /livox/imu
        │
        ▼
map_builder_node
├── LIO Builder → 局部里程计
├── GTSAM 位姿图优化 → 回环检测与修正
├── OctoMap 3D 占据地图
└── 保存 PCD 点云地图
```

**产出物：**
- `G1Nav2D/src/fastlio2/PCD/map.pcd` — 完整 3D 点云地图（定位用）
- `G1Nav2D/src/fastlio2/PCD/ground_map.pcd` — 地面点云（下采样后加载到导航）
- `/home/unitree/hri.yaml` — 2D 栅格地图（导航用）

---

## 六、在线阶段：导航定位流程

```
启动 run_robot_navigation.sh
        │
        ▼
┌───────────────────────────────────────────┐
│  navigation.launch (rviz:=false)          │
│  ├── LiDAR 驱动                            │
│  ├── FAST-LIO2 定位 (LIO + ICP)            │
│  ├── 加载预建 2D/3D 地图                    │
│  ├── move_base 导航栈                       │
│  ├── 感知处理 (点云转激光)                   │
│  ├── 速度平滑                               │
│  └── 位姿管理 + 信号导航                     │
└───────────────────────────────────────────┘
        │
        ▼ (等待 ROS master)
┌───────────────────────────────────────────┐
│  g1_control.py                             │
│  ├── 订阅 /cmd_vel                          │
│  ├── 安全检测 (目标到达/路径有效)            │
│  └── Unitree DDS → G1 机器人运动            │
└───────────────────────────────────────────┘
```

---

## 七、客户端层

[G1Nav2D/client/](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/client/) 目录提供 HTTP 客户端：

- **DogControllerSDK.py**：机器人 HTTP API 封装，支持连接、移动、动作、步态切换等
- **YgClient.py**：替代 cmd_vel 控制器，通过 HTTP API 桥接 ROS cmd_vel 到机器人
- **clientTrue.html**：Web 控制面板

---

## 八、依赖关系

```
系统层:
  Ubuntu 20.04 + ROS Noetic

核心依赖库:
  Eigen3, PCL, Open3D, GTSAM, g2o

硬件驱动:
  Livox-SDK2 (MID-360 LiDAR)
  Unitree SDK2 Python (G1 机器人 DDS 通信)

ROS 包:
  move_base, global_planner, teb_local_planner
  map_server, amcl, costmap_2d
  tf2, tf2_ros
  pointcloud_to_laserscan
  octomap_server, octomap_ros
```

---

## 九、脚本索引

| 脚本 | 用途 |
|------|------|
| [run_robot_navigation.sh](file:///home/unitree/Unitree_G1_Navigation/scripts/run_robot_navigation.sh) | **导航系统主入口** |
| [run_local_rviz.sh](file:///home/unitree/Unitree_G1_Navigation/scripts/run_local_rviz.sh) | 本地 Rviz 可视化 |
| [all.sh](file:///home/unitree/Unitree_G1_Navigation/scripts/all.sh) | 全功能启动 |
| [begin.sh](file:///home/unitree/Unitree_G1_Navigation/scripts/begin.sh) | 基础功能启动 |
| [sdk.sh](file:///home/unitree/Unitree_G1_Navigation/scripts/sdk.sh) | SDK 相关启动 |
| [navigation.sh](file:///home/unitree/Unitree_G1_Navigation/scripts/navigation.sh) | 导航启动 |
| [point1.sh](file:///home/unitree/Unitree_G1_Navigation/scripts/point1.sh) | 导航至预置点 |

---

## 十、关键文件路径速查

| 文件 | 路径 |
|------|------|
| 导航入口脚本 | [scripts/run_robot_navigation.sh](file:///home/unitree/Unitree_G1_Navigation/scripts/run_robot_navigation.sh) |
| 导航 launch | [G1Nav2D/src/fastlio2/launch/navigation.launch](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/launch/navigation.launch) |
| 建图 launch | [G1Nav2D/src/fastlio2/launch/mapping.launch](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/launch/mapping.launch) |
| 定位配置 | [G1Nav2D/src/fastlio2/config/localize.yaml](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/config/localize.yaml) |
| 定位节点 | [G1Nav2D/src/fastlio2/src/localizer_node.cpp](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/src/localizer_node.cpp) |
| 建图节点 | [G1Nav2D/src/fastlio2/src/map_builder_node.cpp](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/src/map_builder_node.cpp) |
| 重定位脚本 | [G1Nav2D/src/fastlio2/scripts/slam_reloc.py](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/fastlio2/scripts/slam_reloc.py) |
| G1 控制桥接 | [unitree_sdk2_python/example/g1/high_level/g1_control.py](file:///home/unitree/Unitree_G1_Navigation/unitree_sdk2_python/example/g1/high_level/g1_control.py) |
| move_base launch | [G1Nav2D/src/movebase/launch/move_base.launch](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/movebase/launch/move_base.launch) |
| TEB 规划器参数 | [G1Nav2D/src/movebase/param/teb_local_planner_params.yaml](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/movebase/param/teb_local_planner_params.yaml) |
| 代价地图参数 | [G1Nav2D/src/movebase/param/costmap_params.yaml](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/movebase/param/costmap_params.yaml) |
| 速度平滑配置 | [G1Nav2D/src/velocity_smoother_ema/param/smoother.yaml](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/velocity_smoother_ema/param/smoother.yaml) |
| 信号导航服务 | [G1Nav2D/src/ros_map_edit/scripts/signal_pose_nav_service.py](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/ros_map_edit/scripts/signal_pose_nav_service.py) |
| 位姿保存 | [G1Nav2D/src/ros_map_edit/scripts/save_pose.py](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/ros_map_edit/scripts/save_pose.py) |
| 代价地图清除 | [G1Nav2D/src/movebase/src/costmap_clear.cpp](file:///home/unitree/Unitree_G1_Navigation/G1Nav2D/src/movebase/src/costmap_clear.cpp) |