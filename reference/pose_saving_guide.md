# 位姿保存功能指南

> Unitree G1 导览讲解机器人 - 点位标定与保存

---

## 一、功能概述

位姿保存功能用于**将机器人当前位置保存到指定索引槽位**（0-9），保存的点位可用于：
- 巡航路径规划
- 信号任务目标点
- 讲解点标记

**核心组件**：
| 组件 | 作用 |
|------|------|
| `pose_saver` 节点 | 监听 `/save_pose_index` 话题，保存位姿 |
| `/save_pose_index` 话题 | 发布保存指令（目标槽位索引） |
| `/saved_poses_markers` 话题 | 发布已保存点位的可视化标记 |
| `run_local_rviz.sh` | 本地 RViz 可视化脚本，辅助点位选择 |

---

## 二、位姿保存流程

### 2.1 流程架构

```
┌─────────────────────────────────────────────────────────────┐
│                    启动导航系统                              │
│   ./scripts/run_robot_navigation.sh eth1                    │
│           │                                                 │
│           ▼                                                 │
│   ┌─────────────────────┐                                  │
│   │  pose_saver 节点启动 │                                  │
│   └──────────┬──────────┘                                  │
│              │                                              │
│              ▼                                              │
│   ┌─────────────────────┐    ┌─────────────────────┐       │
│   │  方式A: 自动保存     │    │  方式B: 手动选择     │       │
│   │  (直接发布话题)      │    │  (RViz 可视化)      │       │
│   └──────────┬──────────┘    └──────────┬──────────┘       │
│              │                          │                   │
│              └──────────┬───────────────┘                   │
│                         ▼                                   │
│              ┌─────────────────────┐                        │
│              │ 保存到指定槽位(0-9) │                        │
│              └──────────┬──────────┘                        │
│                         ▼                                   │
│              ┌─────────────────────┐                        │
│              │ 更新 hri_point.json │                        │
│              │ 发布可视化标记       │                        │
│              └─────────────────────┘                        │
└─────────────────────────────────────────────────────────────┘
```

---

## 三、方式A：直接保存当前位姿

> **核心原理**：先将机器人移动到目标位置（可通过遥控或自动导航），然后执行保存命令，系统会记录机器人**当前所在位置**的位姿到指定槽位。

### 3.1 操作步骤

1. **启动导航（终端1）**
```bash
cd /home/unitree/Unitree_G1_Navigation
./scripts/run_robot_navigation.sh eth1
```
> **说明**：启动时自动启动 `pose_saver` 节点。

2. **移动机器人到目标位置**
   - 通过遥控器手动控制机器人移动到目标点
   - 或通过自动导航方式到达目标位置

3. **发布保存指令（终端2）**
```bash
cd /home/unitree/Unitree_G1_Navigation
source /opt/ros/noetic/setup.bash
source G1Nav2D/devel/setup.bash
export ROS_MASTER_URI=http://192.168.1.103:11311
export ROS_IP=192.168.1.103
unset ROS_HOSTNAME

# 将机器人当前所在位置保存到槽位3
rostopic pub /save_pose_index std_msgs/Int32 "data: 3"
```

### 3.3 完整示例

```bash
# 保存巡航起点到槽位0
rostopic pub /save_pose_index std_msgs/Int32 "data: 0"

# 保存巡航终点到槽位6
rostopic pub /save_pose_index std_msgs/Int32 "data: 6"

# 保存讲解点A到槽位1
rostopic pub /save_pose_index std_msgs/Int32 "data: 1"

# 保存讲解点B到槽位5
rostopic pub /save_pose_index std_msgs/Int32 "data: 5"

# 保存讲解点C到槽位8
rostopic pub /save_pose_index std_msgs/Int32 "data: 8"
```

---

## 四、方式B：RViz 可视化选择位姿

### 4.1 启动导航（终端1）

```bash
cd /home/unitree/Unitree_G1_Navigation
./scripts/run_robot_navigation.sh eth1
```

### 4.2 启动本地 RViz（终端2）

```bash
cd /home/unitree/Unitree_G1_Navigation

# 方式1：自动检测本地IP
./scripts/run_local_rviz.sh

# 方式2：手动指定本地IP
./scripts/run_local_rviz.sh 192.168.1.xxx

# 方式3：环境变量指定
LOCAL_IP=192.168.1.xxx ./scripts/run_local_rviz.sh
```

### 4.3 RViz 使用步骤

1. **查看实时地图**：RViz 会显示激光雷达扫描的环境地图
2. **观察机器人位置**：红色箭头表示机器人当前位置和朝向
3. **移动机器人到目标点**：通过遥控或自动导航移动机器人
4. **发布保存指令**：在终端中使用 `rostopic pub` 保存当前位姿

### 4.4 RViz 配置说明

`run_local_rviz.sh` 使用的配置文件：
- **路径**：`G1Nav2D/src/fastlio2/rviz/localize.rviz`
- **显示内容**：
  - 激光雷达点云
  - 地图栅格
  - 机器人模型
  - 已保存点位标记（`/saved_poses_markers`）

---

## 五、参数说明

| 参数 | 值范围 | 说明 |
|------|--------|------|
| **槽位索引** | 0-9 | 共10个槽位，用于存储不同点位 |
| **话题名称** | `/save_pose_index` | 位姿保存指令话题 |
| **消息类型** | `std_msgs/Int32` | 整数类型，表示目标槽位 |
| **ROS_MASTER_URI** | `http://192.168.1.103:11311` | 机器人端 ROS Master 地址 |

---

## 六、常用检查命令

```bash
# 查看话题信息
rostopic info /save_pose_index

# 查看已保存的点位标记（可视化数据）
rostopic echo /saved_poses_markers

# 查看话题列表，确认 pose_saver 节点已启动
rostopic list | grep save

# 查看节点状态
rosnode list | grep pose_saver
```

---

## 七、点位配置与导航系统关联

### 7.1 必需点位清单

| 槽位ID | 用途 | 对应导航配置 |
|--------|------|--------------|
| 0 | 巡航起点 | `patrol_pose_ids[0]` |
| 1 | 任务1途经点 | `signal_sequences[1]` |
| 5 | 任务1途经点 | `signal_sequences[1]` |
| 6 | 巡航终点 | `patrol_pose_ids[1]` |
| 8 | 任务0目标点 | `signal_sequences[0]` |

### 7.2 数据持久化

保存的点位会自动写入 `hri_point.json` 文件：

```json
{
    "points": [
        {"id": 0, "x": 0.0, "y": 0.0, "theta": 0.0},
        {"id": 1, "x": 2.0, "y": 1.0, "theta": 0.0},
        {"id": 5, "x": 4.0, "y": 2.0, "theta": 1.57},
        {"id": 6, "x": 6.0, "y": 0.0, "theta": 3.14},
        {"id": 8, "x": 3.0, "y": 5.0, "theta": 0.0}
    ]
}
```

---

## 八、典型使用场景

### 场景1：现场标定点位

```bash
# 1. 启动导航
./scripts/run_robot_navigation.sh eth1

# 2. 启动 RViz 可视化（可选）
./scripts/run_local_rviz.sh

# 3. 移动机器人到讲解点A，保存到槽位0
rostopic pub /save_pose_index std_msgs/Int32 "data: 0"

# 4. 移动机器人到讲解点B，保存到槽位1
rostopic pub /save_pose_index std_msgs/Int32 "data: 1"

# 5. 移动机器人到讲解点C，保存到槽位2
rostopic pub /save_pose_index std_msgs/Int32 "data: 2"
```

### 场景2：配置巡航路径

```bash
# 1. 移动机器人到巡航起点，保存到槽位0
rostopic pub /save_pose_index std_msgs/Int32 "data: 0"

# 2. 移动机器人到巡航终点，保存到槽位6
rostopic pub /save_pose_index std_msgs/Int32 "data: 6"

# 3. 开启巡航（机器人会在点位0和6之间往返）
rosservice call /signal_pose_nav_service "signal: 2"
```

### 场景3：验证已保存点位

```bash
# 查看已保存的点位
rostopic echo /saved_poses_markers

# 验证导航到指定点位
rosservice call /signal_pose_nav_service "signal: 0"  # 去点位8
```

---

## 九、故障排除

| 问题 | 原因 | 解决方案 |
|------|------|----------|
| `rostopic pub` 无响应 | `pose_saver` 节点未启动 | 检查导航是否正常启动 |
| 保存失败 | 槽位索引超出范围 | 确保索引在 0-9 之间 |
| RViz 无法连接 | 网络配置错误 | 检查 `ROS_MASTER_URI` 和 `ROS_IP` |
| 点位未持久化 | 文件权限问题 | 检查 `hri_point.json` 读写权限 |

---

## 十、文件清单

| 文件 | 作用 |
|------|------|
| `scripts/run_robot_navigation.sh` | 启动导航系统（包含 pose_saver 节点） |
| `scripts/run_local_rviz.sh` | 启动本地 RViz 可视化 |
| `G1Nav2D/src/fastlio2/rviz/localize.rviz` | RViz 配置文件 |
| `hri_point.json` | 位姿数据持久化文件 |