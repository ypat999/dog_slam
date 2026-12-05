# dog_slam 整改规划（按实际使用边界修订）

- 制定日期：2026-12-05
- 修订日期：2026-12-05
- 适用范围：主仓 `dog_slam` 及当前已初始化的子仓库
- 文档性质：整改计划 + 首轮实施记录
- 当前状态：TF 开关清理、路径变量化、namespace 适配、BT 超时和连续航点后端已完成首轮代码修改及编译检查；尚未做运行时和实车验证
- 验证边界：已完成 Python/YAML/XML 静态检查、相关 ROS 包编译、参数重写测试和定位规则实验；未启动完整导航栈、未调用真实 action、未回放 bag、未做实车测试

## 1. 本轮确认的使用前提

以下行为按当前实际使用方式保留，不再作为问题整改：

1. **不调整现有 TF 发布链**，不重新划分 LIO、定位和 launch 的 TF 权威，不修改现有 `map→odom`、odom/base、静态变换的类型、频率和坐标系。
2. **不考虑点云断流后的导航降级**。当前前提是断流时机器人无法继续安全行走；不为该场景增加复杂的代价图过期状态机。
3. **`save_map` 只在启动时配置**，不会运行时临时打开。不实现运行时延迟初始化，不改变存图线程模型。
4. **定位 deactivate 只发生在启动阶段的循环流程**，正常导航期间不会进入 inactive；不增加运行时 lifecycle 停止配准的改造。
5. **SC-PGO 已取消 ScanContext**，主要使用 odom 进行回环；此前离线、在线均可用。不再建议恢复 `sc` 模式或把 PCM/z 门控当作在线必需能力。
6. **目标平台固定 ROS 2 Humble**，当前代码长期使用且构建无问题。构建脚本已由用户修正，不再把依赖清单、RPATH、PCL 版本和构建 fail-fast 列为本轮任务。
7. **保留 `pkill -9 -f` 的停止方式**。这是为了解决部分进程无法正常退出而采用的现有手段，不改为优雅停止流程。
8. **`global_config` 就是用于自动生成、更新配置的模块**。保留 import 时更新 YAML 的职责，不改为纯读取模块，也不要求源码目录只读运行。
9. **`zsi_tools` 下部分模块没有源码，只有编译产物，这些产物必须继续跟踪**。不清理 `install/build/Log`，不统一执行 `git rm --cached`。
10. **Web/rosbridge 只在机器人直连环境使用**。不增加认证、TLS、SSH 凭据治理或网络安全改造。
11. 本机缺少部分实机地图和数据目录属于环境差异，不作为路径错误；但 `/home/ywj/` 等固定 home 前缀仍需环境变量化。
12. 当前导航以单点目标为主；连续目标路径是本次需要新增设计和实施的重点。

## 2. 当前基线

文档提交记录：

- `e2c4735 docs: add repository remediation plan`：初版整改规划。
- `5fd115a docs: refine remediation scope and through-pose plan`：按实际使用边界收缩范围，并补充连续航点设计。
- 本次提交：补充首轮实施状态和使用说明。

主要子仓库工作树版本：

| 仓库 | 当前工作树提交 | 说明 |
| --- | --- | --- |
| Super-LIO | `a2145ec` | 已快进到 `origin/no-de-check` |
| lidar_localization_ros2 | `658d88d` | 已快进到远端 main |
| SC-PGO_ROS2 | `d0f3297` | 已快进到 `origin/main` |
| livox_ros_driver2 | `5f2df58` | 已快进到 `origin/master` |
| Livox-SDK2 | `c0796f0` | 已快进到 `origin/master` |
| OctoPlanner3D-ROS2 | `796b9f0` | 已是远端当前版本 |
| ndt_omp_ros2 | `69f399f` | 无更新 |

上述 gitlink 以及现有机器参数是否提交，应与代码整改分开处理。不要使用 `git add -A`，避免把无关本地修改混入。

## 3. 整改总览

按以下顺序实施：

| 优先级 | 工作项 | 是否改变运行行为 |
| --- | --- | --- |
| P0 | 删除无效的 `enable_map_odom_tf` 参数，固定保持现有 TF 发布 | 不改变 TF 行为 |
| P0 | 固定 home 路径环境变量化，保留 `global_config` 写配置机制 | 路径解析可变，生成逻辑不变 |
| P0 | 话题、action 和 Web 接口适配 namespace | 空 namespace 行为不变 |
| P1 | 校准 BT 超时参数及注释 | 改变等待窗口，不改变规划算法 |
| P1 | 支持连续目标路径 `NavigateThroughPoses` | 新增能力，需重点测试 |
| P1 | OctoPlanner 配置失败、重复 configure 和缓存键 | **本轮未实施**，后续单独处理 |
| P2 | 保留有价值的诊断、回放测试和 XTD 可选修复 | 按需实施 |

---

## 4. TF 参数清理：只删开关，不动链路

### 4.1 目标

`enable_map_odom_tf` 当前没有实际控制发布逻辑，保留它会造成“设为 false 就能关闭 TF”的误解。按用户要求：**删除该配置项，定位节点固定发布现有 `map→odom`**。

### 4.2 修改范围

子仓库：`lidar_localization_ros2`

- `src/lidar_localization_component.cpp`
  - 删除 `declare_parameter("enable_map_odom_tf", false)`；
  - 删除参数回调中对应的分支；
  - 删除 `get_parameter(...)`；
  - 删除启动日志中的该项；
  - **保留现有 `map→odom` 发布代码及其调用条件、消息类型和时间戳逻辑。**
- `include/lidar_localization/lidar_localization_component.hpp`
  - 删除 `bool enable_map_odom_tf_{false};`。
- 狗实际使用的 `param/localization_dog.yaml`
  - 删除 `enable_map_odom_tf: true`。
- 其他 benchmark/城市数据集 YAML
  - 若这些 profile 仍需维护，可批量删除该无效项；若只关注狗配置，可暂不改动，避免扩大 diff。
- 相关脚本生成的 benchmark 配置模板可同步删除，但不是狗运行的前置条件。

### 4.3 明确不做

- 不把 `StaticTransformBroadcaster` 改成动态 broadcaster；
- 不删除 Super-LIO launch 中的任何静态 TF；
- 不合并或重命名 frame；
- 不增加 TF 多权威检测器；
- 不改变 `localization_dog.yaml` 中其他定位参数。

### 4.4 验收

1. 干净构建 `lidar_localization_ros2`。
2. 使用狗现有 profile 启动，确认 `map→odom` 仍按原行为出现。
3. 修改或删除旧 YAML 中残留的 `enable_map_odom_tf` 不再影响启动；未声明参数不会触发异常。
4. 对比修改前后的 `/tf`、`/tf_static` 和定位轨迹，确认没有因删除开关带来的行为变化。

---

## 5. 路径环境变量化与 namespace 适配

### 5.1 home 路径环境变量化

#### 目标

保留主机 profile 和 `global_config` 自动更新 YAML 的方式，只消除 `/home/ywj`、`/home/ztl`、旧 `/home/ywj/git` 等硬编码前缀。

#### 建议变量

在 `global_config` 顶部集中定义：

| 变量 | 用途 | 未设置时的兼容默认值 |
| --- | --- | --- |
| `DOG_SLAM_HOME` | 当前 `dog_slam` 仓库根目录 | `$HOME/dog_slam` |
| `DOG_SLAM_GIT_HOME` | 旧 profile 中 `$HOME/git/dog_slam` 一类仓库根目录 | `$DOG_SLAM_HOME`；确有独立目录时单独设置 |
| `DOG_SLAM_DATA_HOME` | `slam_data`、`pcd`、`save_data` 等数据根目录 | `$HOME` |
| `DOG_SLAM_BAG_HOME` | bag 根目录，可选 | 沿用各主机现有 bag 路径或 `$DOG_SLAM_DATA_HOME` |

为了兼容不同主机的目录布局，路径表达式应在 profile 解析时统一展开，而不是在几十个字符串中分别调用 `os.path.expanduser`。

示例：

```python
from pathlib import Path

DOG_SLAM_HOME = Path(os.environ.get("DOG_SLAM_HOME", Path.home() / "dog_slam")).expanduser()
DOG_SLAM_GIT_HOME = Path(os.environ.get("DOG_SLAM_GIT_HOME", DOG_SLAM_HOME)).expanduser()
DOG_SLAM_DATA_HOME = Path(os.environ.get("DOG_SLAM_DATA_HOME", Path.home())).expanduser()
```

随后将 profile 中相应字符串改为由这些根目录拼接。比如：

- `$DOG_SLAM_HOME/LIO-SAM_MID360_ROS2_PKG/...`
- `$DOG_SLAM_DATA_HOME/slam_data/grid_map/map.yaml`
- `$DOG_SLAM_DATA_HOME/slam_data/3d_map/<map>.pcd`
- `$DOG_SLAM_DATA_HOME/save_data/`

旧 `/home/ywj/git/dog_slam` profile 不应直接替换成当前仓库路径后声称已经验证；应保留 `DOG_SLAM_GIT_HOME` 映射，由实际部署机器设置。

#### 保留行为

- `update_nav2_params()`、`update_lio_params()`、`update_super_lio_params()`、`update_octoplanner_params()` 继续按原逻辑运行；
- 导入时仍可更新对应 YAML；
- 主机名分支可保留；
- 本机没有实机地图时只记录为“部署前需设置正确的数据根目录”，不要求创建空文件。

#### 验收

1. 未设置新环境变量时，原 `/home/ywj/dog_slam` 与 `/home/ztl/...` 常用 profile 能映射到各自 `$HOME` 下的对应目录。
2. 设置 `DOG_SLAM_HOME=/data/dog_slam`、`DOG_SLAM_DATA_HOME=/data/robot` 后，生成的路径全部使用新前缀。
3. `global_config` 仍能正常更新现有 YAML，更新内容除路径前缀外不变。
4. 输出一次脱敏后的最终路径清单，供实机核对；不在文档中保存密码等敏感信息。

### 5.2 namespace 适配范围

#### 目标

同一份 launch/YAML/Web 配置在空 namespace 与 `rkbot` 下都能正确连接；**只改话题/action 名称，不改 TF frame 发布链**。

#### 当前需要处理的点

1. `nav2_params_3d.yaml` 的 `controller_server.odom_topic` 当前为绝对 `/lio/robo/odom`，应改为：
   - 与实际 Super-LIO 输出一致的相对话题，例如由 launch 注入 `lio/odom`；或
   - 根据 namespace 显式生成 `/<ns>/lio/odom`。
2. `pointcloud_topic` 当前硬编码 `/rkbot/lio/cloud_body`。应由 `navigation_launch_3d.py` 的 `pointcloud_topic` 参数统一重写；当前被注释的 `topic` 替换不能直接盲目打开，因为不同插件使用的参数名不同。
3. `behavior_server.footprint_topic` 的 `/local_costmap/published_footprint` 应使用相对名称或由 namespace 生成。
4. `goal_pose_interactive_marker.py` 的 `output_topic` 当前固定 `/goal_pose`、`/initialpose`，应改为 launch 传入的 namespace 感知名称。
5. OctoPlanner 的 `initialpose`、`clicked_point` 和 action 名称要确认在 `PushRosNamespace(ns)` 下的最终展开；如需全局 RViz 话题，应明确保留全局 remap，而不是全部机械加前缀。
6. Web 的 `CMD_TOPIC`、`GOAL_TOPIC`、`INITIAL_POSE_TOPIC` 当前固定为 `/cmd_vel`、`/goal_pose`、`/initialpose`，应改为使用已有的 `ns()`：
   - `CMD_TOPIC = ns('/cmd_vel')`，但需先确认 velocity smoother 输出与底盘订阅的实际 remap；
   - `GOAL_TOPIC = ns('/goal_pose')`；
   - `INITIAL_POSE_TOPIC = ns('/initialpose')`。
7. 2D/其他机型 profile 若共用这些 launch，应同步检查，不能只修 `rkbot`。

#### 不做

- 不修改 `map/odom/base_footprint` 的现有名称和前缀规则；
- 不增加跨机器人 TF 隔离方案；
- 不改变 `/tf`、`/tf_static` 的全局 remap。

#### 验收

分别在 `ns=''` 和 `ns='rkbot'` 下展开 launch，核对：

- LIO odom → controller；
- LIO cloud → traversability/local costmap；
- `/goal_pose` → bt_navigator；
- `/initialpose` → lidar_localization；
- OctoPlanner action → bt_navigator；
- `/cmd_vel` 经 smoother/controller/behavior 后到达底盘实际订阅话题；
- Web 显示和发布使用同一 namespace。

---

## 6. BT 超时：按 Humble 的真实单位调整

### 6.1 源码结论

本机 Humble 的 `bt_action_server_impl.hpp` 将以下两个值直接转换为 `std::chrono::milliseconds`：

- `default_server_timeout`
- `wait_for_service_timeout`

因此当前 `nav2_params_3d.yaml` 中：

```yaml
bt_loop_duration: 100
default_server_timeout: 20
wait_for_service_timeout: 10
```

分别是 **100 ms、20 ms、10 ms**，不是秒。

同时，`default_server_timeout` 不是“整个导航或整次规划的总超时”。在 `bt_action_node.hpp` 中，它主要用于：

- 等待 action server goal handle 被接受；
- 取消 goal 时等待取消结果；
- 与 `bt_loop_duration / 2` 一起限制单次 `spin_until_future_complete`。

导航执行期间，只要没有新的 goal-handle 等待，BT action 可以持续处于 RUNNING。因此不能简单把它理解为“规划超过 N 秒就失败”。

### 6.2 建议值

按你希望使用秒级等待窗口的偏好，并参考现有 `nav2_params_zg_3d_airy.yaml`，建议统一为：

```yaml
bt_loop_duration: 100              # ms，即 0.1 s
default_server_timeout: 20000      # ms，即 20 s，goal 接受/取消等待
wait_for_service_timeout: 10000    # ms，即 10 s，BT 节点初始化等待 action/service
```

如果实机冷启动时 OctoPlanner 加载 PCD 超过 10 s，可将 `wait_for_service_timeout` 提高到 `20000`，但应先通过启动日志确认实际耗时。若后续发现取消目标时 BT 可能等待接近 20 s，可将 `default_server_timeout` 下调到 `1000～5000 ms`；这需要结合 action 回调是否被长规划阻塞来决定。

`nav2_params.yaml`、`nav2_params_3d.yaml` 以及实际使用的其他 profile 应保持一致；`nav2_params_zg_3d_airy.yaml` 已使用 `20000/10000`。

### 6.3 注释与文档

在 YAML 每项后明确写 `# ms`，避免再次按秒误读。不要新增一个以秒为单位的同名参数，也不要在 launch 中重复做秒到毫秒换算。

### 6.4 验收

1. 冷启动并记录 OctoPlanner、controller、behavior、bt_navigator 的就绪时间。
2. 确认不再出现 action server not available after waiting 或 goal acknowledge timeout。
3. 长规划期间观察 BT 是否仍保持 RUNNING；该参数调整不应意外中断正常长路径规划。
4. 取消目标时记录取消响应和零速输出，确认 20 s 等待值不会造成不可接受的取消延迟；若延迟明显，优先处理 OctoPlanner 回调阻塞，再下调该值。
5. 若后续需要“单次规划最长耗时”，应在 OctoPlanner 内实现独立 deadline，不能复用该参数。

---

## 7. 连续目标路径方案

### 7.1 先区分两种业务模式

#### 模式 A：连续经过多个目标，不逐点停车

适合巡逻、巡检、多点间连续行驶。

- 使用 `NavigateThroughPoses`；
- 输入一组有序 `PoseStamped`；
- BT 使用 `RemovePassedGoals` 动态移除已经通过的点；
- 每次基于剩余目标规划完整路径；
- 控制器持续跟踪，接近中间点时不要求精确停车和重新发起导航；
- 只有最终目标要求目标朝向和精确到达。

这是“顺畅连续目标路径”的首选方案。

#### 模式 B：逐点导航并执行任务

适合每点需要拍照、等待、转向或机械动作。

- 使用 `WaypointFollower` 的 `FollowWaypoints`，或由上层依次调用 `NavigateToPose`；
- 每个点到达后执行任务，再前往下一点；
- 可配置失败后继续/停止；
- 缺点是每段都可能经历到达减速、目标朝向调整和重新规划，不如模式 A 连贯。

如果需求是“不停车穿过多个点”，应实施模式 A，不要用 Web 连续发送多个 `/goal_pose` 代替。新 `/goal_pose` 会抢占当前目标，容易反复取消、重规划和加减速。

### 7.2 当前代码的差距

1. 3D launch 没有启动 `planner_server` 和 `waypoint_follower`；这对模式 A 的 `NavigateThroughPoses` 不是必需的，因为 OctoPlanner 已直接提供 `/compute_path_through_poses`。
2. `bt_navigator.default_nav_through_poses_bt_xml` 当前为空，因此需要配置专用 BT XML。
3. `plugin_lib_names` 已包含 `compute_path_through_poses`、`navigate_through_poses` 和 `remove_passed_goals` 等插件。
4. OctoPlanner 已注册 `compute_path_through_poses` action，但 `executeComputePathThroughPoses()` 当前只取 `goal->goals.back()`，即只规划到最后一个点，中间点会被直接跳过。
5. 因此，**只打开 Nav2 的 through-poses BT 并不能实现真正的连续航点路径**；必须先修改 OctoPlanner 的分段规划与拼接。
6. 当前 Web 只发布单点 `/goal_pose`，没有航点列表 UI 或 `NavigateThroughPoses` action 客户端。

### 7.3 推荐实施路线：复用 OctoPlanner 的 ThroughPoses action

#### 第一步：实现多段路径规划

修改：

- `OctoPlanner3D-ROS2/src/octo_planner_rviz_node.cpp`
- 必要时将单点规划、路径平滑和 `nav_msgs/Path` 转换提取为共享辅助函数，减少与 `executeComputePathToPose()` 的重复。

建议算法：

1. 校验 `goal->goals` 非空，转换到 `frame_id_`，并检查时间戳。
2. 若 `goal->use_start=true`，使用 `goal->start`；否则通过 `getRobotPose()` 获取当前位置。
3. 维护 `segment_start`：
   - 第一段为机器人当前位置或 `goal->start`；
   - 后续段为上一个航点对应的规划末端。
4. 对每个航点依次执行：
   - 坐标转换和高度处理；
   - `makePlan(segment_start, segment_goal)`；
   - `smoothPath()`；
   - 检查路径非空、长度和相邻点连续性；
   - 将该段追加到总路径；
   - 更新下一段起点。
5. 拼接时去掉重复连接点，检查段间位置跳变。
6. 中间点朝向默认由路径切线决定；只有最终点使用 `goals.back().pose.orientation`。如果业务要求在某个中间点保持指定朝向，需要额外定义“朝向约束点”，因为普通 Path 跟踪不会在每个中间点强制停车转向。
7. 任一段失败时返回 `ABORTED`，结果中可保留已经成功的前缀路径和 `planning_time`，日志指出失败的航点索引。
8. 每段规划前后检查取消请求；多段规划应能在两段之间响应取消。
9. 发布拼接后的总 `/plan`，供 RViz/Web 显示。

#### 第二步：增加 BT XML

新增或复用：

- `nav2_dog_slam/config/navigate_through_poses_w_replanning_and_recovery_3d.xml`

建议以 Humble 自带的 through-poses BT 为基础，但要适配当前 3D 架构：

- `ComputePathThroughPoses` 的 `planner_id="GridBased"`；
- `RemovePassedGoals` 的 `radius` 不应直接照搬 `0.7 m`，应根据狗的定位误差、路径跟踪误差和航点间距标定；
- 全局失败恢复中的 `global_costmap/clear_entirely_global_costmap` 在当前 3D 模式没有 global costmap，应替换为现有可用的局部恢复或 `AlwaysSuccess`，避免恢复分支本身失败；
- `Spin` 对机器狗是否安全需单独确认，初期可只保留清局部代价、等待和受限后退；
- 重规划频率先从较低值开始，避免多个长 OctoPlanner 规划任务重叠。

在 `nav2_params_3d.yaml` 中设置：

```yaml
default_nav_through_poses_bt_xml: "<由 launch 注入的实际绝对路径>"
```

不要继续依赖 `/home/ywj` 固定路径；由 `global_config`/launch 使用第 5 节的路径变量生成或重写。

#### 第三步：确认 action 名称和 namespace

`bt_navigator` 的 `ComputePathThroughPoses` BT 节点与 OctoPlanner 必须在同一 namespace 下解析到同一 action。当前没有 `planner_server`，因此不会出现两个同名 through-poses 服务端；但仍需用：

```bash
ros2 action info /compute_path_through_poses
```

确认实际只有 OctoPlanner 一个服务端。有 namespace 时使用对应的 `/<ns>/compute_path_through_poses`。

#### 第四步：提供航点输入接口

按使用场景选择，不必同时实现：

1. **命令行/上层程序**：调用 `/navigate_through_poses`，发送 `nav2_msgs/action/NavigateThroughPoses`。
2. **RViz**：使用 Nav2 的航点/Nav Through Poses 工具，或增加发布 `PoseArray` 的辅助节点。
3. **Web**：增加“连续目标模式”和航点列表，使用 roslibjs 的 action client 发送 goals；保留单点模式。
4. **逐点任务模式**：另行接入 `FollowWaypoints`，不要把任务动作塞进纯路径跟踪 BT。

Web 实现时还应将 `/navigate_through_poses`、`/navigate_to_pose` 等 action 名称纳入 namespace 管理，并支持取消当前目标。

### 7.4 滚动重规划与“顺畅”的关系

即使生成了完整的多点路径，当前 BT 的周期重规划仍会重新调用 `ComputePathThroughPoses`。如果每次都从机器人当前位置规划到所有剩余航点，计算量会随航点数增加。

建议分两阶段：

- **第一阶段**：先实现完整分段路径，沿用当前周期性整体重规划，验证功能和跟踪连续性。
- **第二阶段**：若航点较多或规划耗时明显，再优化为：
  - `RemovePassedGoals` 及时移除已通过点；
  - 只规划到下一个或有限个前瞻航点，再将后续段拼接；
  - 缓存未变化的后续段；
  - 限制重规划频率，避免上一次规划尚未结束又启动下一次。

不要一开始就引入复杂的滚动航点状态机。

### 7.5 验收标准

1. 发送 A→B→C 三个可行目标，总路径依次经过 B 附近和 C，而不是只到 C。
2. 中间点不需要停车，控制器无明显因重新提交单点目标造成的停顿。
3. 已通过的中间点会从剩余 goals 中移除，不会在重规划时反复回到旧点。
4. 把 B 放到不可达区域时，返回失败并指出索引，不会悄悄跳过 B。
5. 取消、抢占和新目标不会产生两个同时写路径的请求。
6. 空 goals、单 goal、`use_start=true/false`、跨 frame 目标均有明确结果。
7. 大地图下记录每段规划耗时、总规划耗时、重规划间隔和 CPU；必要时降低频率或做前瞻分段。
8. 在实机上标定 `RemovePassedGoals.radius` 和最终朝向精度，避免漏点或绕回。

---

## 8. 其他保留的小幅改进

以下项不改变用户已明确的使用方式，可按实际遇到的问题安排。

### 8.1 OctoPlanner 配置失败与重复 configure

**保留原因：** 属于插件自身的生命周期正确性，不涉及 TF、点云断流或正常运行时 deactivate。

建议：

- PCD/OctoMap 初始化失败时，不要让 `activate()` 打印成功；应返回失败并保留明确错误。
- 参数声明前检查 `has_parameter`，或将声明集中到只执行一次的位置，保证 cleanup 后再次 configure 不重复声明。
- 无效地图时直接阻止导航进入 active，而不是等第一次 `createPlan()` 才返回空路径。

验收：无效 PCD、有效 PCD、cleanup→configure 循环均有确定结果。

### 8.2 OctoPlanner 缓存键

**保留原因：** 旧地图或旧代价参数缓存可能直接影响路径正确性。

建议缓存键至少包含：

- PCD 文件内容哈希，而不只是路径、文件大小和点数；
- OctoMap 分辨率；
- 机器人半径、支撑/膨胀参数；
- `cost_scaling_factor`；
- 平滑参数和算法版本。

验收：

- 同大小、同点数但障碍位置不同的 PCD 不命中旧缓存；
- 只修改代价参数也会使缓存失效；
- 损坏的缓存可自动重建。

### 8.3 定位诊断和 Path 长度

**保留原因：** 只增加可观测性，不改变 TF 发布和正常运行状态。

建议：

- 限频输出最近 fitness、连续失败次数、最近成功时间和拒绝原因；
- 为定位 `/path` 设置点数/时长上限，避免长期运行时无限增长；
- 参数热更新中，能即时生效的才返回成功，需重新初始化的参数明确提示。

不实施“初始定位失败后禁止发 TF”的行为改变，除非后续单独提出需求。

### 8.4 动作取消与规划耗时

与连续目标一起做最小改进：

- 在分段规划循环之间响应取消；
- 给多段总规划设置可配置的总段数和总耗时上限；
- 记录每段耗时，便于判断是否需要异步规划。

暂不强制将整个 OctoPlanner 改为多线程 executor；若长规划已经导致取消和其他回调严重阻塞，再单独处理共享 OctoMap、缓存和 goal handle 的并发保护。

### 8.5 导航速度参数

用户要求“timeout 应该为秒，帮我调”，经源码核对，Humble 这里实际单位是毫秒，因此按第 6 节调整，不按秒写数值。

速度、加速度、`trans_stopped_velocity` 和恢复后退距离不属于 timeout。若后续觉得单点/多点切换时有明显顿挫，再根据底盘制动和实测跟踪误差单独标定，不与 BT 超时混改。

---

## 9. 可选迁移项的取舍

XTD 迁移候选仍保留在首次提交 `e2c4735` 的文档历史中，但不作为本轮必做项。按当前边界，建议只在出现对应故障时摘取：

1. Super-LIO IMU 时间断档恢复、点数越界保护、扫描尾部点时间过滤。
2. 定位输入先过滤 NaN/Inf 和距离，再体素化。
3. 配准 fitness 限频诊断。
4. OctoPlanner 连续规划失败逃逸和搜索 deadline。
5. 停图保存结果校验；但保留现有 `pkill -9` 停止方式，不重写停止脚本。
6. Web PCD Worker 解析与降采样；仅在直连环境出现大点云卡顿（如确实需要）时实施。

明确不迁移：

- 任何改变 TF 权威或精准降落独占 TF 的逻辑；
- 点云断流安全状态机；
- 无人机速度/IMU/voxel/规划参数；
- PX4 offboard、解锁、降落和 RTL；
- SC-PGO ScanContext 恢复或在线/离线架构统一；
- 城市 NDT 阈值和大规模 GTSAM/small_gicp 架构改造；
- 运行时动态打开 `save_map` 的复杂恢复机制。

## 10. 建议提交拆分

1. `chore(config): remove unused map-odom tf switch`
   - 只含 `enable_map_odom_tf` 删除及必要 YAML 清理，不改 TF。
2. `refactor(config): expand home paths from environment variables`
   - 只含 `global_config` 路径根目录展开，保留写 YAML 行为。
3. `fix(launch): make navigation topics namespace-aware`
   - 只含话题、marker、Web 和 action 名称适配。
4. `fix(nav): correct BT timeout units and defaults`
   - 调整实际使用的 YAML 和 ms 注释。
5. `feat(planner): plan and concatenate through-pose segments`
   - OctoPlanner 多目标分段规划及测试。
6. `feat(nav): enable continuous navigate-through-poses BT`
   - 新 BT XML、bt_navigator 配置和 launch 路径注入。
7. `feat(web): add continuous goal mode`（如需要）
   - Web 航点列表和 action 客户端。
8. `fix(planner): harden lifecycle and cache keys`
   - 独立于连续目标提交，便于回退。
9. `chore(submodule): pin verified revisions`
   - 仅在构建和 bag/实车验证后提交 gitlink。

## 11. 实施前仍需确认的少量信息

1. 实际部署使用哪一份 Nav2 YAML、哪个 namespace，以及 `/cmd_vel` 的最终订阅关系。
2. 连续目标的中间点允许的通过半径，以及是否必须保持各点朝向。
3. 航点数量级、地图大小、可接受的完整路径规划时间。
4. `DOG_SLAM_HOME`、`DOG_SLAM_DATA_HOME` 在实机上的真实目录布局。
5. 当前前进的 5 个子模块版本是否已在目标 Humble 环境编译和运行。

这些信息不影响先做 TF 开关清理、home 路径变量化和 BT 超时修正；连续航点的通过半径、重规划频率和 UI 形式可在第一版回放后标定。

---

## 12. 首轮实施记录（2026-12-05）

### 12.1 已完成

#### TF 开关清理

- 删除 `lidar_localization_ros2` 中 `enable_map_odom_tf` 的声明、读取、动态回调、日志和成员变量。
- 同步清理狗配置、其他参数 profile、benchmark 模板和生成脚本中的同名项。
- 未修改任何 `map→odom` 发布调用、广播类型、TF 频率或其他静态变换。

#### home 路径变量化

- `global_config` 新增：
  - `DOG_SLAM_HOME`：当前 `dog_slam` 仓库根目录，默认 `~/dog_slam`。
  - `DOG_SLAM_GIT_HOME`：旧 `git/dog_slam` 布局的仓库根目录，默认回退到 `DOG_SLAM_HOME`。
  - `DOG_SLAM_DATA_HOME`：`slam_data`、PCD、保存数据等根目录，默认 `~`。
- 主机 profile 中的 `/home/ywj`、`/home/ztl` 和旧 `/home/ywj/git/dog_slam` 已替换为上述变量。
- 环境变量会在 profile 展开前注册到进程环境，并继续传递给子进程。
- `global_config` 自动更新 Nav2、FAST-LIO、Super-LIO、OctoPlanner YAML 的职责保持不变。
- 统一 3D launch 在导入 `global_config` 失败时的兜底路径也改为由上述变量推导。

#### namespace 适配

- 3D 导航的 controller odom 改为相对话题 `lio/robo/odom`。
- traversability 点云由统一 launch 根据 LIO 类型注入，默认 Super-LIO 为 `lio/cloud_body`。
- behavior footprint、`goal_pose`、`initialpose`、定位输入和内部速度话题改为相对名称。
- Web 的目标点、初始点和速度发布使用已有 `ns()` 规则。
- `/tf`、`/tf_static` 和 RViz 的 `/clicked_point` 保持全局 remap，TF 链未改。
- `PushRosNamespace` 的外层命名空间会传递给被 include 的定位 launch；其 `namespace=''` 不会覆盖为绝对根命名空间。

#### BT 超时

- `nav2_params.yaml`、`nav2_params_3d.yaml` 调整为：
  - `bt_loop_duration: 100` ms；
  - `default_server_timeout: 20000` ms；
  - `wait_for_service_timeout: 10000` ms。
- 其他机型 profile 未批量修改。
- 已明确 `default_server_timeout` 不是整次规划或导航总超时。

#### 连续航点后端

- OctoPlanner 的 `executeComputePathThroughPoses` 已改为逐段规划全部 goals，不再只取最后一个点。
- 支持 `use_start=true/false`、段间去重、路径拼接、切线朝向、最终目标朝向、失败索引、成功前缀和 `planning_time`。
- 取消检查发生在每段规划之前及单次规划返回之后，不能中断正在执行的 A*/平滑调用。
- 新增 `navigate_through_poses_w_replanning_and_recovery_3d.xml`，使用：
  - `RemovePassedGoals`；
  - `ComputePathThroughPoses`；
  - `FollowPath`；
  - 局部清图、等待和受限后退。
- 未启用 global costmap 清理和 Spin。
- `navigation_launch_3d.py` 新增 `odom_topic`、`nav_through_poses_bt_xml` 参数，并修正默认 `params_file` 和包 share 目录。
- `global_config` 更新单点 BT 路径时，只在连续航点配置为空时填入新 BT；已有非空配置不会被覆盖。

### 12.2 Web 限制

当前 `nav2_dog_slam/web/libs/roslib.min.js` 中的 ActionClient 是 ROS1 actionlib 接口，不能直接作为 ROS2 `NavigateThroughPoses` 客户端。因此本轮没有添加 Web 航点列表或“连续导航”按钮，也没有用连续发布 `/goal_pose` 冒充连续航点。

当前可用方式：

1. 上层程序调用 `NavigateThroughPoses` action；
2. 命令行发送 `nav2_msgs/action/NavigateThroughPoses`；
3. 如后续确需 Web 航点，增加一个 ROS2 桥接节点或升级为支持 ROS2 actions 的 rosbridge/roslib 方案。

### 12.3 已执行验证

- OctoPlanner `octo_planner_rviz_node` 目标编译、链接成功。
- `global_config`、`lidar_localization_ros2`、`nav2_dog_slam` colcon 构建成功。
- Python `py_compile` 通过。
- Nav2 YAML 和新 BT XML 解析通过。
- `git diff --check` 通过（按仓库既有 CRLF 情况忽略行尾空白）。
- `DOG_SLAM_HOME/GIT_HOME/DATA_HOME` 展开测试通过。
- `rkbot` 下 `RewrittenYaml` 的根节点包装、odom、点云和连续 BT 路径替换测试通过。
- `run_experiment_suite.py` 执行通过；该结果只覆盖定位规则夹具，不代表完整定位运行时验证。
- `ros2 launch nav2_dog_slam navigation_launch_3d.py --show-args` 可加载，新 BT 默认路径指向 `nav2_dog_slam` 安装目录。

### 12.4 尚未验证

- 完整 LIO、定位、Nav2、OctoPlanner 启动。
- `/tf`、`/tf_static`、odom、点云和 `/cmd_vel` 的实际连接。
- `NavigateThroughPoses` 的 A→B→C 实跑。
- 空 goals、单 goal、`use_start`、不可达中间点、取消和新目标抢占。
- `RemovePassedGoals.radius=0.7 m` 是否适合实机。
- 连续重规划的 CPU、路径耗时和行驶平顺性。
- 实车速度、制动和最终底盘订阅话题。

### 12.5 提交与工作区注意事项

- 主仓两个文档提交 `e2c4735`、`5fd115a` 已存在；本次实施记录随后续提交处理。
- 定位仓的 TF 清理和 launch 修改应分别形成独立提交，并放在 `main` 分支；不要只留在 detached HEAD。
- OctoPlanner 修改位于子仓，主仓需要提交新的 gitlink，其他人才能取得多航点实现。
- 构建和 launch 验证导入 `global_config` 时，可能按既有设计刷新 `nav2_params.yaml`、`nav2_params_3d.yaml`、`mid360.yaml` 等文件。提交前必须检查这些机器相关差异。
- `build_ros2.sh`、`rviz2.rviz`、Super-LIO/SC-PGO/livox/Livox-SDK2 等既有修改或 gitlink 是否随本次一起提交，应由提交范围明确记录，不能误认为都是连续航点功能的一部分。
- 提交主仓时应显式列出文件，不使用无差别的 `git add -A`。

---

## 13. 控制器选型与“前进时左右摇摆”排查

### 13.1 当前结论

MPPI 仍是 Nav2 重点发展的预测控制器，不是需要为了“更新”而替换的旧方案。NMPC 也不是 MPPI 的直接替代升级：MPPI 本身属于采样式 MPC，而通常所说的 NMPC 更多指使用非线性模型和 SQP/梯度求解器的轨迹优化。

当前没有证据表明更换 NMPC、RPP 或 Vector Pursuit 能直接解决前进摇摆。应先用速度、odom、TF 和路径数据定位摇摆来源，再决定是否更换控制器。

### 13.2 候选方案边界

| 方案 | 运动模型/适用范围 | 当前可用性与判断 |
| --- | --- | --- |
| MPPI | 差速、全向、Ackermann、Legged | 当前已使用；适合保留横移和预测避障 |
| RPP | 差速、Ackermann、Legged | Humble 已安装；可作为低算力、路径跟踪稳定的 A/B 基线，但不输出横移 |
| Vector Pursuit | 差速、Ackermann、Legged | Humble 有独立软件包；比传统 Pure Pursuit 更考虑路径朝向，适合低算力对照 |
| Graceful Controller | 主要是差速 | 当前未安装；不优先用于替代全向 MPPI |
| DWPP | RPP 的动态窗口扩展，显式考虑速度/加速度约束 | 2026 年加入新版 Nav2；Humble 没有现成实现，不作为当前直接升级项 |
| NMPC | 取决于自建模型和求解器 | 模型、实时求解和调试成本较高；Humble 无官方现成插件，第三方实现不宜直接视为稳定实车方案 |

RPP/Vector Pursuit 若用于当前 OctoPlanner 路径，需要接受按差速方式跟踪：`vy=0`、必要时原地转向，并确认路径满足相应运动学约束。不能只替换插件而不检查全局路径和底盘模型。

### 13.3 NMPC 的适用条件

只有在主要问题与车辆动态响应密切相关时，例如高速、负载变化、坡地、制动距离、打滑或需要显式加速度/jerk 约束，才值得评估 NMPC。

评估前必须具备：

1. 能反映机器狗实际响应的模型，而不是简单运动学模型；
2. 与 MPPI 相同的路径、代价图、定位和速度限制；
3. 明确的求解超时、失败回退和零速策略；
4. 20 Hz 或更高的有效控制频率及 CPU 预算；
5. 相同 bag/场景下的跟踪误差、加速度、jerk、停车距离、失败率和计算耗时对比。

如果“不稳”是机身晃动、足端打滑、爬坡姿态或步态问题，Nav2 层 NMPC 无法解决，需要检查下层步态、WBC、接触和全身运动控制。

### 13.4 摇摆来源的四级判据

先在低速、安全场地录制 20～30 秒直线或固定路段数据。空 namespace 使用以下话题；`rkbot` 下加 `/rkbot` 前缀：

```bash
ros2 bag record /cmd_vel_nav /cmd_vel /lio/robo/odom /tf /tf_static /plan /planned_path
```

| 观测结果 | 优先排查 | 处理方向 |
| --- | --- | --- |
| `/cmd_vel_nav` 的 `angular.z` 或 `linear.y` 周期性变号 | MPPI critic 冲突、障碍左右交替、路径跟踪权重 | 单独调整 MPPI，不先换控制器 |
| `/cmd_vel_nav` 较平稳，最终 `/cmd_vel` 来回变化 | velocity smoother 或底盘速度跟踪 | 检查平滑器加减速、超时和底盘响应 |
| `/cmd_vel` 平稳，但 odom 航向或 `map→odom` 跳变 | LIO、定位、TF | 先修定位/TF，换控制器无效 |
| `/cmd_vel` 和 odom 均平稳，但机身随步态左右晃 | 步态、WBC、足端接触或机身稳定控制 | 检查底层运动控制 |
| `/plan` 或 `/planned_path` 相邻重规划路径左右变化 | OctoPlanner 平滑、地图噪声、缓存或重规划 | 查全局路径稳定性 |

### 13.5 当前参数的重点嫌疑

1. **障碍评价过强或过于敏感**

   当前 `ObstaclesCritic` 为：

   - `critical_weight: 300`
   - `repulsion_weight: 20`

   在点云噪声、狭窄通道或左右代价不对称时，可能形成左右交替修正。可在保留近碰撞保护的前提下，仅降低 `repulsion_weight` 做 A/B，不直接关闭全部碰撞检查。

2. **Omni 横移与航向修正叠加**

   当前 `motion_model: "Omni"`，`vy` 和 `wz` 可同时修正误差。可分别做两个对照：

   - 临时按差速方式运行，令 `vy=0`，观察是否仍左右扭动；
   - 单独降低角速度及角加/减速度，观察换向是否更柔和。

   每次只改一项，避免无法归因。

3. **PathAlign 参数可能未生效**

   当前 YAML 在 `PathAlignCritic` 下配置了 `forward_point_distance: 0.6`。本机 Humble 的 `path_align_critic.hpp` 显示该 critic 的成员为：

   - `offset_from_furthest_`
   - `trajectory_point_step_`
   - `threshold_to_consider_`
   - `max_path_occupancy_ratio_`
   - `use_path_orientations_`

   没有 `forward_point_distance`。应通过 `ros2 param dump /controller_server` 和实际参数声明核对，不能假定该项改变了 PathAlign 行为。

4. **速度、减速度和停车阈值不一致**

   - MPPI `vx_max: 3.5` 与“降低速度”的注释不一致，需按实机室内场景重新确认。
   - smoother `max_velocity: [5.0, 1.2, 4.5]` 大于 MPPI 限制。
   - `max_decel: [-40.0, -1.8, -8.0]` 的 X 方向减速度几乎没有约束。
   - `trans_stopped_velocity: 1.5`、`rot_stopped_velocity: 1.5` 作为停车判定阈值偏宽。

   这些不一定直接造成左右摇摆，但会影响急停、目标点收敛、机身点头和速度跟踪，应与摇摆排查分开验证，避免一次修改过多参数。

5. **use_sim_time 的运行场景差异**

   当前 3D YAML 为 `use_sim_time: true`。实机无 `/clock` 时会影响控制和 TF；bag 回放与实机应使用明确区分的 profile，不能混用。

### 13.6 建议实施顺序

1. 低速直线录制上述话题，确认摇摆最早出现在路径、MPPI、smoother、odom/TF 还是机身。
2. 若来自 MPPI：固定其他条件，依次测试降低 `repulsion_weight`、限制角速度、关闭横移，每次只改一项。
3. 若路径本身摆动：检查 OctoPlanner 的相邻路径、点云地图和重规划稳定性。
4. 若为最终速度或底盘问题：检查 smoother 输出、底盘速度跟踪、延迟和步态。
5. 若确认 MPPI 是振荡来源且调参收益有限：增加独立 RPP 差速 profile，在相同路径和 bag 下做 A/B；仍需先解决路径是否适合差速跟踪。
6. 只有在动态模型和复杂地形需求明确时，再评估 NMPC；不把更换 NMPC 作为当前首选修复。

### 13.7 验收记录模板

每次试验至少记录：

- 修改的唯一参数或控制器；
- 相同路段、速度和 bag/实机条件；
- `wz`、`vy` 的峰峰值、过零次数和主频；
- 横向误差、航向误差和相邻路径变化；
- 线速度/角速度、加速度和 jerk；
- 是否出现急停、停顿、目标点反复修正；
- CPU、规划/控制耗时和失败次数；
- 机身晃动是否与步态频率相关。

没有这些对比数据时，不建议一次性重写控制器或同时更换模型、底盘参数。
