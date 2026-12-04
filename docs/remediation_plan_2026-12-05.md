# dog_slam 整改规划

- 制定日期：2026-12-05
- 适用范围：主仓 `dog_slam` 及当前已初始化的子仓库
- 文档性质：静态代码审查后的整改计划，不代表问题已经在运行时复现
- 验证边界：尚未执行编译、节点启动、rosbag 回放、仿真或实车测试

## 1. 背景与目标

本轮审查覆盖主仓导航、配置、启动脚本、Web/运维入口，以及 Super-LIO、lidar_localization_ros2、OctoPlanner3D-ROS2、SC-PGO_ROS2、livox_ros_driver2、Livox-SDK2、ndt_omp_ros2 等子仓库。

整改优先解决以下问题：

1. TF、话题和命名空间契约不唯一，导致定位与导航结果不确定。
2. 点云、TF、定位或规划失效后，下游仍可能把旧数据当作有效数据。
3. 已确认的空指针、生命周期、重复初始化和缓存失效问题。
4. 构建依赖、安装产物、systemd 服务和停止流程不可复现。
5. 配置导入时修改源码、机器路径散落、测试和仓库卫生不足。

本计划不要求一次性重写导航或定位架构。原则是：

- 先加观测和回归，再改行为；
- 每次只处理一条明确的故障链；
- 优先小步提交，保留可回退开关；
- 不用无人机参数、PX4 逻辑或实验性算法替代机器狗自身验证；
- 任何速度、避障和恢复动作的调整都必须经过回放、仿真和受控实车验证。

## 2. 当前基线与工作区注意事项

主仓已与 `origin/main` 对齐于 `f2944a0`。审查时各主要子仓库工作树版本如下：

| 仓库 | 当前工作树提交 | 说明 |
| --- | --- | --- |
| Super-LIO | `a2145ec` | 已快进到 `origin/no-de-check` |
| lidar_localization_ros2 | `658d88d` | 已快进到远端 main |
| SC-PGO_ROS2 | `d0f3297` | 已快进到 `origin/main` |
| livox_ros_driver2 | `5f2df58` | 已快进到 `origin/master` |
| Livox-SDK2 | `c0796f0` | 已快进到 `origin/master` |
| OctoPlanner3D-ROS2 | `796b9f0` | 已是远端当前版本 |
| ndt_omp_ros2 | `69f399f` | 无更新 |

以上 5 个前进的 gitlink 尚未在主仓提交。主仓还保留以下既有本地修改：

- `FAST_LIO_ROS2_edit/config/mid360.yaml`
- `nav2_dog_slam/config/nav2_params.yaml`
- `nav2_dog_slam/config/nav2_params_3d.yaml`
- `nav2_dog_slam/config/rviz2.rviz`

因此，后续实施时必须注意：

1. 不要使用 `git add -A` 或 `git add .`，避免把机器参数和未验证 gitlink 混入无关提交。
2. 若采纳子仓库新版本，应先完成兼容性构建和 bag 回归，再由主仓单独提交 gitlink。
3. 若暂不采纳，应明确恢复到主仓记录版本，或在提交说明中记录验证范围。
4. 修改参数前保存当前机器 profile；不要用通用默认值覆盖实机标定值。

## 3. 验收环境与通用要求

### 3.1 建议建立三类验证环境

- **静态检查环境**：YAML/XML 解析、Python 语法、launch 展开、路径与依赖检查。
- **回放/仿真环境**：固定 rosbag、时钟、TF 和地图，不驱动实车。
- **受控实车环境**：架空或低风险场地，验证最终速度仲裁、制动和底盘超时。

### 3.2 固定回归数据

至少整理以下场景，每个场景保留输入 bag、地图版本、参数版本和预期结果：

1. 正常建图、正常定位与导航。
2. 点云包含 NaN/Inf、空云、点数不足和时间戳异常。
3. 雷达或 LIO 停流、IMU 断档、TF 停止更新。
4. 初始位姿错误、初始配准失败、长走廊退化和定位绑架。
5. 动态障碍消失、旧障碍残留、后方恢复空间受限。
6. 全局地图不可达、规划耗时过长、规划进程退出。
7. Nav2/定位节点崩溃、地图文件缺失、PCD 缓存损坏。
8. 长时间静止运行，检查 Path、内存和消息带宽增长。

### 3.3 每个故障项的统一验收指标

- 是否有明确的新鲜度、激活状态或错误码；
- 是否停止继续发布无效 TF、路径、代价或速度；
- 是否有限频且可定位原因的日志；
- 是否能在故障恢复后自动回到可用状态；
- 是否存在重启风暴、重复初始化或多个恢复动作互相抢占；
- CPU、内存、规划耗时、TF 跳变和消息带宽是否有前后对比。

## 4. 分阶段任务

---

## 阶段 A：先确定系统边界和安全基线

### A1. 统一 TF 树的唯一发布者

**优先级：P0**

**涉及位置：**

- `Super-LIO/src/super_lio/launch/Livox_mid360.py`
- `Super-LIO/src/super_lio/src/ros/ROSWrapper.cpp`
- `lidar_localization_ros2/src/lidar_localization_component.cpp`
- `lidar_localization_ros2/param/localization_dog.yaml`
- `nav2_dog_slam/launch/lio_nav2_unified_3d.launch.py`

**已确认问题：**

- Super-LIO launch 发布静态 `map→odom`、`world→imu`、`world→base_footprint`。
- LIO 运行时也发布动态 odom/base 相关 TF。
- 定位节点另外发布 `map→odom`。
- `enable_map_odom_tf` 当前只被读取和打印，没有门控实际发布。
- 定位的动态 `map→odom` 使用 `StaticTransformBroadcaster`。

**整改步骤：**

1. 画出 2D/3D、建图/定位、有无 `rkbot` 命名空间下的实际 TF 树。
2. 明确：
   - LIO 是 `odom/world→base` 的唯一发布者；
   - 定位是 `map→odom` 的唯一发布者；
   - `base_link/base_footprint` 的静态安装关系由 URDF 或一个固定来源发布。
3. 删除重复的静态 identity TF 和重复动态广播。
4. 让 `enable_map_odom_tf` 控制全部 `map→odom` 发布路径。
5. 将会随定位修正变化的 `map→odom` 改为普通 `TransformBroadcaster`；仅在确认语义确实静态时使用 `/tf_static`。
6. 为建图模式保留明确的 profile，避免未启动定位时缺少 `map→odom`。
7. 在启动检查中输出每对关键 frame 的预期发布者。

**验收标准：**

- 同一时刻不存在两个节点发布同一动态变换。
- `enable_map_odom_tf: false` 时，`/tf` 与 `/tf_static` 均不再出现该定位发布者产生的 `map→odom`。
- 连续定位修正时，TF 监听端无 multiple-authority、外推或旧静态变换覆盖导致的跳变。
- 建图、定位和回放三种模式均有完整且无环的 TF 树。

**回退方式：**

保留独立的 TF profile 开关；出现问题时可恢复旧 launch，但不得长期保留多个权威发布者。

---

### A2. 统一命名空间、话题、frame 和机器路径契约

**优先级：P0**

**涉及位置：**

- `nav2_dog_slam/config/nav2_params*.yaml`
- `nav2_dog_slam/launch/navigation_launch*.py`
- `nav2_dog_slam/launch/lio_nav2_unified*.launch.py`
- `Super-LIO/src/super_lio/launch/Livox_mid360.py`
- `global_config/global_config/__init__.py`
- Web JS 与远端脚本

**已确认问题：**

- 3D YAML 同时存在 `/lio/robo/odom`、`/rkbot/lio/cloud_body` 和相对话题。
- `navigation_launch_3d.py` 声明了 `pointcloud_topic`，但对应参数重写被注释。
- 当前 `DESKTOP-ypat` 的 `global_config` 默认 PCD、2D 地图和 OctoPlanner 路径不存在；工作区 `nav2_params.yaml` 另有未提交的仓库内地图覆盖。实际生效值取决于 launch 是否再次调用配置写入，必须先核对。
- Web 的 `/cmd_vel`、`/goal_pose`、`/initialpose` 使用全局绝对名称，可能绕过命名空间。

**整改步骤：**

1. 为每个 profile 定义一份机器可读的接口清单：`namespace`、`odom`、`cloud`、`scan`、`map`、`cmd_vel`、`frame`。
2. 优先使用相对话题，由 launch 的 namespace 统一展开；确需绝对话题时必须显式命名并做断言。
3. 恢复或删除无效的 launch 参数重写，避免“声明了但不生效”。
4. 将机器相关路径移到本地 profile 或环境变量；启动前检查地图、PCD 和 URDF 是否存在且可读。
5. 对 Web、RViz、命令行脚本使用同一套命名空间规则。
6. 增加 launch 展开后的契约测试，比较发布者与订阅者，而不是只检查 YAML 字符串。

**验收标准：**

- 空命名空间和 `rkbot` 两种模式下，所有关键话题均能正确连接。
- 不存在启动后才发现的地图路径错误。
- `ros2 topic info` 中关键话题的发布者、订阅者数量符合预期。
- Web 目标点、初始位姿和速度不会误发到其他机器人。

---

### A3. 为最终速度输出增加独立失效保护

**优先级：P0**

**涉及位置：**

- Nav2 controller、velocity smoother、behavior server
- LIO、定位、TF 和 OctoPlanner 心跳
- 底盘接收端（需另行确认）

**现状：**

已有 smoother 的 `velocity_timeout` 和零速发布，但不能覆盖 behavior 直接发布 `/cmd_vel`、LIO/TF 停滞或规划线程卡死等全部故障。底盘 MCU 是否另有速度超时也尚未核实。

**整改步骤：**

1. 梳理 `/cmd_vel` 的全部发布者和 remap。
2. 确定唯一最终速度仲裁点，避免多个 watchdog 与 Nav2 互相抢占。
3. 监视：
   -  odom 时间戳和 TF 新鲜度；
   - 点云/定位状态；
   - controller、planner 和 behavior 心跳；
   - 最终速度命令的持续时长与新鲜度。
4. 故障触发后按风险分级：暂停、取消目标、零速；恢复需迟滞和明确条件。
5. 与底盘固件确认通信超时、最后速度保持和急停逻辑。

**验收标准：**

- 停 odom、停 TF、停 planner、杀 controller 四类故障均能在规定时间内输出零速并取消目标。
- 恢复后不会自动突然继续旧目标。
- behavior 恢复/后退动作也经过同一速度仲裁。
- 实车验证在受控条件下进行，并记录实际停车距离和延迟。

---

## 阶段 B：修复传感器输入和导航状态有效性

### B1. 可通行性层增加点云/TF 新鲜度与障碍过期机制

**优先级：P0**

**涉及文件：**

- `traversability_layer/src/traversability_layer.cpp`
- `nav2_dog_slam/config/nav2_params_3d.yaml`

**已确认问题：**

- 空云或 TF 失败时，点云处理直接返回。
- `updateCosts()` 仍可能把层设为 `current_ = true`。
- `persist_cost: true` 时旧障碍可能长期保留。

**整改步骤：**

1. 记录最近一帧有效点云、最近一次成功 TF 和最近一次代价更新时间。
2. 区分“暂时无有效地面点”和“传感器/TF 失效”，不能把空结果一律当作无障碍。
3. 增加 `cloud_timeout`、`tf_timeout`、`cost_ttl` 和可选的机器人位移衰减。
4. 数据过期时明确设置 non-current，或按策略标记未知/清除旧致命代价。
5. 将过期事件上报 BT 或导航监控，触发暂停/取消，而不是仅在层内警告。
6. 为 persistent cost 增加最大保留时间和最大保留距离。

**验收标准：**

- 点云停流后，层状态和导航行为按配置进入过期状态。
- 障碍消失后，旧代价能在限定时间或距离内清除。
- TF 失败期间不会继续把新数据写入错误位置。
- 恢复点云后，代价图能恢复，且不会发生大范围错误清除。

---

### B2. 定位输入清洗、失败状态和诊断

**优先级：P1**

**涉及文件：**

- `lidar_localization_ros2/src/lidar_localization_component.cpp`
- `lidar_localization_ros2/include/lidar_localization/lidar_localization_component.hpp`

**整改步骤：**

1. 在体素化和配准前剔除 NaN/Inf、超距和无效时间戳点；处理过滤后的空云和点数不足。
2. 明确初始配准失败、跟踪失败、退化和人工指定初始位姿四种状态。
3. 自动配准失败时不要静默伪装成有效定位；是否允许按初始猜测继续，应由显式策略控制。
4. 增加限频诊断：最近 fitness、接受/拒绝原因、连续失败数、最近成功时间、点云年龄和尝试耗时。
5. 统一参数热更新语义：
   - 可即时修改的参数直接生效；
   - 需重建配准器/滤波器的参数标记为 reconfigure required；
   - 不支持的修改返回失败，不能只打印 successful。
6. 限制 `/path` 长度和发布复制成本。

**验收标准：**

- NaN、空云和稀疏点不会导致崩溃或异常位姿。
- 初始失败与人工原点降级在日志、状态和 TF 上可区分。
- 长时间运行时 Path 点数和 RSS 不持续线性增长。
- 参数 callback 返回结果与实际行为一致。

---

### B3. 定位 lifecycle 完整化

**优先级：P1**

**整改步骤：**

1. 在点云、odom、定时器、配准和位姿发布入口检查 active 状态。
2. `on_deactivate` 停止不必要的配准、TF 和 Path 发布；如保留订阅，只做有界缓存或直接丢弃。
3. `on_cleanup` 停止定时器、工作线程并释放地图/配准器。
4. 明确 configure、activate、deactivate、cleanup 的幂等性。
5. 对进程崩溃后的重启增加退避、次数上限和地图加载失败诊断，避免重启风暴。

**验收标准：**

- deactivate 后 CPU 下降，不再发布定位 TF/Path。
- 重复 activate/deactivate/cleanup/configure 不重复声明参数、不重复创建回调。
- 地图持续缺失时不会无限快速重启。

---

## 阶段 C：修复 LIO、规划和 PGO 的确定性缺陷

### C1. Super-LIO 存图初始化与运行时参数一致

**优先级：P1**

**涉及文件：**

- `Super-LIO/src/super_lio/src/lio/super_lio.cpp`
- `Super-LIO/src/super_lio/src/ros/ROSWrapper.cpp`

**已确认问题：**

`point_map_` 和 SaveThread 只在启动 `g_save_map=true` 时创建，但参数 callback 允许运行时打开 `save_map`，后续保存路径可能解引用空对象或没有队列消费者。

**整改步骤：**

1. 优先选择简单方案：将 `save_map` 标记为启动只读参数，运行时修改返回 `SetParametersResult(successful=false)`。
2. 如果业务确实需要运行时开启，则实现延迟初始化和线程安全启动，并覆盖并发开关与重复保存。
3. 统一服务名：狗当前配置为 `/map_save_lio`，代码默认值和文档仍有 `/map_save`。
4. 为保存过程增加状态：空闲、保存中、成功、失败、超时；检查输出文件。
5. 保存期间避免无限等待，超时后明确恢复 LIO 或返回失败。

**验收标准：**

- false 启动后运行时打开参数会被明确拒绝，或能安全完成初始化和保存。
- 连续调用保存、保存中再次调用、停止节点等路径均无空指针和死锁。
- 服务名、调用脚本和文档一致。
- PCD 文件存在、非空且可重新加载。

---

### C2. OctoPlanner action、取消、超时与重复初始化

**优先级：P1**

**涉及文件：**

- `OctoPlanner3D-ROS2/src/octo_planner_rviz_node.cpp`
- `OctoPlanner3D-ROS2/planner/src/octo_planner_global_planner.cpp`
- `OctoPlanner3D-ROS2/planner/src/global_planner.cpp`

**整改步骤：**

1. 为 `makePlan/smoothPath` 增加 deadline、取消检查和失败原因；先确认搜索算法哪些循环可安全插入检查。
2. 将耗时规划从单线程 action 回调中移出，或使用多线程 executor；修改前梳理 OctoMap、缓存和 goal handle 的共享数据锁。
3. 明确 `ComputePathThroughPoses` 语义：
   - 支持途经点则逐段规划并拼接；
   - 不支持则返回明确错误，不能只取最后一个点。
4. 插件配置失败时让 lifecycle 进入失败状态，不能在 `is_configured_=false` 时打印 activate 成功。
5. 将参数声明移到一次性初始化，或使用参数检查/已声明判断，保证 cleanup 后可重复 configure。
6. 核查 Nav2 planner server 与独立 Octo action 是否重名，明确实际使用哪一个服务端。
7. 让 `transform_timeout_` 真正用于 TF 查询；统一 `start_z_/goal_z_` 与输入位姿 Z 的叠加语义。

**验收标准：**

- 长规划期间可以取消并接收新目标。
- 不可达目标在限定时间内结束并返回原因。
- 无效 PCD 时 Nav2 不会显示插件已成功激活。
- 连续 cleanup→configure 不抛重复参数声明异常。
- 途经点行为与 action 定义一致。

---

### C3. OctoPlanner 缓存正确性

**优先级：P1**

**整改步骤：**

1. 为 PCD/BT 内容计算哈希，纳入缓存键。
2. 将 `cost_scaling_factor`、机器人半径、分辨率、支撑/膨胀参数和算法版本统一纳入键。
3. 缓存写入采用临时文件加原子 rename，避免崩溃留下半文件。
4. 提供 `force_rebuild` 和缓存诊断信息：命中/未命中原因、地图哈希、参数哈希。
5. 缓存目录不得污染源码目录；路径应可配置。

**验收标准：**

- 同大小、同点数但障碍位置不同的 PCD 不会错误命中旧缓存。
- 只修改代价参数也会使相关缓存失效。
- 损坏或不完整缓存可自动重建。

---

### C4. SC-PGO 在线/离线契约和安装边界

**优先级：P2**

**涉及文件：**

- `SC_PGO_ROS2/config/btc_config.yaml`
- `SC_PGO_ROS2/src/laserPosegraphOptimization.cpp`
- `SC_PGO_ROS2/utils/python/offline_loop_closure.py`
- `SC_PGO_ROS2/CMakeLists.txt`
- `SC_PGO_ROS2/package.xml`

**整改步骤：**

1. 列出 `sc`、`btc`、`odom_only` 在在线和离线链路中的实际支持矩阵。
2. 对未实现在线路径的选项返回配置错误，或明确标注仅离线有效。
3. 将 `loop_z_gate`、PCM、cross-floor 等参数按 online/offline 分组，避免误认为在线已生效。
4. 移除离线入口中的硬编码 install 绝对路径，改为包共享目录、环境变量或命令行参数。
5. 安装 `utils/python` 及必要配置；声明 GTSAM、pybind11 和 Python 依赖。
6. 为数据格式识别、配置转换、z 门控和 PCM 添加小样本测试。

**验收标准：**

- 配置文档与代码行为一致。
- 仅 source install 后可从其他目录运行离线工具。
- 干净环境可解析全部构建依赖。
- 同一 bag 的 online/offline 输出和回环数量可复现。

---

## 阶段 D：构建、部署和运维可复现

### D1. 修正构建脚本与依赖清单

**优先级：P1**

**整改步骤：**

1. `build_ros2.sh` 增加 fail-fast，并记录每个包/阶段的退出码。
2. 删除或设为可选不存在的 `faster_lio`、`direct_lidar_inertial_odometry` 构建项。
3. 补全 `package.xml` 中实际使用的构建、执行和测试依赖，重点核查：
   - Super-LIO：Glog、std_srvs；
   - basic：PCL 版本与 Ubuntu 发行版约束；
   - nav2_dog_slam：MPPI、behaviors、velocity_smoother、pointcloud_to_laserscan、traversability_layer、Octo/LIO/定位相关包；
   - OctoPlanner：PCL、OpenMP。
4. 在干净 Humble 环境执行 rosdep 和 `--packages-up-to` 构建。
5. 检查 OctoPlanner 的安装 RPATH，移除对 build 树的运行时依赖。
6. 检查所有 launch 引用的 Python 脚本和可执行文件是否已安装。

**验收标准：**

- 任一包构建失败时脚本立即失败，不会被最后一条命令掩盖。
- 干净环境可以一条命令完成所需依赖解析与构建。
- 仅保留 install 目录、移开 build 目录后，插件和节点仍可加载运行。
- `colcon test` 能发现真实新增测试，而不是只执行 lint。

---

### D2. 修正 systemd 路径、停止流程和保存收尾

**优先级：P1**

**整改步骤：**

1. 修正 `auto_buildmap.service`、`auto_buildmap.zg.service` 中不存在的根目录脚本路径，实际脚本位于 `scripts/`。
2. 将 service 中的用户、仓库路径、环境文件和地图输出路径参数化。
3. 用 systemd 或独立进程组管理停止顺序，替代宽泛的 `pkill -9 -f`。
4. 停止时先 SIGTERM，并为地图保存、PCD 动态剔除和 rosbag 收尾预留足够时间。
5. 保存完成后校验 PCD/地图/rosbag；失败时返回明确状态。
6. 将 `systemd-analyze verify` 和 Exec 路径存在性检查加入静态测试。

**验收标准：**

- 所有 unit 的 ExecStart/ExecStop 均指向存在且可执行的文件。
- 正常停止不会误杀无关 ROS 进程。
- 地图未保存或文件损坏时，停止结果明确为失败。
- 超时强杀只作为最后手段，并记录原因。

---

### D3. 重新标定 Nav2/BT 超时和速度限制

**优先级：P1**

**整改步骤：**

1. 在配置中注明 Humble 的 BT 超时参数单位；本机实现按毫秒解释。
2. 根据 OctoPlanner 启动和 PCD 加载耗时设置 `wait_for_service_timeout`，不要保留无依据的 10 ms。
3. 将 action server 就绪检查与 launch 延迟启动改为事件驱动或服务等待。
4. 统一 controller、smoother、behavior、goal checker 的速度和停止判据。
5. 对 MPPI、smoother 中明显偏高的速度、减速度和停止阈值进行实车制动标定，不能直接沿用无人机或其他机型数值。

**验收标准：**

- 冷启动加载大地图时，首次导航目标不会因服务等待过短而失败。
- 规划耗时和 BT 超时匹配，超时后能明确失败或重试。
- 实际最大速度、加速度、停车距离符合底盘安全约束。

---

### D4. Web 与远程运维安全

**优先级：P2，但涉及实车运动命令，应在联网前处理**

**整改步骤：**

1. 移除脚本中的明文密码，改用 SSH key、受限账号和 sudo 白名单。
2. 不再默认使用 `StrictHostKeyChecking=no`；固定已知主机指纹。
3. rosbridge 只绑定可信网卡或本机，通过带认证和 TLS 的受控代理暴露。
4. 对 `/cmd_vel`、目标点、初始位姿和地图保存等操作增加权限控制。
5. Web 话题统一继承机器人命名空间。
6. 日志不得输出密码、token、私钥和完整连接凭据。

**验收标准：**

- 未授权网络客户端不能发送运动、重定位或存图命令。
- 仓库扫描不到真实密码和私钥。
- 多机器人环境下 Web 控制不会跨命名空间发布。

---

## 阶段 E：配置治理、测试和仓库清理

### E1. 取消 `global_config` 的 import 副作用

**优先级：P1**

**整改步骤：**

1. 将 `global_config` 改为纯配置读取和路径解析模块。
2. 删除 import 时打开并改写 YAML 的逻辑。
3. 通用 YAML 只保留默认值；机器相关配置使用环境变量、未入库的本地 profile 或部署时生成的文件。
4. launch 通过参数字典或 `RewrittenYaml` 注入路径、namespace、话题和 frame。
5. 对必需配置执行 schema/路径校验，并给出具体字段和主机名。
6. 在迁移期提供一次性 `render_profile.py`（如确有必要），显式生成配置，而不是自动回写源文件。

**验收标准：**

- import 前后所有受跟踪 YAML 的哈希不变。
- 源码目录只读时 launch 仍能运行。
- 多进程同时启动不会竞争改写同一 YAML。
- 切换主机/profile 不需要修改受跟踪源码。

---

### E2. 建立最小自动化回归测试

**优先级：P1**

**建议第一批测试：**

| 包/模块 | 测试内容 |
| --- | --- |
| 主仓配置 | YAML/XML 解析、路径存在、namespace/话题/frame 契约、service Exec 路径 |
| traversability_layer | 空云、NaN、TF 失败、点云超时、代价 TTL、恢复 |
| lidar_localization | 输入清洗、deactivate 行为、TF 开关、参数 callback、Path 长度 |
| OctoPlanner | 缓存键、重复 configure、无效 PCD、途经点、取消与超时 |
| Super-LIO | 存图参数/初始化状态、时间断档和点数边界（可先纯函数测试） |
| SC-PGO | 数据格式识别、配置转换、z 门控、PCM 小样本 |
| 速度仲裁 | 心跳超时、零速、恢复迟滞、唯一写者 |

**CI 建议：**

1. 先跑低成本的静态检查和 Python 测试。
2. 再跑选中包的构建与 CTest。
3. 对固定小型 bag 做回放 smoke test；大地图和实车回归可放在手动 workflow。
4. 保存测试日志、参数哈希和地图版本，避免“测试通过但无法复现输入”。

---

### E3. 清理仓库产物并明确子模块发布流程

**优先级：P2**

**整改步骤：**

1. 盘点已跟踪的 `build/`、`install/`、`log/`、`Log/`、PCD、地图和调试输出。
2. 对需要保留的地图/模型使用 Git LFS、独立数据仓或发布产物，不要混入源码提交。
3. 更新 `.gitignore`，但对已跟踪文件使用单独的 `git rm --cached` 提交，避免与代码修复混杂。
4. 为主仓和子仓库记录：
   - 稳定分支；
   - 验证过的提交；
   - 子模块更新和回退步骤；
   - gitlink 必须由主仓单独提交。
5. 禁止 fresh clone 后直接使用各子仓未经验证的分支最新提交作为部署版本。

**验收标准：**

- fresh clone + submodule update 能得到与部署说明一致的版本。
- 源码提交中不再包含构建产物和临时日志。
- 主仓 `git status` 能清楚区分机器配置、gitlink 和正式代码改动。

---

## 5. 建议实施顺序与提交拆分

以下顺序强调先保证可观测、可回退，再改变运动行为。

| 批次 | 内容 | 建议提交 |
| --- | --- | --- |
| 1 | 静态契约检查、当前 profile 路径清单、回归场景清单 | `test(config): add launch and path contract checks` |
| 2 | TF 唯一权威、`enable_map_odom_tf`、定位 lifecycle | `fix(tf): make localization the sole map-odom authority` |
| 3 | 命名空间/话题统一、机器路径外置 | `fix(launch): unify topics and externalize machine paths` |
| 4 | traversability 新鲜度与代价 TTL | `fix(costmap): invalidate stale cloud and expired obstacles` |
| 5 | 定位输入清洗、诊断、Path 上限 | `fix(localization): reject invalid clouds and bound diagnostics/path` |
| 6 | Super-LIO 存图状态与服务名 | `fix(lio): make map saving lifecycle explicit` |
| 7 | OctoPlanner 配置失败、重复 configure、缓存键 | `fix(planner): harden lifecycle and cache invalidation` |
| 8 | OctoPlanner 取消/超时/途经点 | `feat(planner): support cancellable bounded planning` |
| 9 | 构建依赖、RPATH、脚本 fail-fast | `fix(build): declare runtime deps and fail on build errors` |
| 10 | systemd、停止和存图收尾 | `fix(system): graceful shutdown and validated map save` |
| 11 | BT/速度参数标定 | `fix(nav): align timeouts and velocity limits with chassis` |
| 12 | global_config 去副作用 | `refactor(config): remove import-time YAML mutation` |
| 13 | 清理产物、子模块基线与 CI | `chore(repo): remove generated artifacts and document submodule baseline` |
| 14 | 验证后的子模块 gitlink | `chore(submodule): pin verified component revisions` |

每个代码提交应附带：

- 问题现象和触发条件；
- 修改范围；
- 测试命令和结果；
- 是否改变参数或 TF/话题契约；
- 回放/实车验证情况；
- 回退方法。

## 6. 风险与暂缓事项

以下内容不建议与基础整改同时进行：

1. 一次性升级全部定位算法、GTSAM/small_gicp 或 NDT 架构。
2. 直接移植无人机精准降落、独占 TF、PX4 offboard 和飞行安全状态机。
3. 未标定就采用 XTD 的速度、 voxel、IMU 噪声、规划膨胀和 CPU 绑核参数。
4. 在没有共享数据锁和取消检查的情况下，贸然把 OctoMap 规划改为多线程。
5. 未确认真实触发频率前，引入复杂的自动重定位/恢复状态机。
6. 在没有底盘超时和制动数据时，仅依赖上层 watchdog 保证实车安全。

以下事项需要在实施前进一步确认：

- 当前实际部署使用哪份 YAML、哪个 namespace 和哪个 LIO 算法；
- 底盘 MCU 是否已有 cmd_vel 超时；
- 狗的雷达安装位置、frame 名称和 IMU 外参；
- 地图文件的真实存储位置与发布方式；
- 哪些 Web/远程访问处于可信内网；
- 5 个已前进子模块版本是否已在目标机编译和运行过。

## 7. 完成定义

一轮整改只有同时满足以下条件才可标记完成：

1. 对应问题有源码或运行时复现记录。
2. 有至少一个自动化回归测试，或明确记录无法自动化的原因。
3. 相关 bag/仿真场景通过，关键指标有前后对比。
4. 不引入新的 TF 多权威、话题断链、速度写者竞争或重启风暴。
5. 干净构建、安装目录运行和启动停止流程验证通过。
6. 配置、服务名、话题和回退方式已同步到使用文档。
7. 主仓只提交经过验证的源码、配置和子模块指针，不混入无关机器改动。

## 附录：XTDrone2 可选迁移候选

以下内容来自对 XTDrone2_ego_planner 主仓及子仓库近一年提交的筛选，仅作为独立候选池，不与本计划中的确定性缺陷混为同一批次。移植时应摘取最小相关代码块，不直接合并实验分支。

| 候选 | 参考提交 | 建议落点 | 前置条件与风险 |
| --- | --- | --- | --- |
| Super-LIO IMU 时间断档后的基准恢复 | `36d3329` | `ESKF.cpp` 前向积分时间管理 | 回放 IMU 断流，确认不会产生预测跳变 |
| 点云超过 20000 点的截断与兜底 | `36d3329`、`355c719` | 降采样出口、Observe、地图更新 | 同时检查定长掩码和 `width/height`，避免只改一处 |
| 去畸变陀螺仪减零偏 | `355c719` | Super-LIO 去畸变路径 | 使用同一时刻 ESKF `bg`，核对静止和转向效果 |
| 剔除超出 IMU 覆盖范围的尾部点 | `b528aec` | 点云时间筛选 | 确认自定义点云与 PointCloud2 的时间语义 |
| 定位输入先距离/无效点过滤再体素化 | `e44cd64` | `lidar_localization_component.cpp` | 先补 NaN、空云和稀疏点回归；不能声称 GICP 必现 NDT 崩溃 |
| 定位崩溃恢复和生命周期轮询 | `5303530`、`9769c13` | 狗专用定位 launch 与进程监控 | 限制重启频率，地图持续失败时不得重启风暴 |
| 初始定位失败策略 | `71aac2b` | 定位状态机与 TF 发布 | 必须区分人工原点与自动配准失败，可能改变现有开机行为 |
| 配准 fitness 与失败原因限频诊断 | `14d63f7`、`80c2db3` | 定位点云回调和诊断状态 | 与本计划 B2 合并实施，避免重复日志 |
| 规划连续失败逃逸和墙钟上限 | `54b11b7`、`b426f9e` | OctoPlanner 搜索/action | 与 C2 的取消、deadline 和共享数据锁一起设计 |
| 规划放弃后的零速/心跳思想 | `31df2f8`、`0bb8f0b` | 最终速度仲裁与独立 watchdog | 不得引入多个 `/cmd_vel` 写者，优先实施 A3 |
| 误回环 z 门控、鲁棒核和 PCM | `a5ce287` | SC-PGO 离线/在线回环链路 | 原提交主要涉及离线 Python，阈值需用狗的数据标定 |
| 停图保存与录制收尾校验 | `65471eb`、`49d1a21`、`9cdaa87` | 建图停止脚本和 systemd | 与 D2 合并，保存耗时和文件完整性必须实测 |
| Web Worker 解析 PCD、降采样与点数上限 | `5e81c5a`、`38484cb` | 3D Web 查看器 | 文件接口限制目录，默认只绑定可信网络 |
| 资源遥测和故障注入回归 | `17712ec`、`2d3baa5` | 导航监控与 CI 故障场景 | 先覆盖停帧、TF 过期、规划卡死和 Nav2 崩溃 |

不建议直接迁移：无人机速度/IMU/voxel/规划参数、PX4 offboard 与解锁降落逻辑、精准降落独占 TF、城市 NDT 阈值、实验性 Trust/Anchor/GICP/重力观测机制，以及未经狗数据验证的 CPU 绑核和丢帧策略。
