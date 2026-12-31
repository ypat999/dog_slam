#include "traversability_layer/traversability_layer.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <functional>
#include <omp.h>

PLUGINLIB_EXPORT_CLASS(traversability_layer::TraversabilityLayer, nav2_costmap_2d::Layer)

namespace traversability_layer
{

TraversabilityLayer::TraversabilityLayer()
{
}

TraversabilityLayer::~TraversabilityLayer()
{
}

void TraversabilityLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("TraversabilityLayer: Unable to lock node!");
  }

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("pointcloud_topic", rclcpp::ParameterValue(std::string("/lio/cloud_body_dense")));
  declareParameter("sensor_frame", rclcpp::ParameterValue(std::string("")));
  declareParameter("base_frame", rclcpp::ParameterValue(std::string("base_footprint")));
  declareParameter("max_obstacle_height", rclcpp::ParameterValue(2.0));
  declareParameter("min_obstacle_height", rclcpp::ParameterValue(-0.5));
  declareParameter("max_slope_traversable", rclcpp::ParameterValue(45.0));
  declareParameter("slope_cost_start", rclcpp::ParameterValue(15.0));
  declareParameter("step_height_threshold", rclcpp::ParameterValue(0.15));
  declareParameter("step_down_height_threshold", rclcpp::ParameterValue(0.0));
  declareParameter("height_cost_start", rclcpp::ParameterValue(0.0));
  declareParameter("slope_cost_scale", rclcpp::ParameterValue(5.0));
  declareParameter("height_cost_scale", rclcpp::ParameterValue(10.0));
  declareParameter("lethal_cost_threshold", rclcpp::ParameterValue(254.0));
  declareParameter("observation_persistence", rclcpp::ParameterValue(50));
  declareParameter("cloud_buffer_size", rclcpp::ParameterValue(5));
  declareParameter("publish_slope_map", rclcpp::ParameterValue(false));
  declareParameter("cell_resolution", rclcpp::ParameterValue(0.0));
  declareParameter("num_threads", rclcpp::ParameterValue(0));
  declareParameter("voxel_z_resolution", rclcpp::ParameterValue(0.1));
  declareParameter("ground_hit_threshold", rclcpp::ParameterValue(1));
  declareParameter("free_space_threshold", rclcpp::ParameterValue(1));
  declareParameter("free_space_window", rclcpp::ParameterValue(3));
  declareParameter("interp_search_radius", rclcpp::ParameterValue(3));
  declareParameter("min_interp_neighbors", rclcpp::ParameterValue(2));
  declareParameter("obstacle_ratio_threshold", rclcpp::ParameterValue(0.5));
  declareParameter("obstacle_hit_threshold", rclcpp::ParameterValue(2));
  declareParameter("skip_frames", rclcpp::ParameterValue(0));
  declareParameter("persist_cost", rclcpp::ParameterValue(false));
  declareParameter("trust_interpolated_ground", rclcpp::ParameterValue(true));
  declareParameter("enable_perf_log", rclcpp::ParameterValue(false));
  declareParameter("transform_tolerance", rclcpp::ParameterValue(0.3));
  declareParameter("ground_fill_radius", rclcpp::ParameterValue(0.5));
  declareParameter("ground_fill_height", rclcpp::ParameterValue(0.3));
  declareParameter("terrain_memory", rclcpp::ParameterValue(true));
  declareParameter("terrain_memory_alpha", rclcpp::ParameterValue(0.3));
  declareParameter("terrain_memory_gate", rclcpp::ParameterValue(0.2));
  declareParameter("terrain_memory_max_weight", rclcpp::ParameterValue(10.0));
  declareParameter("max_ground_thickness", rclcpp::ParameterValue(0.2));

  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".pointcloud_topic", pointcloud_topic_);
  node->get_parameter(name_ + ".sensor_frame", sensor_frame_);
  node->get_parameter(name_ + ".base_frame", base_frame_);
  node->get_parameter(name_ + ".max_obstacle_height", max_obstacle_height_);
  node->get_parameter(name_ + ".min_obstacle_height", min_obstacle_height_);
  node->get_parameter(name_ + ".max_slope_traversable", max_slope_traversable_);
  node->get_parameter(name_ + ".slope_cost_start", slope_cost_start_);
  node->get_parameter(name_ + ".step_height_threshold", step_height_threshold_);
  node->get_parameter(name_ + ".step_down_height_threshold", step_down_height_threshold_);
  node->get_parameter(name_ + ".height_cost_start", height_cost_start_);
  node->get_parameter(name_ + ".slope_cost_scale", slope_cost_scale_);
  node->get_parameter(name_ + ".height_cost_scale", height_cost_scale_);
  node->get_parameter(name_ + ".lethal_cost_threshold", lethal_cost_threshold_);
  node->get_parameter(name_ + ".observation_persistence", observation_persistence_int_);
  node->get_parameter(name_ + ".skip_frames", skip_frames_);
  node->get_parameter(name_ + ".persist_cost", persist_cost_);
  node->get_parameter(name_ + ".trust_interpolated_ground", trust_interpolated_ground_);
  node->get_parameter(name_ + ".cloud_buffer_size", cloud_buffer_size_);
  node->get_parameter(name_ + ".publish_slope_map", publish_slope_map_);
  node->get_parameter(name_ + ".cell_resolution", cell_resolution_);
  node->get_parameter(name_ + ".num_threads", num_threads_);
  node->get_parameter(name_ + ".voxel_z_resolution", voxel_z_resolution_);
  node->get_parameter(name_ + ".ground_hit_threshold", ground_hit_threshold_);
  node->get_parameter(name_ + ".free_space_threshold", free_space_threshold_);
  node->get_parameter(name_ + ".free_space_window", free_space_window_);
  node->get_parameter(name_ + ".interp_search_radius", interp_search_radius_);
  node->get_parameter(name_ + ".min_interp_neighbors", min_interp_neighbors_);
  node->get_parameter(name_ + ".obstacle_ratio_threshold", obstacle_ratio_threshold_);
  node->get_parameter(name_ + ".obstacle_hit_threshold", obstacle_hit_threshold_);
  node->get_parameter(name_ + ".enable_perf_log", enable_perf_log_);
  node->get_parameter(name_ + ".transform_tolerance", transform_tolerance_);
  node->get_parameter(name_ + ".ground_fill_radius", ground_fill_radius_);
  node->get_parameter(name_ + ".ground_fill_height", ground_fill_height_);
  node->get_parameter(name_ + ".terrain_memory", terrain_memory_);
  node->get_parameter(name_ + ".terrain_memory_alpha", terrain_memory_alpha_);
  node->get_parameter(name_ + ".terrain_memory_gate", terrain_memory_gate_);
  node->get_parameter(name_ + ".terrain_memory_max_weight", terrain_memory_max_weight_);
  node->get_parameter(name_ + ".max_ground_thickness", max_ground_thickness_);

  if (num_threads_ > 0) {
    omp_set_num_threads(num_threads_);
  } else if (num_threads_ == -1) {
    omp_set_num_threads(1);
  }

  last_perf_log_ = node->now();

  max_slope_traversable_ = max_slope_traversable_ * M_PI / 180.0;
  slope_cost_start_ = slope_cost_start_ * M_PI / 180.0;

  // 下落（step down）容限：未显式配置时默认取上台阶阈值的 2 倍
  if (step_down_height_threshold_ <= 0.0) {
    step_down_height_threshold_ = 2.0 * step_height_threshold_;
  }
  if (step_down_height_threshold_ < step_height_threshold_) {
    step_down_height_threshold_ = step_height_threshold_;
  }

  if (cell_resolution_ <= 0.0) {
    nav2_costmap_2d::Costmap2D * master_grid = layered_costmap_->getCostmap();
    cell_resolution_ = master_grid->getResolution();
  }

  RCLCPP_INFO(
    node->get_logger(),
    "TraversabilityLayer(v3d): step_height=%.3f, step_down=%.3f, max_slope=%.1fdeg, slope_start=%.1fdeg, "
    "topic=%s, sensor_frame=%s, base_frame=%s, cell_res=%.3f, voxel_z_res=%.3f, z_range=[%.1f,%.1f], "
    "ground_hit_thr=%d, free_space_thr=%d, free_space_win=%d, "
    "interp_radius=%d, min_interp=%d, obstacle_ratio_thr=%.2f, obstacle_hit_thr=%d, num_threads=%d, "
    "obs_persistence=%d(ticks), skip_frames=%d, persist_cost=%d, trust_interp=%d",
    step_height_threshold_, step_down_height_threshold_, max_slope_traversable_ * 180.0 / M_PI,
    slope_cost_start_ * 180.0 / M_PI, pointcloud_topic_.c_str(),
    sensor_frame_.c_str(), base_frame_.c_str(),
    cell_resolution_, voxel_z_resolution_, min_obstacle_height_, max_obstacle_height_,
    ground_hit_threshold_, free_space_threshold_, free_space_window_,
    interp_search_radius_, min_interp_neighbors_,
    obstacle_ratio_threshold_, obstacle_hit_threshold_, num_threads_,
    observation_persistence_int_, skip_frames_,
    static_cast<int>(persist_cost_), static_cast<int>(trust_interpolated_ground_));

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  rclcpp::QoS cloud_qos(rclcpp::KeepLast(static_cast<size_t>(cloud_buffer_size_)));
  cloud_qos.best_effort();
  cloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    pointcloud_topic_, cloud_qos,
    std::bind(&TraversabilityLayer::pointCloudCallback, this, std::placeholders::_1));

  if (publish_slope_map_) {
    slope_pub_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "slope_map", rclcpp::QoS(1));
  }

  matchSize();

  current_ = true;
}

void TraversabilityLayer::matchSize()
{
  nav2_costmap_2d::Costmap2D * master_grid = layered_costmap_->getCostmap();

  setDefaultValue(nav2_costmap_2d::NO_INFORMATION);

  resizeMap(master_grid->getSizeInCellsX(), master_grid->getSizeInCellsY(),
            master_grid->getResolution(),
            master_grid->getOriginX(), master_grid->getOriginY());

  costmap_size_x_ = master_grid->getSizeInCellsX();
  costmap_size_y_ = master_grid->getSizeInCellsY();
  costmap_ox_ = master_grid->getOriginX();
  costmap_oy_ = master_grid->getOriginY();
  costmap_res_ = master_grid->getResolution();

  // 安全边界：极速 2m/s，点云 10Hz
  // 每 tick 最大位移 = 2/10 = 0.2m
  // half_margin 需要覆盖 max(observation_persistence, skip_frames+1) ticks 的位移
  double travel_per_tick = 2.0 / 10.0;
  int max_ticks = std::max(observation_persistence_int_, skip_frames_ + 1);
  int half_margin = static_cast<int>(std::ceil(max_ticks * travel_per_tick / cell_resolution_)) + 2;
  half_margin_ = half_margin;
  int margin_cells = 2 * half_margin;

  ground_size_x_ = costmap_size_x_ + static_cast<unsigned int>(margin_cells);
  ground_size_y_ = costmap_size_y_ + static_cast<unsigned int>(margin_cells);

  RCLCPP_INFO(
    rclcpp::get_logger("traversability_layer"),
    "[TraversabilityLayer] matchSize: costmap=%dx%d, cache=%dx%d, margin=%d cells (%.2fm per side)",
    costmap_size_x_, costmap_size_y_,
    ground_size_x_, ground_size_y_,
    half_margin_, half_margin_ * cell_resolution_);

  ground_map_.assign(ground_size_x_ * ground_size_y_, GroundCell{});

  // 地形高度记忆（始终分配，随滚动窗口平移）
  terrain_memory_grid_.assign(ground_size_x_ * ground_size_y_, TerrainMemoryCell{});
  terrain_memory_backbuffer_.clear();

  // 永久 cost 记忆
  if (persist_cost_) {
    persistent_cost_map_.assign(ground_size_x_ * ground_size_y_, PersistentCostCell{});
  }
}

void TraversabilityLayer::pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  // 阶段1: TF查找 + 点云变换 + footprint过滤（不持锁，避免阻塞updateCosts）
  // TF buffer 是线程安全的，footprint 是只读的
  static auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);

  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::fromROSMsg(*msg, *cloud);

  RCLCPP_DEBUG_THROTTLE(
    rclcpp::get_logger("traversability_layer"), *clock, 2000,
    "[TraversabilityLayer] Received cloud: %zu points, frame_id=%s",
    cloud->size(), msg->header.frame_id.c_str());

  if (cloud->empty()) {
    RCLCPP_WARN(rclcpp::get_logger("traversability_layer"), "[TraversabilityLayer] Cloud is empty!");
    return;
  }

  std::string target_frame = layered_costmap_->getGlobalFrameID();
  std::string source_frame = msg->header.frame_id;

  if (!sensor_frame_.empty() && sensor_frame_ != "") {
    source_frame = sensor_frame_;
  }

  geometry_msgs::msg::TransformStamped transform;

  // 使用点云时间戳查询TF，避免2m/s下的位置漂移
  // 不再fallback到TimePointZero：fallback会使用最新TF导致0.2m位置偏移
  try {
    transform = tf_buffer_->lookupTransform(
      target_frame, source_frame, msg->header.stamp,
      tf2::durationFromSec(transform_tolerance_));
  } catch (tf2::TransformException & ex) {
    static int tf_fail_count = 0;
    tf_fail_count++;
    RCLCPP_WARN_THROTTLE(
      rclcpp::get_logger("traversability_layer"), *clock, 2000,
      "[TraversabilityLayer] TF at cloud timestamp failed (%.3fs old, #%d failures), "
      "dropping frame: %s",
      (clock->now().seconds() - msg->header.stamp.sec - msg->header.stamp.nanosec * 1e-9),
      tf_fail_count, ex.what());
    return;
  }

  double tx = transform.transform.translation.x;
  double ty = transform.transform.translation.y;
  double tz = transform.transform.translation.z;

  double base_z = tz;
  double base_ox = tx, base_oy = ty;
  double base_qx = 0.0, base_qy = 0.0, base_qz = 0.0, base_qw = 1.0;
  if (!base_frame_.empty()) {
    try {
      // 同样使用 transform_tolerance_ 参数，应对 fast_tf 模式
      // 不再 fallback 到 TimePointZero，避免 base_frame 也漂移
      auto base_tf = tf_buffer_->lookupTransform(
        target_frame, base_frame_, msg->header.stamp,
        tf2::durationFromSec(transform_tolerance_));
      base_z = base_tf.transform.translation.z;
      base_ox = base_tf.transform.translation.x;
      base_oy = base_tf.transform.translation.y;
      base_qx = base_tf.transform.rotation.x;
      base_qy = base_tf.transform.rotation.y;
      base_qz = base_tf.transform.rotation.z;
      base_qw = base_tf.transform.rotation.w;
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        rclcpp::get_logger("traversability_layer"), *clock, 5000,
        "[TraversabilityLayer] Base TF failed, using sensor pose: %s", ex.what());
    }
  }

  double qx = transform.transform.rotation.x;
  double qy = transform.transform.rotation.y;
  double qz = transform.transform.rotation.z;
  double qw = transform.transform.rotation.w;

  double r00 = 1.0 - 2.0 * (qy * qy + qz * qz);
  double r01 = 2.0 * (qx * qy - qz * qw);
  double r02 = 2.0 * (qx * qz + qy * qw);
  double r10 = 2.0 * (qx * qy + qz * qw);
  double r11 = 1.0 - 2.0 * (qx * qx + qz * qz);
  double r12 = 2.0 * (qy * qz - qx * qw);
  double r20 = 2.0 * (qx * qz - qy * qw);
  double r21 = 2.0 * (qy * qz + qx * qw);
  double r22 = 1.0 - 2.0 * (qx * qx + qy * qy);

  Point3D sensor_pos{tx, ty, tz};
  std::vector<Point3D> transformed_cloud;
  transformed_cloud.reserve(cloud->size());

  auto perf_t0 = std::chrono::high_resolution_clock::now();

  int filtered_count = 0;
  for (const auto & pt : cloud->points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      filtered_count++;
      continue;
    }

    double x_global = r00 * pt.x + r01 * pt.y + r02 * pt.z + tx;
    double y_global = r10 * pt.x + r11 * pt.y + r12 * pt.z + ty;
    double z_global = r20 * pt.x + r21 * pt.y + r22 * pt.z + tz;

    double z_base_relative = z_global - base_z;
    if (z_base_relative > max_obstacle_height_ || z_base_relative < min_obstacle_height_) {
      filtered_count++;
      continue;
    }

    transformed_cloud.push_back({x_global, y_global, z_global});
  }

  auto perf_t1 = std::chrono::high_resolution_clock::now();

  RCLCPP_DEBUG_THROTTLE(
    rclcpp::get_logger("traversability_layer"), *clock, 2000,
    "[TraversabilityLayer] After transform: %zu kept, %d filtered",
    transformed_cloud.size(), filtered_count);

  // 过滤掉落在机器人 footprint 内的点（激光打到机身）
  // footprint 在初始化时设置，运行时只读
  {
    std::vector<geometry_msgs::msg::Point> footprint = layered_costmap_->getFootprint();
    if (footprint.size() >= 3) {
      // 计算 base_footprint 在 odom 下的朝向
      double cos_yaw = 1.0 - 2.0 * (base_qy * base_qy + base_qz * base_qz);
      double sin_yaw = 2.0 * (base_qx * base_qy + base_qw * base_qz);

      // 将 footprint 变换到 odom 坐标系，同时计算 AABB
      std::vector<Point3D> fp_odom;
      fp_odom.reserve(footprint.size());
      double fp_min_x = std::numeric_limits<double>::max();
      double fp_max_x = std::numeric_limits<double>::lowest();
      double fp_min_y = std::numeric_limits<double>::max();
      double fp_max_y = std::numeric_limits<double>::lowest();
      for (const auto & pt : footprint) {
        double xo = base_ox + static_cast<double>(pt.x) * cos_yaw -
                              static_cast<double>(pt.y) * sin_yaw;
        double yo = base_oy + static_cast<double>(pt.x) * sin_yaw +
                              static_cast<double>(pt.y) * cos_yaw;
        fp_odom.push_back({xo, yo, 0.0});
        fp_min_x = std::min(fp_min_x, xo);
        fp_max_x = std::max(fp_max_x, xo);
        fp_min_y = std::min(fp_min_y, yo);
        fp_max_y = std::max(fp_max_y, yo);
      }

      // 凸多边形点内判断（叉积同号法）
      auto pointInConvexPolygon = [&fp_odom](double px, double py) -> bool {
        int n = static_cast<int>(fp_odom.size());
        bool sign_set = false;
        bool ref_sign = false;
        for (int i = 0; i < n; i++) {
          int j = (i + 1) % n;
          double cross =
            (fp_odom[j].x - fp_odom[i].x) * (py - fp_odom[i].y) -
            (fp_odom[j].y - fp_odom[i].y) * (px - fp_odom[i].x);
          if (cross == 0.0) continue;
          bool cur_sign = cross > 0;
          if (!sign_set) {
            ref_sign = cur_sign;
            sign_set = true;
          } else if (ref_sign != cur_sign) {
            return false;
          }
        }
        return true;
      };

      size_t before = transformed_cloud.size();
      auto it = std::remove_if(transformed_cloud.begin(), transformed_cloud.end(),
        [&](const Point3D & pt) {
          // 先用 AABB 粗筛
          if (pt.x < fp_min_x || pt.x > fp_max_x ||
              pt.y < fp_min_y || pt.y > fp_max_y) {
            return false;
          }
          return pointInConvexPolygon(pt.x, pt.y);
        });
      transformed_cloud.erase(it, transformed_cloud.end());
      int fp_filtered = static_cast<int>(before - transformed_cloud.size());
      filtered_count += fp_filtered;
      if (fp_filtered > 0) {
        RCLCPP_DEBUG(
          rclcpp::get_logger("traversability_layer"),
          "[TraversabilityLayer] Footprint filtered %d points", fp_filtered);
      }
    }
  }

  // 阶段2: 数据更新 + 计算（持锁，保护共享数据）
  std::lock_guard<std::mutex> lock(mutex_);
  cloud_received_++;

  // 更新成员变量供后续模块使用
  sensor_global_x_ = tx;
  sensor_global_y_ = ty;
  sensor_global_z_ = tz;
  base_global_x_ = base_ox;
  base_global_y_ = base_oy;
  base_global_z_ = base_z;

  // 按 odom 坐标更新 voxel grid（每帧都累积点云数据）
  updateVoxelGrid(transformed_cloud, sensor_pos);
  auto perf_t2 = std::chrono::high_resolution_clock::now();

  // 跳帧逻辑：skip_frames > 0 时，仅每 N+1 帧执行一次完整计算
  frame_counter_++;
  bool do_compute = true;
  if (skip_frames_ > 0) {
    do_compute = (frame_counter_ % static_cast<uint16_t>(skip_frames_ + 1) == 1);
  }

  if (do_compute) {
    // 在缓存中计算 ground map 和 cost（先计算，再衰减）
    extractGroundInCache();
    updateTerrainMemory();  // 融合地形高度记忆，并回填当前帧缺测的格子
    fillGroundNearRobot();  // 填充机器人周围地面，消除盲区断层
    auto perf_t3 = std::chrono::high_resolution_clock::now();
    interpolateGround();
    auto perf_t4 = std::chrono::high_resolution_clock::now();
    computeGroundSlope();
    auto perf_t5 = std::chrono::high_resolution_clock::now();

    // 累加各模块耗时
    if (enable_perf_log_) {
      perf_cloud_transform_ms_ += std::chrono::duration<double, std::milli>(perf_t1 - perf_t0).count();
      perf_voxel_grid_ms_ += std::chrono::duration<double, std::milli>(perf_t2 - perf_t1).count();
      perf_extract_ground_ms_ += std::chrono::duration<double, std::milli>(perf_t3 - perf_t2).count();
      perf_interpolate_ms_ += std::chrono::duration<double, std::milli>(perf_t4 - perf_t3).count();
      perf_slope_ms_ += std::chrono::duration<double, std::milli>(perf_t5 - perf_t4).count();
      perf_frame_count_++;
    }
    compute_counter_++;
  }

  // 每帧都衰减体素，不受跳帧影响
  // observation_persistence 控制体素存活的实际点云到达帧数
  if (enable_perf_log_) {
    auto perf_tick_start = std::chrono::high_resolution_clock::now();
    tickVoxelGrid();
    auto perf_t6 = std::chrono::high_resolution_clock::now();
    perf_tick_voxel_ms_ += std::chrono::duration<double, std::milli>(perf_t6 - perf_tick_start).count();
    // 计算帧统计总耗时（从点云变换到 tick 结束的完整流水线）
    if (do_compute) {
      perf_total_ms_ += std::chrono::duration<double, std::milli>(perf_t6 - perf_t0).count();
    }
  } else {
    tickVoxelGrid();
  }

  cloud_processed_++;
  cloud_updated_ = true;

  RCLCPP_DEBUG_THROTTLE(
    rclcpp::get_logger("traversability_layer"), *clock, 2000,
    "[TraversabilityLayer] Cloud: received=%u processed=%u frame=%u compute=%u pts=%zu do_compute=%d",
    cloud_received_, cloud_processed_, static_cast<unsigned int>(frame_counter_),
    compute_counter_, transformed_cloud.size(), static_cast<int>(do_compute));
}

void TraversabilityLayer::shiftVoxelGrid(int shift_x, int shift_y)
{
  if (shift_x == 0 && shift_y == 0) return;

  // 使用 backbuffer 避免每次 shift 重新分配大块内存
  size_t total_voxels = static_cast<size_t>(voxel_size_x_) *
                        static_cast<size_t>(voxel_size_y_) *
                        static_cast<size_t>(voxel_size_z_);
  if (voxel_grid_backbuffer_.size() != total_voxels) {
    voxel_grid_backbuffer_.assign(total_voxels, VoxelData{});
  } else {
    std::fill(voxel_grid_backbuffer_.begin(), voxel_grid_backbuffer_.end(), VoxelData{});
  }

#pragma omp parallel for collapse(2) schedule(static)
  for (int ny = 0; ny < static_cast<int>(voxel_size_y_); ny++) {
    for (int nx = 0; nx < static_cast<int>(voxel_size_x_); nx++) {
      int old_x = nx - shift_x;
      int old_y = ny - shift_y;

      if (old_x < 0 || old_x >= static_cast<int>(voxel_size_x_) ||
          old_y < 0 || old_y >= static_cast<int>(voxel_size_y_))
      {
        continue;
      }

      for (unsigned int iz = 0; iz < voxel_size_z_; iz++) {
        size_t new_idx = voxelIndex(
          static_cast<unsigned int>(nx),
          static_cast<unsigned int>(ny), iz);
        size_t old_idx = voxelIndex(
          static_cast<unsigned int>(old_x),
          static_cast<unsigned int>(old_y), iz);
        voxel_grid_backbuffer_[new_idx] = voxel_grid_[old_idx];
      }
    }
  }

  voxel_grid_.swap(voxel_grid_backbuffer_);
}

void TraversabilityLayer::shiftGroundMap(int shift_x, int shift_y)
{
  if (shift_x == 0 && shift_y == 0) return;

  // 使用 backbuffer 避免每次 shift 重新分配大块内存
  size_t total_cells = ground_size_x_ * ground_size_y_;
  if (ground_map_backbuffer_.size() != total_cells) {
    ground_map_backbuffer_.assign(total_cells, GroundCell{});
  } else {
    std::fill(ground_map_backbuffer_.begin(), ground_map_backbuffer_.end(), GroundCell{});
  }

#pragma omp parallel for collapse(2) schedule(static)
  for (int ny = 0; ny < static_cast<int>(ground_size_y_); ny++) {
    for (int nx = 0; nx < static_cast<int>(ground_size_x_); nx++) {
      int old_x = nx - shift_x;
      int old_y = ny - shift_y;
      if (old_x < 0 || old_x >= static_cast<int>(ground_size_x_) ||
          old_y < 0 || old_y >= static_cast<int>(ground_size_y_))
      {
        continue;
      }
      size_t new_idx = static_cast<size_t>(ny) * ground_size_x_ + static_cast<size_t>(nx);
      size_t old_idx = static_cast<size_t>(old_y) * ground_size_x_ + static_cast<size_t>(old_x);
      ground_map_backbuffer_[new_idx] = std::move(ground_map_[old_idx]);
    }
  }
  ground_map_.swap(ground_map_backbuffer_);
}

void TraversabilityLayer::shiftTerrainMemory(int shift_x, int shift_y)
{
  if (shift_x == 0 && shift_y == 0) return;

  size_t total_cells = ground_size_x_ * ground_size_y_;
  if (terrain_memory_backbuffer_.size() != total_cells) {
    terrain_memory_backbuffer_.assign(total_cells, TerrainMemoryCell{});
  } else {
    std::fill(terrain_memory_backbuffer_.begin(), terrain_memory_backbuffer_.end(),
              TerrainMemoryCell{});
  }

#pragma omp parallel for collapse(2) schedule(static)
  for (int ny = 0; ny < static_cast<int>(ground_size_y_); ny++) {
    for (int nx = 0; nx < static_cast<int>(ground_size_x_); nx++) {
      int old_x = nx - shift_x;
      int old_y = ny - shift_y;
      if (old_x < 0 || old_x >= static_cast<int>(ground_size_x_) ||
          old_y < 0 || old_y >= static_cast<int>(ground_size_y_))
      {
        continue;
      }
      size_t new_idx = static_cast<size_t>(ny) * ground_size_x_ + static_cast<size_t>(nx);
      size_t old_idx = static_cast<size_t>(old_y) * ground_size_x_ + static_cast<size_t>(old_x);
      terrain_memory_backbuffer_[new_idx] = terrain_memory_grid_[old_idx];
    }
  }
  terrain_memory_grid_.swap(terrain_memory_backbuffer_);
}

void TraversabilityLayer::expandVoxelGridZ(double new_z_lo, double new_z_hi)
{
  unsigned int new_size_z = static_cast<unsigned int>(
    std::ceil((new_z_hi - new_z_lo) / voxel_z_resolution_));
  if (new_size_z < 1) new_size_z = 1;

  if (new_size_z == voxel_size_z_ &&
      std::abs(new_z_lo - voxel_z_origin_) < voxel_z_resolution_ * 0.5)
  {
    return;
  }

  int z_offset = static_cast<int>(
    std::round((voxel_z_origin_ - new_z_lo) / voxel_z_resolution_));

  std::vector<VoxelData> new_grid(
    static_cast<size_t>(voxel_size_x_) *
    static_cast<size_t>(voxel_size_y_) *
    static_cast<size_t>(new_size_z), VoxelData{});

#pragma omp parallel for collapse(2) schedule(static)
  for (int y = 0; y < static_cast<int>(voxel_size_y_); y++) {
    for (int x = 0; x < static_cast<int>(voxel_size_x_); x++) {
      for (unsigned int old_iz = 0; old_iz < voxel_size_z_; old_iz++) {
        int new_iz = static_cast<int>(old_iz) + z_offset;
        if (new_iz < 0 || new_iz >= static_cast<int>(new_size_z)) continue;

        size_t old_idx = voxelIndex(
          static_cast<unsigned int>(x),
          static_cast<unsigned int>(y), old_iz);
        size_t new_idx = static_cast<size_t>(new_iz) *
          static_cast<size_t>(voxel_size_x_) *
          static_cast<size_t>(voxel_size_y_) +
          static_cast<size_t>(y) * static_cast<size_t>(voxel_size_x_) +
          static_cast<size_t>(x);
        new_grid[new_idx] = voxel_grid_[old_idx];
      }
    }
  }

  voxel_grid_ = std::move(new_grid);
  voxel_z_origin_ = new_z_lo;
  voxel_size_z_ = new_size_z;
}

void TraversabilityLayer::shrinkVoxelGridZ(double new_z_lo, double new_z_hi)
{
  unsigned int new_size_z = static_cast<unsigned int>(
    std::ceil((new_z_hi - new_z_lo) / voxel_z_resolution_));
  if (new_size_z < 1) new_size_z = 1;

  // 新范围已包含在当前范围内才执行收缩
  if (new_z_lo < voxel_z_origin_ - voxel_z_resolution_ * 0.5 ||
      new_z_hi > voxel_z_origin_ + voxel_size_z_ * voxel_z_resolution_ + voxel_z_resolution_ * 0.5)
  {
    return;
  }

  int z_offset = static_cast<int>(
    std::round((voxel_z_origin_ - new_z_lo) / voxel_z_resolution_));

  // 使用 backbuffer 避免重新分配
  size_t total_voxels = static_cast<size_t>(voxel_size_x_) *
                        static_cast<size_t>(voxel_size_y_) *
                        static_cast<size_t>(new_size_z);
  if (voxel_grid_backbuffer_.size() != total_voxels) {
    voxel_grid_backbuffer_.assign(total_voxels, VoxelData{});
  } else {
    std::fill(voxel_grid_backbuffer_.begin(), voxel_grid_backbuffer_.end(), VoxelData{});
  }

#pragma omp parallel for collapse(2) schedule(static)
  for (int y = 0; y < static_cast<int>(voxel_size_y_); y++) {
    for (int x = 0; x < static_cast<int>(voxel_size_x_); x++) {
      for (unsigned int old_iz = 0; old_iz < voxel_size_z_; old_iz++) {
        int new_iz = static_cast<int>(old_iz) + z_offset;
        if (new_iz < 0 || new_iz >= static_cast<int>(new_size_z)) continue;

        size_t old_idx = voxelIndex(
          static_cast<unsigned int>(x),
          static_cast<unsigned int>(y), old_iz);
        size_t new_idx = static_cast<size_t>(new_iz) *
          static_cast<size_t>(voxel_size_x_) *
          static_cast<size_t>(voxel_size_y_) +
          static_cast<size_t>(y) * static_cast<size_t>(voxel_size_x_) +
          static_cast<size_t>(x);
        voxel_grid_backbuffer_[new_idx] = voxel_grid_[old_idx];
      }
    }
  }

  voxel_grid_.swap(voxel_grid_backbuffer_);
  voxel_z_origin_ = new_z_lo;
  voxel_size_z_ = new_size_z;

  RCLCPP_INFO(
    rclcpp::get_logger("traversability_layer"),
    "[TraversabilityLayer] shrinkVoxelGridZ: z_range=[%.2f,%.2f] -> [%.2f,%.2f], size_z=%u",
    voxel_z_origin_, voxel_z_origin_ + voxel_size_z_ * voxel_z_resolution_,
    new_z_lo, new_z_hi, new_size_z);
}

void TraversabilityLayer::updateVoxelGrid(
  const std::vector<Point3D> & transformed_pts,
  const Point3D & sensor_pos)
{
  unsigned int new_size_x = ground_size_x_;
  unsigned int new_size_y = ground_size_y_;

  // 在修改之前保存前一次状态，用于位移 persistent_cost_map_
  bool prev_voxel_valid = voxel_grid_valid_;
  double prev_voxel_ox = voxel_ox_;
  double prev_voxel_oy = voxel_oy_;

  if (observation_persistence_int_ <= 0) {
    voxel_grid_valid_ = false;
  }

  double z_min_world = std::numeric_limits<double>::max();
  double z_max_world = std::numeric_limits<double>::lowest();
  double cur_base_z = base_global_z_;

#pragma omp parallel for reduction(min:z_min_world) reduction(max:z_max_world)
  for (int i = 0; i < static_cast<int>(transformed_pts.size()); i++) {
    if (transformed_pts[i].z < z_min_world) z_min_world = transformed_pts[i].z;
    if (transformed_pts[i].z > z_max_world) z_max_world = transformed_pts[i].z;
  }
  if (sensor_pos.z < z_min_world) z_min_world = sensor_pos.z;
  if (sensor_pos.z > z_max_world) z_max_world = sensor_pos.z;

  double z_lo = std::min(z_min_world, cur_base_z + min_obstacle_height_) - voxel_z_resolution_;
  double z_hi = std::max(z_max_world, cur_base_z + max_obstacle_height_) + voxel_z_resolution_;

  // 计算缓存区域的原点，与 updateBounds 保持一致，直接查 master_grid
  // 不依赖 costmap_ox_/costmap_oy_（可能滞后一帧）
  double cache_ox = costmap_ox_ - half_margin_ * cell_resolution_;
  double cache_oy = costmap_oy_ - half_margin_ * cell_resolution_;

  if (!voxel_grid_valid_ ||
      new_size_x != voxel_size_x_ || new_size_y != voxel_size_y_) {
    // 计算新旧 origin 的整 cell 偏移，用于移位 ground_map_ 和 persistent_cost_map_
    int init_shift_x = 0, init_shift_y = 0;
    if (prev_voxel_valid) {
      init_shift_x = static_cast<int>(std::round((prev_voxel_ox - cache_ox) / cell_resolution_));
      init_shift_y = static_cast<int>(std::round((prev_voxel_oy - cache_oy) / cell_resolution_));
    }

    voxel_size_x_ = new_size_x;
    voxel_size_y_ = new_size_y;
    voxel_z_origin_ = z_lo;
    voxel_ox_ = cache_ox;
    voxel_oy_ = cache_oy;
    voxel_size_z_ = static_cast<unsigned int>(
      std::ceil((z_hi - z_lo) / voxel_z_resolution_));
    if (voxel_size_z_ < 1) voxel_size_z_ = 1;

    size_t total_voxels = static_cast<size_t>(voxel_size_x_) *
                          static_cast<size_t>(voxel_size_y_) *
                          static_cast<size_t>(voxel_size_z_);
    voxel_grid_.assign(total_voxels, VoxelData{});
    voxel_grid_valid_ = true;

    // 移位 ground_map_ 和 persistent_cost_map_，使其与新 voxel_ox_ 对齐
    if (init_shift_x != 0 || init_shift_y != 0) {
      shiftGroundMap(init_shift_x, init_shift_y);
      shiftTerrainMemory(init_shift_x, init_shift_y);
      if (persist_cost_) {
        shiftPersistentCostMap(init_shift_x, init_shift_y);
      }
    }
  } else {
    // 滚动窗口的移位现在由 updateBounds 统一管理
    // 这里只需要检查 Z 轴扩展或收缩
    bool z_expand = false;
    if (z_lo < voxel_z_origin_ - voxel_z_resolution_ * 0.5) z_expand = true;
    if (z_hi > voxel_z_origin_ + voxel_size_z_ * voxel_z_resolution_ + voxel_z_resolution_ * 0.5) z_expand = true;

    if (z_expand) {
      double expanded_z_lo = std::min(z_lo, voxel_z_origin_);
      double expanded_z_hi = std::max(z_hi, voxel_z_origin_ + voxel_size_z_ * voxel_z_resolution_);
      expandVoxelGridZ(expanded_z_lo, expanded_z_hi);
    } else {
      // Z 轴收缩：当当前 z 范围远大于实际需要时（>2倍），缩小防止长期膨胀
      // 场景：机器狗上下楼梯后回到平地，z 范围应回缩
      double current_z_hi = voxel_z_origin_ + voxel_size_z_ * voxel_z_resolution_;
      double current_range = current_z_hi - voxel_z_origin_;
      double desired_range = z_hi - z_lo;
      if (current_range > desired_range * 2.0 && desired_range > 0.0) {
        shrinkVoxelGridZ(z_lo, z_hi);
      }
    }
  }

  double inv_cell_res = 1.0 / cell_resolution_;
  double inv_vz_res = 1.0 / voxel_z_resolution_;
  double vox_ox = voxel_ox_;
  double vox_oy = voxel_oy_;

  int n_threads = omp_get_max_threads();
  struct ThreadLocalHit { size_t idx; bool is_hit; };
  std::vector<std::vector<ThreadLocalHit>> thread_buffers(n_threads);

  for (int t = 0; t < n_threads; t++) {
    thread_buffers[t].reserve(512);
  }

#pragma omp parallel
  {
    int tid = omp_get_thread_num();
    auto & local_buf = thread_buffers[tid];

#pragma omp for schedule(dynamic, 512) nowait
    for (int pi = 0; pi < static_cast<int>(transformed_pts.size()); pi++)
    {
      const auto & pt = transformed_pts[pi];
      const auto & sp = sensor_pos;

      int ix = static_cast<int>(std::floor((pt.x - vox_ox) * inv_cell_res));
      int iy = static_cast<int>(std::floor((pt.y - vox_oy) * inv_cell_res));
      int iz = static_cast<int>(std::floor((pt.z - voxel_z_origin_) * inv_vz_res));

      if (ix < 0 || ix >= static_cast<int>(voxel_size_x_) ||
          iy < 0 || iy >= static_cast<int>(voxel_size_y_) ||
          iz < 0 || iz >= static_cast<int>(voxel_size_z_))
      {
        continue;
      }

      size_t hit_idx = voxelIndex(
        static_cast<unsigned int>(ix),
        static_cast<unsigned int>(iy),
        static_cast<unsigned int>(iz));

      local_buf.push_back({hit_idx, true});

      int six = static_cast<int>(std::floor((sp.x - vox_ox) * inv_cell_res));
      int siy = static_cast<int>(std::floor((sp.y - vox_oy) * inv_cell_res));
      int siz = static_cast<int>(std::floor((sp.z - voxel_z_origin_) * inv_vz_res));

      six = std::max(0, std::min(six, static_cast<int>(voxel_size_x_) - 1));
      siy = std::max(0, std::min(siy, static_cast<int>(voxel_size_y_) - 1));
      siz = std::max(0, std::min(siz, static_cast<int>(voxel_size_z_) - 1));

      double dx = pt.x - sp.x;
      double dy = pt.y - sp.y;
      double dz = pt.z - sp.z;
      double ray_len = std::sqrt(dx * dx + dy * dy + dz * dz);

      if (ray_len < 1e-6) continue;

      double min_step = std::min(cell_resolution_, voxel_z_resolution_);
      int n_steps = static_cast<int>(std::ceil(ray_len / (min_step * 0.75)));
      double step_dx = dx / static_cast<double>(n_steps);
      double step_dy = dy / static_cast<double>(n_steps);
      double step_dz = dz / static_cast<double>(n_steps);

      int prev_ix = six, prev_iy = siy, prev_iz = siz;

      for (int s = 1; s < n_steps; s++) {
        double cx = sp.x + s * step_dx;
        double cy = sp.y + s * step_dy;
        double cz = sp.z + s * step_dz;

        int cix = static_cast<int>(std::floor((cx - vox_ox) * inv_cell_res));
        int ciy = static_cast<int>(std::floor((cy - vox_oy) * inv_cell_res));
        int ciz = static_cast<int>(std::floor((cz - voxel_z_origin_) * inv_vz_res));

        if (cix < 0 || cix >= static_cast<int>(voxel_size_x_) ||
            ciy < 0 || ciy >= static_cast<int>(voxel_size_y_) ||
            ciz < 0 || ciz >= static_cast<int>(voxel_size_z_))
        {
          continue;
        }

        if (cix == prev_ix && ciy == prev_iy && ciz == prev_iz) {
          continue;
        }

        prev_ix = cix;
        prev_iy = ciy;
        prev_iz = ciz;

        if (cix == ix && ciy == iy && ciz == iz) {
          break;
        }

        size_t pass_idx = voxelIndex(
          static_cast<unsigned int>(cix),
          static_cast<unsigned int>(ciy),
          static_cast<unsigned int>(ciz));

        local_buf.push_back({pass_idx, false});
      }
    }

#pragma omp barrier

#pragma omp for schedule(static)
	    for (int t = 0; t < n_threads; t++) {
	      for (const auto & entry : thread_buffers[t]) {
	        if (entry.is_hit) {
	          auto & v = voxel_grid_[entry.idx];
	          if (v.hit_count < 255) v.hit_count++;
	          // 仅 hit 点刷新生命周期，pass-through 不刷新
	          // 否则障碍物离开后，射线穿过原区域会不断刷新，导致数据永不衰减
	          uint16_t new_uses = static_cast<uint16_t>(observation_persistence_int_);
	          if (new_uses > v.remaining_uses) v.remaining_uses = new_uses;
	        } else {
	          auto & v = voxel_grid_[entry.idx];
	          if (v.pass_count < 255) v.pass_count++;
	        }
	      }
	    }
	  }
}

void TraversabilityLayer::tickVoxelGrid()
{
  if (observation_persistence_int_ <= 0) {
    return;
  }

  uint16_t half_life = static_cast<uint16_t>(observation_persistence_int_ / 2);

#pragma omp parallel for schedule(static)
  for (int i = 0; i < static_cast<int>(voxel_grid_.size()); i++) {
    auto & v = voxel_grid_[i];
    if (v.hit_count == 0 && v.pass_count == 0) continue;

    if (v.remaining_uses > 0) {
      v.remaining_uses--;
    }

    // 过期：清除数据
    if (v.remaining_uses == 0) {
      v.hit_count = 0;
      v.pass_count = 0;
    }
    // 半衰期：数据减半
    else if (v.remaining_uses <= half_life) {
      v.hit_count = v.hit_count >> 1;
      v.pass_count = v.pass_count >> 1;
    }
  }
}

void TraversabilityLayer::shiftPersistentCostMap(int shift_x, int shift_y)
{
  if (shift_x == 0 && shift_y == 0) return;

  // 使用 backbuffer 避免每次 shift 重新分配大块内存
  size_t total_cells = ground_size_x_ * ground_size_y_;
  if (persistent_cost_backbuffer_.size() != total_cells) {
    persistent_cost_backbuffer_.assign(total_cells, PersistentCostCell{});
  } else {
    std::fill(persistent_cost_backbuffer_.begin(), persistent_cost_backbuffer_.end(),
              PersistentCostCell{});
  }

#pragma omp parallel for collapse(2) schedule(static)
  for (int ny = 0; ny < static_cast<int>(ground_size_y_); ny++) {
    for (int nx = 0; nx < static_cast<int>(ground_size_x_); nx++) {
      int old_x = nx - shift_x;
      int old_y = ny - shift_y;

      if (old_x < 0 || old_x >= static_cast<int>(ground_size_x_) ||
          old_y < 0 || old_y >= static_cast<int>(ground_size_y_))
      {
        continue;
      }

      size_t new_idx = static_cast<size_t>(ny) * ground_size_x_ +
                       static_cast<size_t>(nx);
      size_t old_idx = static_cast<size_t>(old_y) * ground_size_x_ +
                       static_cast<size_t>(old_x);
      persistent_cost_backbuffer_[new_idx] = persistent_cost_map_[old_idx];
    }
  }

  persistent_cost_map_.swap(persistent_cost_backbuffer_);
}

void TraversabilityLayer::extractGroundInCache()
{
  ground_map_.assign(ground_size_x_ * ground_size_y_, GroundCell{});

  double inv_vz_res = 1.0 / voxel_z_resolution_;
  double base_z = base_global_z_;
  int win = free_space_window_;

  int ground_found = 0;
  int total_scanned = 0;
  int obs_ratio_nonzero = 0;

#pragma omp parallel for collapse(2) schedule(static) reduction(+:ground_found) reduction(+:total_scanned) reduction(+:obs_ratio_nonzero)
  for (int cy = 0; cy < static_cast<int>(ground_size_y_); cy++) {
    for (int cx = 0; cx < static_cast<int>(ground_size_x_); cx++) {
      int vix = cx;
      int viy = cy;

      if (vix < 0 || vix >= static_cast<int>(voxel_size_x_) ||
          viy < 0 || viy >= static_cast<int>(voxel_size_y_))
      {
        continue;
      }
      total_scanned++;

      unsigned int uix = static_cast<unsigned int>(vix);
      unsigned int uiy = static_cast<unsigned int>(viy);

      int ground_iz = -1;
      float ground_z_val = 0.0f;

      for (unsigned int iz = 0; iz < voxel_size_z_; iz++) {
        size_t vidx = voxelIndex(uix, uiy, iz);
        const auto & voxel = voxel_grid_[vidx];

        if (voxel.hit_count < static_cast<uint16_t>(ground_hit_threshold_)) {
          continue;
        }

        double voxel_world_z = voxel_z_origin_ + (iz + 0.5) * voxel_z_resolution_;

        bool has_free_above = false;
        for (int w = 1; w <= win; w++) {
          unsigned int wiz = iz + static_cast<unsigned int>(w);
          if (wiz >= voxel_size_z_) break;
          size_t widx = voxelIndex(uix, uiy, wiz);
          if (voxel_grid_[widx].pass_count >= static_cast<uint16_t>(free_space_threshold_)) {
            has_free_above = true;
            break;
          }
        }

        if (has_free_above) {
          ground_iz = static_cast<int>(iz);
          ground_z_val = static_cast<float>(voxel_world_z);
          break;
        }
      }

      if (ground_iz < 0) {
        for (unsigned int iz = 0; iz < voxel_size_z_; iz++) {
          size_t vidx = voxelIndex(uix, uiy, iz);
          const auto & voxel = voxel_grid_[vidx];

          if (voxel.hit_count < static_cast<uint16_t>(ground_hit_threshold_)) {
            continue;
          }

          double voxel_world_z = voxel_z_origin_ + (iz + 0.5) * voxel_z_resolution_;

          ground_iz = static_cast<int>(iz);
          ground_z_val = static_cast<float>(voxel_world_z);
          break;
        }
      }

      if (ground_iz >= 0) {
        int ground_top_iz = ground_iz;
        // 地面厚度上限（默认 0.2m），避免把低矮障碍或边缘噪点并入地面抬高地面高度
        unsigned int max_ground_voxels = static_cast<unsigned int>(
          std::max(0.0, std::floor(max_ground_thickness_ / voxel_z_resolution_)));
        for (unsigned int tiz = static_cast<unsigned int>(ground_iz) + 1;
             tiz < voxel_size_z_ && (tiz - static_cast<unsigned int>(ground_iz) <= max_ground_voxels);
             tiz++) {
          size_t tidx = voxelIndex(uix, uiy, tiz);
          if (voxel_grid_[tidx].hit_count >= static_cast<uint16_t>(ground_hit_threshold_)) {
            ground_top_iz = static_cast<int>(tiz);
          } else {
            break;
          }
        }

        // 命中数加权平均估计地面高度（替代取最上层体素中心），降低体素量化抖动
        float z_sum = 0.0f;
        float w_sum = 0.0f;
        for (int tiz = ground_iz; tiz <= ground_top_iz; tiz++) {
          size_t tidx = voxelIndex(uix, uiy, static_cast<unsigned int>(tiz));
          float w = static_cast<float>(voxel_grid_[tidx].hit_count);
          z_sum += w * static_cast<float>(voxel_z_origin_ + (tiz + 0.5) * voxel_z_resolution_);
          w_sum += w;
        }
        float ground_top_z = w_sum > 0.0f ? z_sum / w_sum :
          static_cast<float>(voxel_z_origin_ + (ground_top_iz + 0.5) * voxel_z_resolution_);

        size_t gidx = groundIndex(static_cast<unsigned int>(cx),
                                  static_cast<unsigned int>(cy));
        ground_map_[gidx].ground_z = ground_top_z;
        ground_map_[gidx].has_ground = true;
        ground_found++;

        double obs_z_start = ground_top_z + voxel_z_resolution_;
        double obs_z_end = ground_top_z + max_obstacle_height_;
        unsigned int iz_start = static_cast<unsigned int>(
          std::floor((obs_z_start - voxel_z_origin_) * inv_vz_res));
        unsigned int iz_end = static_cast<unsigned int>(
          std::ceil((obs_z_end - voxel_z_origin_) * inv_vz_res));
        iz_start = std::max(iz_start, static_cast<unsigned int>(ground_top_iz) + 1);
        iz_end = std::min(iz_end, voxel_size_z_);

        int obs_layers = 0;
        int total_layers = 0;
        float max_obs_z = ground_top_z;
        float min_obs_z = ground_top_z + static_cast<float>(max_obstacle_height_);
        for (unsigned int oiz = iz_start; oiz < iz_end; oiz++) {
          size_t oidx = voxelIndex(uix, uiy, oiz);
          if (voxel_grid_[oidx].hit_count == 0 && voxel_grid_[oidx].pass_count == 0) {
            continue;
          }
          total_layers++;
          if (voxel_grid_[oidx].hit_count >= static_cast<uint8_t>(obstacle_hit_threshold_)) {
            obs_layers++;
            float hit_z = static_cast<float>(voxel_z_origin_ + (oiz + 0.5) * voxel_z_resolution_);
            if (hit_z > max_obs_z) max_obs_z = hit_z;
            if (hit_z < min_obs_z) min_obs_z = hit_z;
          }
        }

        if (total_layers > 0) {
          ground_map_[gidx].obstacle_ratio =
            static_cast<float>(obs_layers) / static_cast<float>(total_layers);
          if (ground_map_[gidx].obstacle_ratio > 0.0f) obs_ratio_nonzero++;
        }
        ground_map_[gidx].max_obstacle_z = max_obs_z;
        ground_map_[gidx].min_obstacle_z = min_obs_z;
      }
    }
  }

  static auto extract_ground_clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  RCLCPP_DEBUG_THROTTLE(
    rclcpp::get_logger("traversability_layer"),
    *extract_ground_clock, 2000,
    "[TraversabilityLayer] extractGroundInCache: scanned=%d, ground_found=%d, "
    "obs_ratio_nonzero=%d, voxel_ox=%.3f, voxel_oy=%.3f",
    total_scanned, ground_found, obs_ratio_nonzero,
    voxel_ox_, voxel_oy_);
}

void TraversabilityLayer::updateTerrainMemory()
{
  if (!terrain_memory_) return;
  const size_t total = ground_map_.size();
  if (terrain_memory_grid_.size() != total) {
    terrain_memory_grid_.assign(total, TerrainMemoryCell{});
  }

  int fused = 0;
  int rejected = 0;
  int reset = 0;
  int filled = 0;
  const float gate = static_cast<float>(terrain_memory_gate_);
  const float alpha_cfg = static_cast<float>(terrain_memory_alpha_);
  const float max_w = static_cast<float>(terrain_memory_max_weight_);
  // 连续冲突达到该次数后认为地形确实变化（如驶上台阶/斜坡），重置记忆
  constexpr uint8_t kConflictReset = 3;

  for (size_t idx = 0; idx < total; idx++) {
    auto & cell = ground_map_[idx];
    auto & mem = terrain_memory_grid_[idx];

    if (cell.has_ground && !cell.is_interpolated) {
      // 当前帧真实观测到的地面：带门限 EMA 融合
      const float obs = cell.ground_z;
      if (mem.weight <= 0.0f) {
        mem.ground_z = obs;
        mem.weight = 1.0f;
        mem.conflicts = 0;
        fused++;
      } else {
        const float diff = std::fabs(obs - mem.ground_z);
        if (diff <= gate) {
          float alpha = std::max(alpha_cfg, 1.0f / (mem.weight + 1.0f));
          mem.ground_z += alpha * (obs - mem.ground_z);
          mem.weight = std::min(max_w, mem.weight + 1.0f);
          mem.conflicts = 0;
          fused++;
        } else {
          mem.conflicts++;
          if (mem.conflicts >= kConflictReset) {
            // 地形确实发生变化：以当前观测重置记忆
            mem.ground_z = obs;
            mem.weight = 1.0f;
            mem.conflicts = 0;
            reset++;
          } else {
            // 疑似噪点/边缘异常观测：忽略观测，回退为记忆地形（不产生假落差）
            cell.ground_z = mem.ground_z;
            cell.max_obstacle_z = mem.ground_z;
            cell.min_obstacle_z = mem.ground_z;
            cell.obstacle_ratio = 0.0f;
            cell.from_memory = true;
            rejected++;
            continue;
          }
        }
      }
      // 将平滑后的记忆高度回写给真实观测格子，抑制体素量化抖动
      cell.ground_z = mem.ground_z;
    } else if (!cell.has_ground && mem.weight > 0.0f) {
      // 当前帧未观测到地面（盲区/点云覆盖边缘）：用记忆地形回填
      cell.has_ground = true;
      cell.is_interpolated = false;
      cell.from_memory = true;
      cell.ground_z = mem.ground_z;
      cell.max_obstacle_z = mem.ground_z;
      cell.min_obstacle_z = mem.ground_z;
      cell.obstacle_ratio = 0.0f;
      filled++;
    }
  }

  static auto tm_clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  RCLCPP_DEBUG_THROTTLE(
    rclcpp::get_logger("traversability_layer"), *tm_clock, 2000,
    "[TraversabilityLayer] updateTerrainMemory: fused=%d rejected=%d reset=%d filled=%d",
    fused, rejected, reset, filled);
}

void TraversabilityLayer::fillGroundNearRobot()
{
  if (ground_fill_radius_ <= 0.0) return;

  double inv_cr = 1.0 / cell_resolution_;
  double fill_r2 = ground_fill_radius_ * ground_fill_radius_;
  double robot_cx_w = base_global_x_ - voxel_ox_;
  double robot_cy_w = base_global_y_ - voxel_oy_;

  int cx_start = std::max(0, static_cast<int>(std::floor((robot_cx_w - ground_fill_radius_) * inv_cr)));
  int cy_start = std::max(0, static_cast<int>(std::floor((robot_cy_w - ground_fill_radius_) * inv_cr)));
  int cx_end = std::min(static_cast<int>(ground_size_x_) - 1,
                        static_cast<int>(std::ceil((robot_cx_w + ground_fill_radius_) * inv_cr)));
  int cy_end = std::min(static_cast<int>(ground_size_y_) - 1,
                        static_cast<int>(std::ceil((robot_cy_w + ground_fill_radius_) * inv_cr)));

  // 先找填充范围内最近的真实地面高度（非 interpolated）
  float ref_ground_z = 0.0f;
  bool found_ref = false;
  double best_dist2 = fill_r2;
  for (int cy = cy_start; cy <= cy_end && !found_ref; cy++) {
    for (int cx = cx_start; cx <= cx_end; cx++) {
      double cell_cx = (cx + 0.5) * cell_resolution_;
      double cell_cy = (cy + 0.5) * cell_resolution_;
      double d2 = (cell_cx - robot_cx_w) * (cell_cx - robot_cx_w) +
                  (cell_cy - robot_cy_w) * (cell_cy - robot_cy_w);
      if (d2 > fill_r2) continue;

      const auto & cell = ground_map_[groundIndex(
        static_cast<unsigned int>(cx), static_cast<unsigned int>(cy))];
      if (cell.has_ground && !cell.is_interpolated && d2 < best_dist2) {
        ref_ground_z = cell.ground_z;
        best_dist2 = d2;
        found_ref = true;
      }
    }
  }

  // Fallback: base_footprint 高度减去机身到地面的偏移
  if (!found_ref) {
    ref_ground_z = static_cast<float>(base_global_z_ - ground_fill_height_);
  }

  // 填充范围内无地面数据的 cell
  int filled = 0;
  for (int cy = cy_start; cy <= cy_end; cy++) {
    for (int cx = cx_start; cx <= cx_end; cx++) {
      double cell_cx = (cx + 0.5) * cell_resolution_;
      double cell_cy = (cy + 0.5) * cell_resolution_;
      double d2 = (cell_cx - robot_cx_w) * (cell_cx - robot_cx_w) +
                  (cell_cy - robot_cy_w) * (cell_cy - robot_cy_w);
      if (d2 > fill_r2) continue;

      size_t idx = groundIndex(static_cast<unsigned int>(cx), static_cast<unsigned int>(cy));
      auto & cell = ground_map_[idx];
      if (!cell.has_ground) {
        cell.has_ground = true;
        cell.ground_z = ref_ground_z;
        cell.is_interpolated = true;
        filled++;
      }
    }
  }
}

void TraversabilityLayer::interpolateGround()
{
  std::vector<GroundCell> interpolated = ground_map_;

  int radius = interp_search_radius_;
  int min_neighbors = min_interp_neighbors_;

#pragma omp parallel for collapse(2) schedule(static)
  for (int cy = 0; cy < static_cast<int>(ground_size_y_); cy++) {
    for (int cx = 0; cx < static_cast<int>(ground_size_x_); cx++) {
      size_t idx = groundIndex(static_cast<unsigned int>(cx),
                               static_cast<unsigned int>(cy));
      if (ground_map_[idx].has_ground) {
        continue;
      }

      float sum_w = 0.0f;
      float sum_wz = 0.0f;
      int neighbor_count = 0;

      for (int dy = -radius; dy <= radius; dy++) {
        for (int dx = -radius; dx <= radius; dx++) {
          if (dx == 0 && dy == 0) continue;

          int nx = cx + dx;
          int ny = cy + dy;
          if (nx < 0 || nx >= static_cast<int>(ground_size_x_) ||
              ny < 0 || ny >= static_cast<int>(ground_size_y_))
          {
            continue;
          }

          size_t nidx = groundIndex(static_cast<unsigned int>(nx),
                                    static_cast<unsigned int>(ny));
          if (!ground_map_[nidx].has_ground) continue;

          float dist = std::sqrt(static_cast<float>(dx * dx + dy * dy));
          float w = 1.0f / (dist * dist);
          sum_w += w;
          sum_wz += w * ground_map_[nidx].ground_z;
          neighbor_count++;
        }
      }

      if (neighbor_count >= min_neighbors && sum_w > 1e-8f) {
        interpolated[idx].ground_z = sum_wz / sum_w;
        interpolated[idx].has_ground = true;
        interpolated[idx].is_interpolated = true;
      }
    }
  }

  ground_map_ = std::move(interpolated);
}

void TraversabilityLayer::computeGroundSlope()
{
  float res = static_cast<float>(cell_resolution_);

  // 坡度用的平滑高度场（3x3 均值）：0.1m 栅格上的离散台阶/悬崖会被摊平到
  // 低于 slope_cost_start 的坡度，连续坡面（如 45° 斜坡）内部梯度保持不变。
  // height_diff_up/down 仍使用未平滑的真实地面高度，按 step 容限判定。
  std::vector<float> smooth_z(ground_map_.size(), 0.0f);
#pragma omp parallel for collapse(2) schedule(static)
  for (int cy = 0; cy < static_cast<int>(ground_size_y_); cy++) {
    for (int cx = 0; cx < static_cast<int>(ground_size_x_); cx++) {
      size_t idx = groundIndex(static_cast<unsigned int>(cx),
                               static_cast<unsigned int>(cy));
      if (!ground_map_[idx].has_ground) continue;
      float z_sum = 0.0f;
      int cnt = 0;
      for (int dy = -1; dy <= 1; dy++) {
        for (int dx = -1; dx <= 1; dx++) {
          int nx = cx + dx;
          int ny = cy + dy;
          if (nx < 0 || nx >= static_cast<int>(ground_size_x_) ||
              ny < 0 || ny >= static_cast<int>(ground_size_y_))
          {
            continue;
          }
          size_t nidx = groundIndex(static_cast<unsigned int>(nx),
                                    static_cast<unsigned int>(ny));
          if (!ground_map_[nidx].has_ground) continue;
          z_sum += ground_map_[nidx].ground_z;
          cnt++;
        }
      }
      smooth_z[idx] = cnt > 0 ? z_sum / static_cast<float>(cnt) : ground_map_[idx].ground_z;
    }
  }

#pragma omp parallel for collapse(2) schedule(static)
  for (int cy = 0; cy < static_cast<int>(ground_size_y_); cy++) {
    for (int cx = 0; cx < static_cast<int>(ground_size_x_); cx++) {
      size_t idx = groundIndex(static_cast<unsigned int>(cx),
                               static_cast<unsigned int>(cy));
      if (!ground_map_[idx].has_ground) continue;

      float z_center = ground_map_[idx].ground_z;
      float s_center = smooth_z[idx];
      float max_diff = 0.0f;
      float max_diff_up = 0.0f;    // 邻域比本格高（上台阶）
      float max_diff_down = 0.0f;  // 邻域比本格低（下落）
      float slope_x = 0.0f;
      float slope_y = 0.0f;

      // 坡度用平滑高度场，台阶用原始高度
      float z_xp = 0.0f, z_xm = 0.0f, z_yp = 0.0f, z_ym = 0.0f;
      bool has_xp = false, has_xm = false, has_yp = false, has_ym = false;

      if (cx + 1 < static_cast<int>(ground_size_x_)) {
        size_t nidx = groundIndex(static_cast<unsigned int>(cx + 1),
                                  static_cast<unsigned int>(cy));
        if (ground_map_[nidx].has_ground) {
          z_xp = smooth_z[nidx];
          has_xp = true;
        }
      }
      if (cx > 0) {
        size_t nidx = groundIndex(static_cast<unsigned int>(cx - 1),
                                  static_cast<unsigned int>(cy));
        if (ground_map_[nidx].has_ground) {
          z_xm = smooth_z[nidx];
          has_xm = true;
        }
      }
      if (cy + 1 < static_cast<int>(ground_size_y_)) {
        size_t nidx = groundIndex(static_cast<unsigned int>(cx),
                                  static_cast<unsigned int>(cy + 1));
        if (ground_map_[nidx].has_ground) {
          z_yp = smooth_z[nidx];
          has_yp = true;
        }
      }
      if (cy > 0) {
        size_t nidx = groundIndex(static_cast<unsigned int>(cx),
                                  static_cast<unsigned int>(cy - 1));
        if (ground_map_[nidx].has_ground) {
          z_ym = smooth_z[nidx];
          has_ym = true;
        }
      }

      // 单格内连续坡面能产生的最大高差：超过它的相邻高差视为离散台阶/悬崖，
      // 不计入坡度（否则 0.1m 栅格上的 0.2m 落差会被放大成 45°~63° 陡坡并直接判致命），
      // 台阶改由 height_diff_up / height_diff_down（step_height / step_down 容限）判定
      const float slope_jump_tol = res * std::tan(static_cast<float>(max_slope_traversable_));
      auto continuous_slope = [&](bool has_a, float za, bool has_b, float zb, float & out) -> bool {
        if (has_a && has_b) {
          const float d_a = za - s_center;
          const float d_b = s_center - zb;
          if (std::fabs(d_a - d_b) > slope_jump_tol) return false;  // 一侧是台阶突变
          out = (za - zb) / (2.0f * res);
          return true;
        }
        if (has_a) {
          const float d = za - s_center;
          if (std::fabs(d) > slope_jump_tol) return false;
          out = d / res;
          return true;
        }
        if (has_b) {
          const float d = s_center - zb;
          if (std::fabs(d) > slope_jump_tol) return false;
          out = d / res;
          return true;
        }
        return false;
      };

      if (!continuous_slope(has_xp, z_xp, has_xm, z_xm, slope_x)) {
        slope_x = 0.0f;
      }
      if (!continuous_slope(has_yp, z_yp, has_ym, z_ym, slope_y)) {
        slope_y = 0.0f;
      }

      ground_map_[idx].slope_x = slope_x;
      ground_map_[idx].slope_y = slope_y;
      ground_map_[idx].slope_magnitude = std::sqrt(slope_x * slope_x + slope_y * slope_y);

      for (int dy = -1; dy <= 1; dy++) {
        for (int dx = -1; dx <= 1; dx++) {
          if (dx == 0 && dy == 0) continue;
          int nx = cx + dx;
          int ny = cy + dy;
          if (nx < 0 || nx >= static_cast<int>(ground_size_x_) ||
              ny < 0 || ny >= static_cast<int>(ground_size_y_))
          {
            continue;
          }
          size_t nidx = groundIndex(static_cast<unsigned int>(nx),
                                    static_cast<unsigned int>(ny));
          if (!ground_map_[nidx].has_ground) continue;
          float dz = ground_map_[nidx].ground_z - z_center;
          float diff = std::abs(dz);
          if (diff > max_diff) max_diff = diff;
          if (dz > max_diff_up) max_diff_up = dz;
          if (-dz > max_diff_down) max_diff_down = -dz;
        }
      }
      ground_map_[idx].height_diff = max_diff;
      ground_map_[idx].height_diff_up = max_diff_up;
      ground_map_[idx].height_diff_down = max_diff_down;
    }
  }
}

unsigned char TraversabilityLayer::computeCost(const GroundCell & cell) const
{
  if (!cell.has_ground) {
    return nav2_costmap_2d::NO_INFORMATION;
  }
  if (cell.is_interpolated) {
    if (!trust_interpolated_ground_) {
      return nav2_costmap_2d::NO_INFORMATION;
    }
    return 1;  // 低代价，表示"可通行但置信度较低"，覆盖 obstacle_layer 误判
  }

  float obstacle_height = cell.max_obstacle_z - cell.ground_z;
  bool height_lethal = obstacle_height > static_cast<float>(step_height_threshold_);
  bool ratio_lethal = cell.obstacle_ratio >= static_cast<float>(obstacle_ratio_threshold_);

  if (height_lethal && ratio_lethal) {
    return nav2_costmap_2d::LETHAL_OBSTACLE;
  }

  unsigned char obstacle_cost = 0;

  if (height_lethal && !ratio_lethal) {
    float h_norm = obstacle_height / static_cast<float>(step_height_threshold_);
    if (h_norm > 1.0f) h_norm = 1.0f;
    obstacle_cost = static_cast<unsigned char>(std::min(252.0f, 128.0f + h_norm * 124.0f));
  }

  if (ratio_lethal && !height_lethal) {
    float r_norm = cell.obstacle_ratio / static_cast<float>(obstacle_ratio_threshold_);
    if (r_norm > 1.0f) r_norm = 1.0f;
    unsigned char ratio_cost = static_cast<unsigned char>(std::min(252.0f, 128.0f + r_norm * 124.0f));
    obstacle_cost = std::max(obstacle_cost, ratio_cost);
  }

  if (cell.obstacle_ratio > 0.0f && !ratio_lethal) {
    float obs_norm = cell.obstacle_ratio / static_cast<float>(obstacle_ratio_threshold_);
    if (obs_norm > 1.0f) obs_norm = 1.0f;
    unsigned char ratio_cost = static_cast<unsigned char>(std::min(127.0f, obs_norm * 127.0f));
    obstacle_cost = std::max(obstacle_cost, ratio_cost);
  }

  if (obstacle_height > static_cast<float>(height_cost_start_) && !height_lethal) {
    float h_range = static_cast<float>(step_height_threshold_) - static_cast<float>(height_cost_start_);
    float h_norm = obstacle_height - static_cast<float>(height_cost_start_);

    unsigned char height_cost = 0;
    if (h_range > 1e-6f) {
      float ratio = h_norm / h_range;
      if (ratio > 1.0f) ratio = 1.0f;
      height_cost = static_cast<unsigned char>(std::min(127.0f, ratio * 127.0f));
    } else {
      height_cost = static_cast<unsigned char>(
        std::min(127.0f, (obstacle_height / static_cast<float>(step_height_threshold_)) * 127.0f));
    }
    obstacle_cost = std::max(obstacle_cost, height_cost);
  }

  // 地形高度差：区分上台阶（邻域地面高于本格）与下落（邻域地面低于本格）
  // 上台阶容限 step_height_threshold_（向上障碍另由 obstacle_height 判定致命），
  // 下落容限 step_down_height_threshold_（默认 2 倍，超过视为不可通行）
  if (cell.height_diff_down > static_cast<float>(step_down_height_threshold_)) {
    return nav2_costmap_2d::LETHAL_OBSTACLE;
  }

  if (cell.height_diff_up > static_cast<float>(height_cost_start_)) {
    float h_range = static_cast<float>(step_height_threshold_) - static_cast<float>(height_cost_start_);
    float h_norm = cell.height_diff_up - static_cast<float>(height_cost_start_);

    unsigned char diff_cost = 0;
    if (h_range > 1e-6f) {
      float ratio = h_norm / h_range;
      if (ratio > 1.0f) ratio = 1.0f;
      diff_cost = static_cast<unsigned char>(std::min(127.0f, ratio * 127.0f));
    }
    obstacle_cost = std::max(obstacle_cost, diff_cost);
  }

  if (cell.height_diff_down > static_cast<float>(height_cost_start_)) {
    float h_range = static_cast<float>(step_down_height_threshold_) - static_cast<float>(height_cost_start_);
    float h_norm = cell.height_diff_down - static_cast<float>(height_cost_start_);

    unsigned char diff_cost = 0;
    if (h_range > 1e-6f) {
      float ratio = h_norm / h_range;
      if (ratio > 1.0f) ratio = 1.0f;
      diff_cost = static_cast<unsigned char>(std::min(127.0f, ratio * 127.0f));
    }
    obstacle_cost = std::max(obstacle_cost, diff_cost);
  }

  float slope_angle = std::atan(cell.slope_magnitude);
  if (slope_angle > static_cast<float>(max_slope_traversable_)) {
    return nav2_costmap_2d::LETHAL_OBSTACLE;
  }

  if (slope_angle > static_cast<float>(slope_cost_start_)) {
    float slope_range = static_cast<float>(max_slope_traversable_) - static_cast<float>(slope_cost_start_);
    if (slope_range > 1e-6f) {
      float slope_norm = (slope_angle - static_cast<float>(slope_cost_start_)) / slope_range;
      if (slope_norm > 1.0f) slope_norm = 1.0f;
      float slope_cost_f = slope_norm * static_cast<float>(slope_cost_scale_) * 25.0f;
      unsigned char slope_cost = static_cast<unsigned char>(std::min(252.0f, slope_cost_f));
      obstacle_cost = std::max(obstacle_cost, slope_cost);
    }
  }

  return obstacle_cost;
}

void TraversabilityLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);

  nav2_costmap_2d::Costmap2D * master_grid = layered_costmap_->getCostmap();
  double ox = master_grid->getOriginX();
  double oy = master_grid->getOriginY();
  double res = master_grid->getResolution();
  unsigned int sx = master_grid->getSizeInCellsX();
  unsigned int sy = master_grid->getSizeInCellsY();

  // 参考 ObstacleLayer：costmap origin 驱动的滚动
  // 缓存不再跟随机器人，而是始终与 costmap rolling window 对齐
  // castmap origin 变化 → 计算整 cell 偏移 → shift 缓存 → 对齐完成
  bool rolling_window = layered_costmap_->isRolling();
  if (rolling_window && voxel_grid_valid_) {
    double inv_cr = 1.0 / cell_resolution_;
    double cache_ox = ox - half_margin_ * cell_resolution_;
    double cache_oy = oy - half_margin_ * cell_resolution_;

    // trunc 截断 → 死区精确为 1 cell (0.1m)，±0.99 cell 内不触发移位
    // (voxel_ox_ - cache_ox)：正向位移为正，负向位移为负
    // voxel_ox_ -= shift*res：正向位移时原点减小（向左移动缓存），数据向右shift
    int shift_x = static_cast<int>(std::trunc((voxel_ox_ - cache_ox) * inv_cr));
    int shift_y = static_cast<int>(std::trunc((voxel_oy_ - cache_oy) * inv_cr));

    if (shift_x != 0 || shift_y != 0) {
      shiftVoxelGrid(shift_x, shift_y);
      shiftGroundMap(shift_x, shift_y);
      shiftTerrainMemory(shift_x, shift_y);
      if (persist_cost_) {
        shiftPersistentCostMap(shift_x, shift_y);
      }
      // 数据向 +shift 移动（高索引），原点需反向移动以保持世界坐标不变
      voxel_ox_ -= shift_x * cell_resolution_;
      voxel_oy_ -= shift_y * cell_resolution_;
    }

    updateOrigin(ox, oy);
  }

  *min_x = std::min(*min_x, ox);
  *min_y = std::min(*min_y, oy);
  *max_x = std::max(*max_x, ox + sx * res);
  *max_y = std::max(*max_y, oy + sy * res);
}

void TraversabilityLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  static auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  rclcpp::Time frame_start = clock->now();

  double ox = master_grid.getOriginX();
  double oy = master_grid.getOriginY();
  double costmap_res = master_grid.getResolution();
  unsigned int costmap_sx = master_grid.getSizeInCellsX();
  unsigned int costmap_sy = master_grid.getSizeInCellsY();

  // 更新当前成本图的尺寸和原点信息
  costmap_ox_ = ox;
  costmap_oy_ = oy;
  costmap_size_x_ = costmap_sx;
  costmap_size_y_ = costmap_sy;
  costmap_res_ = costmap_res;

  // 尺寸变化时重新初始化
  if (getSizeInCellsX() != costmap_sx || getSizeInCellsY() != costmap_sy ||
      std::abs(getResolution() - costmap_res) > 1e-6)
  {
    matchSize();
  }

  // 注意：滚动窗口的原点更新现在由 updateBounds 统一管理
  // 这里不再需要调用 updateOrigin

  if (!voxel_grid_valid_) {
    resetMap(0, 0, getSizeInCellsX(), getSizeInCellsY());
    return;
  }

  int cells_with_cost = 0;
  int lethal_cells = 0;
  int ground_has_ground = 0;
  int ground_no_ground = 0;

  unsigned char * master_array = master_grid.getCharMap();
  unsigned int master_span = master_grid.getSizeInCellsX();
  double inv_costmap_res = 1.0 / costmap_res;
  double inv_cell_res = 1.0 / cell_resolution_;

  // 计算costmap区域在缓存中的起始索引
  // 缓存的原点是 costmap_ox - (costmap_width / 2), costmap_oy - (costmap_height / 2)
  // 所以成本图的起始点在缓存中的索引大约是 (costmap_width / 2), (costmap_height / 2)
  int costmap_start_x_in_cache = static_cast<int>(std::round((ox - voxel_ox_) * inv_cell_res));
  int costmap_start_y_in_cache = static_cast<int>(std::round((oy - voxel_oy_) * inv_cell_res));

  // 只遍历成本图对应的缓存区域，丢弃范围外的数据
  int cache_cx_min = std::max(0, costmap_start_x_in_cache);
  int cache_cy_min = std::max(0, costmap_start_y_in_cache);
  int cache_cx_max = std::min(static_cast<int>(ground_size_x_) - 1, 
                             costmap_start_x_in_cache + static_cast<int>(costmap_sx));
  int cache_cy_max = std::min(static_cast<int>(ground_size_y_) - 1, 
                             costmap_start_y_in_cache + static_cast<int>(costmap_sy));

  int cells_from_memory = 0;

  for (int cy = cache_cy_min; cy <= cache_cy_max; cy++) {
    for (int cx = cache_cx_min; cx <= cache_cx_max; cx++) {
      size_t idx = groundIndex(static_cast<unsigned int>(cx),
                               static_cast<unsigned int>(cy));
      const auto & cell = ground_map_[idx];

      // 计算缓存格子对应的 costmap 区域
      double cell_wx = voxel_ox_ + cx * cell_resolution_;
      double cell_wy = voxel_oy_ + cy * cell_resolution_;

      int mx_start = static_cast<int>(std::floor((cell_wx - master_grid.getOriginX()) * inv_costmap_res));
      int my_start = static_cast<int>(std::floor((cell_wy - master_grid.getOriginY()) * inv_costmap_res));
      int mx_end = static_cast<int>(std::floor((cell_wx + cell_resolution_ - master_grid.getOriginX() - 1e-6) * inv_costmap_res));
      int my_end = static_cast<int>(std::floor((cell_wy + cell_resolution_ - master_grid.getOriginY() - 1e-6) * inv_costmap_res));

      mx_end = std::min(mx_end, static_cast<int>(master_grid.getSizeInCellsX()) - 1);
      my_end = std::min(my_end, static_cast<int>(master_grid.getSizeInCellsY()) - 1);

      unsigned char cost_to_write = nav2_costmap_2d::NO_INFORMATION;

      if (cell.has_ground) {
        ground_has_ground++;
        unsigned char cost = computeCost(cell);

        if (cell.from_memory) {
          // 地形记忆格子：基于记忆地形评估可通行性，并与永久 cost 记忆取较保守值
          if (persist_cost_ && idx < persistent_cost_map_.size() &&
              persistent_cost_map_[idx].cost != nav2_costmap_2d::NO_INFORMATION)
          {
            cost = std::max(cost, persistent_cost_map_[idx].cost);
          }
          cells_from_memory++;
        }

        if (cost != nav2_costmap_2d::NO_INFORMATION) {
          cost_to_write = cost;
          cells_with_cost++;

          if (cost >= nav2_costmap_2d::LETHAL_OBSTACLE) {
            lethal_cells++;
          }

          // 永久 cost 记忆：仅真实观测的格子更新历史 cost（记忆回填格子不覆盖）
          if (persist_cost_ && !cell.is_interpolated && !cell.from_memory &&
              idx < persistent_cost_map_.size())
          {
            persistent_cost_map_[idx].cost = cost;
          }
        }
      } else {
        ground_no_ground++;

        // 永久 cost 记忆：无地面数据但有历史记忆 → 使用历史 cost
        if (persist_cost_ &&
            idx < persistent_cost_map_.size() &&
            persistent_cost_map_[idx].cost != nav2_costmap_2d::NO_INFORMATION)
        {
          cost_to_write = persistent_cost_map_[idx].cost;
          cells_from_memory++;
        }
      }

      // 写入 costmap（仅有效 cost 才写入）
      // 无有效数据时跳过，保留 master_array 中的历史值（可能是上一帧的有效 cost 或其他层的数据）
      if (cost_to_write != nav2_costmap_2d::NO_INFORMATION) {
        for (int my = my_start; my <= my_end; my++) {
          for (int mx = mx_start; mx <= mx_end; mx++) {
            if (mx < 0 || my < 0) continue;
            unsigned int mit = static_cast<unsigned int>(my) * master_span +
                               static_cast<unsigned int>(mx);
            master_array[mit] = cost_to_write;
          }
        }
      }
    }
  }

  current_ = true;

  RCLCPP_DEBUG_THROTTLE(
    rclcpp::get_logger("traversability_layer"), *clock, 5000,
    "[TraversabilityLayer] updateCosts: cells_cost=%d lethal=%d "
    "ground_ok=%d ground_empty=%d from_memory=%d "
    "vox_oxy=[%.3f,%.3f] cache_start=[%d,%d]",
    cells_with_cost, lethal_cells,
    ground_has_ground, ground_no_ground, cells_from_memory,
    voxel_ox_, voxel_oy_,
    costmap_start_x_in_cache, costmap_start_y_in_cache);

  // 性能统计输出
  if (enable_perf_log_) {
    rclcpp::Time frame_end = clock->now();
    double frame_ms = (frame_end - frame_start).seconds() * 1000.0;
    perf_costmap_ms_ += frame_ms;
    perf_cost_frame_count_++;

    double elapsed = (frame_end - last_perf_log_).seconds();
    if (elapsed >= 120.0) {
      double avg_costmap_ms = perf_costmap_ms_ / static_cast<double>(perf_cost_frame_count_);
      RCLCPP_INFO(
        rclcpp::get_logger("traversability_layer"),
        "[TraversabilityLayer] ====== Perf Report (%.1fs) ======", elapsed);
      if (perf_frame_count_ > 0) {
        double avg_total = perf_total_ms_ / perf_frame_count_;
        RCLCPP_INFO(
          rclcpp::get_logger("traversability_layer"),
          "[TraversabilityLayer]  cloud_transform: %.2fms (%d frames)  |  voxel_grid: %.2fms  |  "
          "tick_voxel: %.2fms  |  extract_ground: %.2fms  |  interpolate: %.2fms  |  slope: %.2fms",
          perf_cloud_transform_ms_ / perf_frame_count_, perf_frame_count_,
          perf_voxel_grid_ms_ / perf_frame_count_,
          perf_tick_voxel_ms_ / perf_frame_count_,
          perf_extract_ground_ms_ / perf_frame_count_,
          perf_interpolate_ms_ / perf_frame_count_,
          perf_slope_ms_ / perf_frame_count_);
        RCLCPP_INFO(
          rclcpp::get_logger("traversability_layer"),
          "[TraversabilityLayer]  >> avg_total=%.2fms/frame (total=%.1fms, frames=%d)",
          avg_total, perf_total_ms_, perf_frame_count_);
      }
      RCLCPP_INFO(
        rclcpp::get_logger("traversability_layer"),
        "[TraversabilityLayer]  costmap_update: %.2fms (%d frames)  |  "
        "voxel_grid=%.1fMB  |  frame=%u",
        avg_costmap_ms, perf_cost_frame_count_,
        static_cast<double>(voxel_grid_.size() * sizeof(VoxelData)) / (1024.0 * 1024.0),
        static_cast<unsigned int>(frame_counter_));
      RCLCPP_INFO(
        rclcpp::get_logger("traversability_layer"),
        "[TraversabilityLayer] =======================================");

      // 重置所有性能计数器
      perf_cloud_transform_ms_ = 0.0;
      perf_voxel_grid_ms_ = 0.0;
      perf_tick_voxel_ms_ = 0.0;
      perf_extract_ground_ms_ = 0.0;
      perf_interpolate_ms_ = 0.0;
      perf_slope_ms_ = 0.0;
      perf_costmap_ms_ = 0.0;
      perf_total_ms_ = 0.0;
      perf_frame_count_ = 0;
      perf_cost_frame_count_ = 0;
      last_perf_log_ = frame_end;
    }
  }

  if (publish_slope_map_ && slope_pub_) {
    auto node = node_.lock();
    if (node) {
      pcl::PointCloud<pcl::PointXYZI>::Ptr slope_cloud(new pcl::PointCloud<pcl::PointXYZI>);
      slope_cloud->header.frame_id = layered_costmap_->getGlobalFrameID();

      for (unsigned int cy = 0; cy < ground_size_y_; cy++) {
        for (unsigned int cx = 0; cx < ground_size_x_; cx++) {
          size_t idx = groundIndex(cx, cy);
          const auto & cell = ground_map_[idx];

          if (!cell.has_ground || cell.is_interpolated) {
            continue;
          }

          pcl::PointXYZI pt;
          pt.x = static_cast<float>(voxel_ox_ + cx * cell_resolution_);
          pt.y = static_cast<float>(voxel_oy_ + cy * cell_resolution_);
          pt.z = cell.obstacle_ratio > 0.0f ? cell.min_obstacle_z : cell.ground_z;
          unsigned char cost = computeCost(cell);
          pt.intensity = static_cast<float>(cost) / 254.0f;
          slope_cloud->push_back(pt);
        }
      }

      sensor_msgs::msg::PointCloud2 slope_msg;
      pcl::toROSMsg(*slope_cloud, slope_msg);
      slope_msg.header.stamp = node->now();
      slope_pub_->publish(slope_msg);
    }
  }

  cloud_updated_ = false;
}

void TraversabilityLayer::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  ground_map_.assign(ground_size_x_ * ground_size_y_, GroundCell{});
  terrain_memory_grid_.assign(ground_size_x_ * ground_size_y_, TerrainMemoryCell{});
  voxel_grid_.clear();
  voxel_grid_valid_ = false;
  frame_counter_ = 0;
  compute_counter_ = 0;
  cloud_updated_ = false;
  if (persist_cost_) {
    persistent_cost_map_.assign(ground_size_x_ * ground_size_y_, PersistentCostCell{});
  }
  nav2_costmap_2d::Costmap2D::resetMaps();
}

void TraversabilityLayer::resetMaps()
{
  nav2_costmap_2d::Costmap2D::resetMaps();
}

void TraversabilityLayer::activate()
{
  auto node = node_.lock();
  if (!node) {
    return;
  }

  rclcpp::QoS cloud_qos(rclcpp::KeepLast(static_cast<size_t>(cloud_buffer_size_)));
  cloud_qos.best_effort();
  cloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    pointcloud_topic_, cloud_qos,
    std::bind(&TraversabilityLayer::pointCloudCallback, this, std::placeholders::_1));

  if (publish_slope_map_) {
    slope_pub_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "slope_map", rclcpp::QoS(1));
  }
}

void TraversabilityLayer::deactivate()
{
  cloud_sub_.reset();
  slope_pub_.reset();
}

}  // namespace traversability_layer
