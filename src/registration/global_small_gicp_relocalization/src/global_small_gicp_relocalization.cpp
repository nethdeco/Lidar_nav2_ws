// =====================================================================================
// global_small_gicp_relocalization
//
// Localizes the robot in a prior 3D point-cloud map (.pcd) and publishes the
// map -> odom transform, so Nav2 knows where the odometry frame sits in the map.
//
// Frames
//   map   : frame of the prior .pcd map
//   odom  : odometry frame of the LIO (FAST-LIO via lio_interface)
//   The incoming scan (/registered_scan) is already in the odom frame, so aligning
//   scan -> map directly gives T(map <- odom).
//
// -------------------------------------------------------------------------------------
// FLOW
//
// 1. Startup (constructor)
//    a. Read parameters.
//    b. Set the starting guess of map->odom from `init_pose` (default: identity).
//    c. loadGlobalMap(): read the .pcd and shift it by the base->lidar TF
//       (the map was recorded in the lidar's frame, the robot works in base frame).
//    d. preprocessTargetCloud(): build the map at three resolutions
//         coarse (coarse_leaf_size, 0.8 m), medium (medium_leaf_size, 0.5 m),
//         fine (global_leaf_size, 0.25 m)
//       each with per-point covariances and a KD-tree for nearest-neighbour search.
//    e. Start subscribers and timers:
//         /registered_scan  -> registeredPcdCallback()   (every scan)
//         /initialpose      -> initialPoseCallback()     (RViz "2D Pose Estimate")
//         2 Hz timer        -> performRegistration()
//         20 Hz timer       -> publishTransform()
//    f. needs_recovery_ = true, because init_pose may be slightly wrong.
//
// 2. registeredPcdCallback()  [every scan]
//    Append the scan to accumulated_cloud_. Several scans together give a denser
//    cloud and a more reliable match.
//
// 3. performRegistration()  [2 Hz]
//    guess = last accepted map->odom
//
//    if needs_recovery_   (startup, new /initialpose, or the last match failed)
//        COARSE : 0.8 m voxels, 3.0 m search radius, 30 iterations -> guess
//        MEDIUM : 0.5 m voxels, 1.5 m search radius, 20 iterations -> guess
//        (big voxels + wide radius can pull in a guess that is 1-3 m off;
//         each level starts from the previous level's result)
//
//    FINE   : 0.25 m voxels, 1.0 m search radius, 10 iterations   (always runs)
//
//    if FINE converged AND inlier ratio >= min_inlier_ratio
//        accept: map->odom = FINE result, needs_recovery_ = false (normal tracking)
//    else
//        reject: keep the last good map->odom, needs_recovery_ = true
//        (coarse-to-fine runs again on the next cycle)
//
//    Clear accumulated_cloud_.
//
// 4. publishTransform()  [20 Hz]
//    Broadcast the latest accepted map->odom on TF.
//
// 5. initialPoseCallback()  [on RViz "2D Pose Estimate"]
//    Convert the clicked map->base pose into a map->odom guess, and set
//    needs_recovery_ = true so the next cycle runs coarse-to-fine from it.
//
// Limits: this refines from a guess; it does not search the whole map. It recovers
// from roughly 1-3 m / 20-30 deg of error. For larger errors use a global method
// such as KISS-Matcher (global_relocalization_kiss_matcher).
// =====================================================================================

#include "global_small_gicp_relocalization/global_small_gicp_relocalization.hpp"

namespace global_small_gicp_relocalization
{

// -------------------------------------------------------------------------------------
// Constructor: parameters, map loading, map preprocessing, subscribers and timers
// -------------------------------------------------------------------------------------
GlobalSmallGicpRelocalizationNode::GlobalSmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("global_small_gicp_relocalization", options),
  result_t_(Eigen::Isometry3d::Identity()),
  previous_result_t_(Eigen::Isometry3d::Identity()),
  needs_recovery_(true)  // the starting pose (init_pose) may be slightly wrong
{

  // ---- Parameters -------------------------------------------------------------------
  // Voxel sizes [m]. Bigger voxels = fewer points, smoother cloud, wider basin of attraction.
  this->declare_parameter("global_leaf_size", 0.25);      // fine level, map
  this->declare_parameter("registered_leaf_size", 0.25);  // fine level, scan
  this->declare_parameter("coarse_leaf_size", 0.8);       // coarse level, map and scan
  this->declare_parameter("medium_leaf_size", 0.5);       // medium level, map and scan

  // Correspondence search radius, squared [m^2]. Point pairs farther apart are ignored.
  this->declare_parameter("coarse_max_dist_sq", 9.0);   // 3.0 m
  this->declare_parameter("medium_max_dist_sq", 2.25);  // 1.5 m
  this->declare_parameter("max_dist_sq", 1.0);          // 1.0 m, fine level

  // Quality gate: share of scan points that must match the map for a pose to be accepted.
  this->declare_parameter("min_inlier_ratio", 0.5);     // 0.0 disables the check

  this->declare_parameter("num_threads", 4);
  this->declare_parameter("num_neighbors", 20);  // neighbours used to estimate each covariance

  // Frames
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("base_frame", "");
  this->declare_parameter("robot_base_frame", "");
  this->declare_parameter("lidar_frame", "");

  // Inputs
  this->declare_parameter("prior_pcd_file", "");
  this->declare_parameter("init_pose", std::vector<double>{0., 0., 0., 0., 0., 0.});
  this->declare_parameter("input_cloud_topic", "registered_scan");

  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("coarse_leaf_size", coarse_leaf_size_);
  this->get_parameter("medium_leaf_size", medium_leaf_size_);
  this->get_parameter("coarse_max_dist_sq", coarse_max_dist_sq_);
  this->get_parameter("medium_max_dist_sq", medium_max_dist_sq_);
  this->get_parameter("min_inlier_ratio", min_inlier_ratio_);
  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  this->get_parameter("init_pose", init_pose_);
  this->get_parameter("input_cloud_topic", input_cloud_topic_);

  // ---- Starting guess of map->odom from init_pose = [x, y, z, roll, pitch, yaw] ------
  if (!init_pose_.empty() && init_pose_.size() >= 6) {
    result_t_.translation() << init_pose_[0], init_pose_[1], init_pose_[2];
    result_t_.linear() =
      Eigen::AngleAxisd(init_pose_[5], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(init_pose_[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(init_pose_[3], Eigen::Vector3d::UnitX()).toRotationMatrix();
  }

  previous_result_t_ = result_t_;

  // ---- Buffers and GICP solver ------------------------------------------------------
  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  global_map_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

  register_ = std::make_shared<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>();

  // ---- TF ---------------------------------------------------------------------------
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  // ---- Map: load the .pcd, then build the coarse / medium / fine levels --------------
  loadGlobalMap(prior_pcd_file_);
  preprocessTargetCloud();

  // ---- Subscribers ------------------------------------------------------------------
  // Scans from the LIO (already in the odom frame)
  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic_, 10,
    std::bind(&GlobalSmallGicpRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1));

  // Manual pose from RViz "2D Pose Estimate"
  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&GlobalSmallGicpRelocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  // ---- Timers -----------------------------------------------------------------------
  register_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),  // 2 Hz: match accumulated scans to the map
    std::bind(&GlobalSmallGicpRelocalizationNode::performRegistration, this));

  transform_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),  // 20 Hz: keep map->odom alive on TF
    std::bind(&GlobalSmallGicpRelocalizationNode::publishTransform, this));
}

// -------------------------------------------------------------------------------------
// Load the prior map (.pcd) and move it from the lidar frame into the robot base frame.
// Blocks until the base->lidar TF is available (robot_state_publisher must be running).
// -------------------------------------------------------------------------------------
void GlobalSmallGicpRelocalizationNode::loadGlobalMap(const std::string & file_name)
{

  if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_name, *global_map_) == -1) {
    RCLCPP_ERROR(this->get_logger(), "Couldn't read PCD file: %s", file_name.c_str());
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Loaded global map with %zu points", global_map_->points.size());

  // The map was built by the LIO in the lidar's odometry frame (`lidar_odom`).
  // Shift it by the static base->lidar mounting transform so it lines up with `odom`.
  Eigen::Affine3d odom_to_lidar_odom;
  while (true) {
    try {
      auto tf_stamped = tf_buffer_->lookupTransform(
        base_frame_, lidar_frame_, this->now(), rclcpp::Duration::from_seconds(1.0));
      odom_to_lidar_odom = tf2::transformToEigen(tf_stamped.transform);
      RCLCPP_INFO_STREAM(
        this->get_logger(), "odom_to_lidar_odom: translation = "
                              << odom_to_lidar_odom.translation().transpose() << ", rpy = "
                              << odom_to_lidar_odom.rotation().eulerAngles(0, 1, 2).transpose());
      break;
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s Retrying...", ex.what());
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
  }
  pcl::transformPointCloud(*global_map_, *global_map_, odom_to_lidar_odom);
}

// -------------------------------------------------------------------------------------
// Every scan: store it. Matching happens later in performRegistration().
// -------------------------------------------------------------------------------------
void GlobalSmallGicpRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{

  last_scan_time_ = msg->header.stamp;
  current_scan_frame_id_ = msg->header.frame_id;

  pcl::PointCloud<pcl::PointXYZ>::Ptr scan(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromROSMsg(*msg, *scan);

  // Accumulate scans between matches: a denser cloud gives a more reliable match
  *accumulated_cloud_ += *scan;
}

// -------------------------------------------------------------------------------------
// 2 Hz: match the accumulated scans to the map and update map->odom.
// Normal tracking runs FINE only. Recovery runs COARSE -> MEDIUM -> FINE.
// -------------------------------------------------------------------------------------
void GlobalSmallGicpRelocalizationNode::performRegistration()
{

  if (accumulated_cloud_->empty()) {
    RCLCPP_WARN(this->get_logger(), "No accumulated points to process.");
    return;
  }

  if (!target_ || target_->empty()) {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000, "Global map is empty, check prior_pcd_file.");
    accumulated_cloud_->clear();
    return;
  }

  // Start from the last accepted map->odom
  Eigen::Isometry3d guess = previous_result_t_;

  // ---- Recovery: coarse -> medium, only when the guess may be wrong ------------------
  if (needs_recovery_) {
    // COARSE: big voxels and a wide search radius tolerate a guess that is metres off
    coarse_source_ = prepareSource(coarse_leaf_size_);
    auto coarse = alignLevel(
      *coarse_target_, *coarse_target_tree_, *coarse_source_, coarse_max_dist_sq_, 30, guess);
    if (coarse.converged) {
      guess = coarse.T_target_source;
    }

    // MEDIUM: refine the coarse result with smaller voxels and a tighter radius
    medium_source_ = prepareSource(medium_leaf_size_);
    auto medium = alignLevel(
      *medium_target_, *medium_target_tree_, *medium_source_, medium_max_dist_sq_, 20, guess);
    if (medium.converged) {
      guess = medium.T_target_source;
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Coarse-to-fine: coarse %s (inliers %.2f), medium %s (inliers %.2f)",
      coarse.converged ? "converged" : "failed", inlierRatio(coarse, *coarse_source_),
      medium.converged ? "converged" : "failed", inlierRatio(medium, *medium_source_));
  }

  // ---- FINE: always runs (this alone is normal tracking) -----------------------------
  source_ = prepareSource(registered_leaf_size_);
  auto fine = alignLevel(*target_, *target_tree_, *source_, max_dist_sq_, 10, guess);
  const double fine_ratio = inlierRatio(fine, *source_);

  // ---- Quality gate ------------------------------------------------------------------
  // Accept only a converged fine result that matches the map well,
  // so a wrong coarse result can never move the robot to a wrong place.
  if (fine.converged && fine_ratio >= min_inlier_ratio_) {
    if (needs_recovery_) {
      RCLCPP_INFO(this->get_logger(), "Pose recovered (fine inlier ratio %.2f).", fine_ratio);
    }

    result_t_ = previous_result_t_ = fine.T_target_source;
    needs_recovery_ = false;  // back to normal tracking
  } else {
    // Keep the last good map->odom and try coarse-to-fine next cycle
    RCLCPP_WARN(
      this->get_logger(),
      "Fine GICP rejected (converged: %s, inlier ratio %.2f < %.2f). "
      "Running coarse-to-fine on the next scan.",
      fine.converged ? "yes" : "no", fine_ratio, min_inlier_ratio_);
    needs_recovery_ = true;
  }

  // Start collecting fresh scans for the next cycle
  accumulated_cloud_->clear();
}

// -------------------------------------------------------------------------------------
// Prepare the accumulated scan for one level:
// voxel downsample to leaf_size, then estimate a covariance for every point
// (GICP matches local surface shapes, not just single points).
// -------------------------------------------------------------------------------------
GlobalSmallGicpRelocalizationNode::CovCloud::Ptr
GlobalSmallGicpRelocalizationNode::prepareSource(double leaf_size) const
{

  auto cloud = small_gicp::voxelgrid_sampling_omp<pcl::PointCloud<pcl::PointXYZ>, CovCloud>(
    *accumulated_cloud_, leaf_size, num_threads_);
  small_gicp::estimate_covariances_omp(*cloud, num_neighbors_, num_threads_);
  return cloud;
}

// -------------------------------------------------------------------------------------
// One GICP pass: align `source` (scan) to `target` (map level), starting at init_guess.
// Returns the transform T(target <- source) = map->odom, plus convergence and inlier count.
// -------------------------------------------------------------------------------------
small_gicp::RegistrationResult GlobalSmallGicpRelocalizationNode::alignLevel(
  const CovCloud & target, const CovKdTree & target_tree, const CovCloud & source,
  double max_dist_sq, int max_iterations, const Eigen::Isometry3d & init_guess) const
{

  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq;          // ignore pairs farther than this
  register_->optimizer.max_iterations = max_iterations;
  return register_->align(target, source, target_tree, init_guess);
}

// -------------------------------------------------------------------------------------
// Share of scan points that found a map point within the search radius (0..1).
// Low values mean the scan does not fit the map at this pose.
// -------------------------------------------------------------------------------------
double GlobalSmallGicpRelocalizationNode::inlierRatio(
  const small_gicp::RegistrationResult & result, const CovCloud & source)
{

  if (source.empty()) {
    return 0.0;
  }

  return static_cast<double>(result.num_inliers) / static_cast<double>(source.size());
}

// -------------------------------------------------------------------------------------
// 20 Hz: broadcast the latest accepted map->odom.
// -------------------------------------------------------------------------------------
void GlobalSmallGicpRelocalizationNode::publishTransform()
{

  if (result_t_.matrix().isZero()) {
    return;
  }

  geometry_msgs::msg::TransformStamped transform_stamped;
  // Stamp slightly in the future so TF lookups at "now" do not fail on a just-missed stamp.
  // See https://robotics.stackexchange.com/a/96615
  transform_stamped.header.stamp = last_scan_time_ + rclcpp::Duration::from_seconds(0.1);
  transform_stamped.header.frame_id = map_frame_;
  transform_stamped.child_frame_id = odom_frame_;

  const Eigen::Vector3d translation = result_t_.translation();
  const Eigen::Quaterniond rotation(result_t_.rotation());

  transform_stamped.transform.translation.x = translation.x();
  transform_stamped.transform.translation.y = translation.y();
  transform_stamped.transform.translation.z = translation.z();
  transform_stamped.transform.rotation.x = rotation.x();
  transform_stamped.transform.rotation.y = rotation.y();
  transform_stamped.transform.rotation.z = rotation.z();
  transform_stamped.transform.rotation.w = rotation.w();

  tf_broadcaster_->sendTransform(transform_stamped);
}

// -------------------------------------------------------------------------------------
// RViz "2D Pose Estimate": the user clicked where the robot is in the map.
// Turn map->base into map->odom and use it as the new (approximate) guess.
// -------------------------------------------------------------------------------------
void GlobalSmallGicpRelocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{

  RCLCPP_INFO(
    this->get_logger(), "Received initial pose: [x: %f, y: %f, z: %f]", msg->pose.pose.position.x,
    msg->pose.pose.position.y, msg->pose.pose.position.z);

  // Clicked pose of the robot base in the map
  Eigen::Isometry3d map_to_robot_base = Eigen::Isometry3d::Identity();
  map_to_robot_base.translation() << msg->pose.pose.position.x, msg->pose.pose.position.y,
    msg->pose.pose.position.z;
  map_to_robot_base.linear() = Eigen::Quaterniond(
                                 msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                 msg->pose.pose.orientation.y, msg->pose.pose.orientation.z)
                                 .toRotationMatrix();

  try {
    // base <- scan frame (odom), so map->odom = map->base * base->odom
    auto transform =
      tf_buffer_->lookupTransform(robot_base_frame_, current_scan_frame_id_, tf2::TimePointZero);
    Eigen::Isometry3d robot_base_to_odom = tf2::transformToEigen(transform.transform);
    Eigen::Isometry3d map_to_odom = map_to_robot_base * robot_base_to_odom;

    previous_result_t_ = result_t_ = map_to_odom;
    needs_recovery_ = true;  // a clicked pose is only approximate -> run coarse-to-fine
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Could not transform initial pose from %s to %s: %s",
      robot_base_frame_.c_str(), current_scan_frame_id_.c_str(), ex.what());
  }
}

// -------------------------------------------------------------------------------------
// Build the map at three resolutions (done once at startup).
// Each level: voxel downsample -> per-point covariances -> KD-tree for fast lookups.
// -------------------------------------------------------------------------------------
void GlobalSmallGicpRelocalizationNode::preprocessTargetCloud()
{

  auto build_level = [this](double leaf_size, CovCloud::Ptr & cloud, std::shared_ptr<CovKdTree> & tree) {
    cloud = small_gicp::voxelgrid_sampling_omp<pcl::PointCloud<pcl::PointXYZ>, CovCloud>(
      *global_map_, leaf_size, num_threads_);
    small_gicp::estimate_covariances_omp(*cloud, num_neighbors_, num_threads_);
    tree = std::make_shared<CovKdTree>(cloud, small_gicp::KdTreeBuilderOMP(num_threads_));
  };

  build_level(coarse_leaf_size_, coarse_target_, coarse_target_tree_);  // coarse (0.8 m)
  build_level(medium_leaf_size_, medium_target_, medium_target_tree_);  // medium (0.5 m)
  build_level(global_leaf_size_, target_, target_tree_);                // fine   (0.25 m)

  RCLCPP_INFO(
    this->get_logger(), "Map levels: coarse %zu, medium %zu, fine %zu points",
    coarse_target_->size(), medium_target_->size(), target_->size());
}

}  // namespace global_small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(global_small_gicp_relocalization::GlobalSmallGicpRelocalizationNode)
