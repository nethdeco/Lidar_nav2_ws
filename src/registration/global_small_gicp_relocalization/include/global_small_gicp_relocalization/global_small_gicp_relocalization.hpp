#ifndef GLOBAL_SMALL_GICP_RELOCALIZATION_HPP_
#define GLOBAL_SMALL_GICP_RELOCALIZATION_HPP_

#include <memory>
#include <string>
#include <vector>

#include "pcl/common/transforms.h"
#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "pcl/io/pcd_io.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "small_gicp/ann/kdtree_omp.hpp"
#include "small_gicp/factors/gicp_factor.hpp"
#include "small_gicp/pcl/pcl_point.hpp"
#include "small_gicp/registration/reduction_omp.hpp"
#include "small_gicp/registration/registration.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace global_small_gicp_relocalization
{

class GlobalSmallGicpRelocalizationNode : public rclcpp::Node
{
  using CovCloud = pcl::PointCloud<pcl::PointCovariance>;
  using CovKdTree = small_gicp::KdTree<CovCloud>;

public:
  explicit GlobalSmallGicpRelocalizationNode(const rclcpp::NodeOptions & options);

private:
  void registeredPcdCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void loadGlobalMap(const std::string & file_name);
  void performRegistration();
  void publishTransform();
  void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void preprocessTargetCloud();

  // Downsample accumulated_cloud_ at leaf_size and estimate covariances
  CovCloud::Ptr prepareSource(double leaf_size) const;
  // One GICP pass against one resolution level of the map
  small_gicp::RegistrationResult alignLevel(
    const CovCloud & target, const CovKdTree & target_tree, const CovCloud & source,
    double max_dist_sq, int max_iterations, const Eigen::Isometry3d & init_guess) const;
  // Fraction of source points that found a map correspondence (0..1)
  static double inlierRatio(const small_gicp::RegistrationResult & result, const CovCloud & source);

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pcd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;

  float global_leaf_size_;
  float registered_leaf_size_;
  float coarse_leaf_size_;   // coarse level voxel size (map and scan)
  float medium_leaf_size_;   // medium level voxel size (map and scan)
  // The fine level uses global_leaf_size_ (map) and registered_leaf_size_ (scan)

  float coarse_max_dist_sq_;  // correspondence distance^2 at coarse level (wide: pulls in bad guess)
  float medium_max_dist_sq_;  // correspondence distance^2 at medium level
  float min_inlier_ratio_;    // fine result is accepted only above this inlier ratio

  // true  -> run coarse -> medium -> fine (startup, new /initialpose, or tracking failure)
  // false -> run fine only (normal tracking)
  bool needs_recovery_;

  int num_threads_;
  int num_neighbors_;
  float max_dist_sq_;
  std::vector<double> init_pose_;

  std::string map_frame_;
  std::string odom_frame_;
  std::string prior_pcd_file_;
  std::string base_frame_;
  std::string robot_base_frame_;
  std::string lidar_frame_;
  std::string current_scan_frame_id_;
  std::string input_cloud_topic_;
  rclcpp::Time last_scan_time_;
  Eigen::Isometry3d result_t_;
  Eigen::Isometry3d previous_result_t_;

  pcl::PointCloud<pcl::PointXYZ>::Ptr global_map_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr registered_scan_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr accumulated_cloud_;

  // Map at three resolutions. target_ is the fine level.
  CovCloud::Ptr coarse_target_;
  CovCloud::Ptr medium_target_;
  CovCloud::Ptr target_;

  // Current scan at the same three resolutions. source_ is the fine level.
  // GICP only needs a KD-tree for the target, so there are no source trees.
  CovCloud::Ptr coarse_source_;
  CovCloud::Ptr medium_source_;
  CovCloud::Ptr source_;

  std::shared_ptr<CovKdTree> coarse_target_tree_;
  std::shared_ptr<CovKdTree> medium_target_tree_;
  std::shared_ptr<CovKdTree> target_tree_;

  std::shared_ptr<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>
    register_;

  rclcpp::TimerBase::SharedPtr transform_timer_;
  rclcpp::TimerBase::SharedPtr register_timer_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace global_small_gicp_relocalization

#endif  // GLOBAL_SMALL_GICP_RELOCALIZATION_HPP_
