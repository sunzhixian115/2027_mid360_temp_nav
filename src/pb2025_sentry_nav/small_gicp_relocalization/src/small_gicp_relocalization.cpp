// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "small_gicp_relocalization/small_gicp_relocalization.hpp"

#include "pcl/common/transforms.h"
#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace small_gicp_relocalization
{

SmallGicpRelocalizationNode::SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("small_gicp_relocalization", options),
  result_t_(Eigen::Isometry3d::Identity()),
  previous_result_t_(Eigen::Isometry3d::Identity())
{
  this->declare_parameter("num_threads", 4);
  this->declare_parameter("num_neighbors", 20);
  this->declare_parameter("global_leaf_size", 0.25);
  this->declare_parameter("registered_leaf_size", 0.25);
  this->declare_parameter("max_dist_sq", 1.0);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("base_frame", "");
  this->declare_parameter("robot_base_frame", "");
  this->declare_parameter("lidar_frame", "");
  this->declare_parameter("prior_pcd_file", "");
  this->declare_parameter("init_pose", std::vector<double>{0., 0., 0., 0., 0., 0.});

  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  this->get_parameter("init_pose", init_pose_);

  // [x, y, z, roll, pitch, yaw] - init_pose parameters
  if (!init_pose_.empty() && init_pose_.size() >= 6) {
    result_t_.translation() << init_pose_[0], init_pose_[1], init_pose_[2];
    result_t_.linear() =
      Eigen::AngleAxisd(init_pose_[5], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(init_pose_[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(init_pose_[3], Eigen::Vector3d::UnitX()).toRotationMatrix();
  }
  previous_result_t_ = result_t_;

  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  global_map_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  register_ = std::make_shared<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  loadGlobalMap(prior_pcd_file_);

  RCLCPP_INFO(
    this->get_logger(),
    "Frames: map='%s', odom='%s', base='%s', robot_base='%s', lidar='%s'",
    map_frame_.c_str(), odom_frame_.c_str(), base_frame_.c_str(), robot_base_frame_.c_str(),
    lidar_frame_.c_str());

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "registered_scan", 10,
    std::bind(&SmallGicpRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1));

  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&SmallGicpRelocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  transform_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),  // 20 Hz
    std::bind(&SmallGicpRelocalizationNode::publishTransform, this));

  // GICP takes several hundred ms. Running it on the node's executor stalls the 20 Hz
  // map -> odom broadcast, and Nav2 then fails to transform the robot pose.
  register_thread_ = std::thread(&SmallGicpRelocalizationNode::registrationLoop, this);
}

SmallGicpRelocalizationNode::~SmallGicpRelocalizationNode()
{
  {
    std::lock_guard<std::mutex> lock(stop_mutex_);
    stop_requested_ = true;
  }
  stop_cv_.notify_all();
  if (register_thread_.joinable()) {
    register_thread_.join();
  }
}

void SmallGicpRelocalizationNode::registrationLoop()
{
  std::unique_lock<std::mutex> lock(stop_mutex_);
  while (!stop_cv_.wait_for(lock, std::chrono::seconds(1), [this] { return stop_requested_; })) {
    lock.unlock();
    performRegistration();
    lock.lock();
  }
}

void SmallGicpRelocalizationNode::loadGlobalMap(const std::string & file_name)
{
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_name, *global_map_) == -1) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Couldn't read prior PCD file: '%s'. map -> odom will not be published until a valid "
      "prior_pcd_file is supplied.",
      file_name.c_str());
    return;
  }
  if (global_map_->empty()) {
    RCLCPP_ERROR(this->get_logger(), "Prior PCD file is empty: '%s'", file_name.c_str());
    return;
  }

  map_loaded_ = true;
  RCLCPP_INFO(this->get_logger(), "Loaded global map with %zu points", global_map_->points.size());
}

bool SmallGicpRelocalizationNode::initializeRegistration()
{
  if (registration_initialized_) {
    return true;
  }
  if (!map_loaded_) {
    return false;
  }

  // NOTE: Transform global pcd_map (based on `lidar_odom` frame) to the `odom` frame
  Eigen::Affine3d odom_to_lidar_odom;
  try {
    auto tf_stamped = tf_buffer_->lookupTransform(base_frame_, lidar_frame_, tf2::TimePointZero);
    odom_to_lidar_odom = tf2::transformToEigen(tf_stamped.transform);
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Waiting for static TF %s -> %s before initializing relocalization: %s",
      base_frame_.c_str(), lidar_frame_.c_str(), ex.what());
    return false;
  }

  RCLCPP_INFO_STREAM(
    this->get_logger(), "Initializing registration with " << base_frame_ << " -> " << lidar_frame_
                                                              << ", translation = "
                                                              << odom_to_lidar_odom.translation().transpose()
                                                              << ", rpy = "
                                                              << odom_to_lidar_odom.rotation().eulerAngles(0, 1, 2).transpose());
  pcl::transformPointCloud(*global_map_, *global_map_, odom_to_lidar_odom);

  // Downsample points and convert them into pcl::PointCloud<pcl::PointCovariance>
  target_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *global_map_, global_leaf_size_);
  if (!target_ || target_->empty()) {
    RCLCPP_ERROR(this->get_logger(), "Prior PCD produced an empty registration target");
    return false;
  }

  small_gicp::estimate_covariances_omp(*target_, num_neighbors_, num_threads_);
  target_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    target_, small_gicp::KdTreeBuilderOMP(num_threads_));
  registration_initialized_ = true;
  RCLCPP_INFO(this->get_logger(), "Relocalization registration is ready");
  return true;
}

void SmallGicpRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  last_scan_time_ = msg->header.stamp;
  current_scan_frame_id_ = msg->header.frame_id;
  has_scan_ = true;

  pcl::PointCloud<pcl::PointXYZ>::Ptr scan(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromROSMsg(*msg, *scan);
  std::lock_guard<std::mutex> lock(cloud_mutex_);
  *accumulated_cloud_ += *scan;
}

void SmallGicpRelocalizationNode::performRegistration()
{
  if (!initializeRegistration()) {
    return;
  }

  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  {
    std::lock_guard<std::mutex> lock(cloud_mutex_);
    cloud.swap(accumulated_cloud_);
  }

  if (cloud->empty()) {
    return;
  }

  source_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *cloud, registered_leaf_size_);

  if (!source_ || source_->empty()) {
    return;
  }

  small_gicp::estimate_covariances_omp(*source_, num_neighbors_, num_threads_);

  source_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    source_, small_gicp::KdTreeBuilderOMP(num_threads_));

  if (!source_tree_) {
    return;
  }

  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;
  register_->optimizer.max_iterations = 10;

  Eigen::Isometry3d initial_guess;
  uint64_t pose_generation;
  {
    std::lock_guard<std::mutex> lock(result_mutex_);
    initial_guess = previous_result_t_;
    pose_generation = initial_pose_generation_;
  }

  auto result = register_->align(*target_, *source_, *target_tree_, initial_guess);

  if (result.converged) {
    std::lock_guard<std::mutex> lock(result_mutex_);
    // An initial pose received during alignment takes precedence over this result.
    if (pose_generation == initial_pose_generation_) {
      result_t_ = previous_result_t_ = result.T_target_source;
    }
  } else {
    RCLCPP_WARN(this->get_logger(), "GICP did not converge.");
  }
}

void SmallGicpRelocalizationNode::publishTransform()
{
  if (!registration_initialized_) {
    return;
  }

  geometry_msgs::msg::TransformStamped transform_stamped;
  // Publish the initial/last registration result even before the first scan. This keeps the
  // TF tree connected while Point-LIO is warming up; registration updates it once scans arrive.
  transform_stamped.header.stamp = this->now();
  transform_stamped.header.frame_id = map_frame_;
  transform_stamped.child_frame_id = odom_frame_;

  Eigen::Isometry3d map_to_odom;
  {
    std::lock_guard<std::mutex> lock(result_mutex_);
    map_to_odom = result_t_;
  }
  const Eigen::Vector3d translation = map_to_odom.translation();
  const Eigen::Quaterniond rotation(map_to_odom.rotation());

  transform_stamped.transform.translation.x = translation.x();
  transform_stamped.transform.translation.y = translation.y();
  transform_stamped.transform.translation.z = translation.z();
  transform_stamped.transform.rotation.x = rotation.x();
  transform_stamped.transform.rotation.y = rotation.y();
  transform_stamped.transform.rotation.z = rotation.z();
  transform_stamped.transform.rotation.w = rotation.w();

  tf_broadcaster_->sendTransform(transform_stamped);

  if (!has_scan_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Publishing initial %s -> %s; waiting for registered_scan from Point-LIO",
      map_frame_.c_str(), odom_frame_.c_str());
  }
}

void SmallGicpRelocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  RCLCPP_INFO(
    this->get_logger(), "Received initial pose: [x: %f, y: %f, z: %f]", msg->pose.pose.position.x,
    msg->pose.pose.position.y, msg->pose.pose.position.z);

  Eigen::Isometry3d map_to_robot_base = Eigen::Isometry3d::Identity();
  map_to_robot_base.translation() << msg->pose.pose.position.x, msg->pose.pose.position.y,
    msg->pose.pose.position.z;
  map_to_robot_base.linear() = Eigen::Quaterniond(
                                 msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                 msg->pose.pose.orientation.y, msg->pose.pose.orientation.z)
                                 .toRotationMatrix();

  try {
    auto transform =
      tf_buffer_->lookupTransform(robot_base_frame_, current_scan_frame_id_, tf2::TimePointZero);
    Eigen::Isometry3d robot_base_to_odom = tf2::transformToEigen(transform.transform);
    Eigen::Isometry3d map_to_odom = map_to_robot_base * robot_base_to_odom;

    std::lock_guard<std::mutex> lock(result_mutex_);
    previous_result_t_ = result_t_ = map_to_odom;
    ++initial_pose_generation_;
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Could not transform initial pose from %s to %s: %s",
      robot_base_frame_.c_str(), current_scan_frame_id_.c_str(), ex.what());
  }
}

}  // namespace small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_relocalization::SmallGicpRelocalizationNode)
