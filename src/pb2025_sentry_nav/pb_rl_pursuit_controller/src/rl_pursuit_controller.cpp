#include "pb_rl_pursuit_controller/rl_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace pb_rl_pursuit_controller
{

namespace
{

constexpr uint32_t kWeightsMagic = 0x524C5733u;  // "RLW3"
constexpr size_t kObsDim = 46;
constexpr size_t kObsDimCostmap = 146;
constexpr float kCostmapModelMax = 2.5f;
constexpr double kHalfFootprint = 0.30;
constexpr size_t kObsDimDiff = 45;  // must match obs_utils_diff.OBS_DIM
constexpr float kLookaheadScale = 3.20f;
constexpr float kLimitDistScale = 3.50f;
constexpr std::array<float, 12> kLookaheadDists = {
  0.00f, 0.06f, 0.15f, 0.27f, 0.42f, 0.62f,
  0.85f, 1.15f, 1.50f, 1.95f, 2.50f, 3.20f};
constexpr std::array<size_t, 3> kNearDyIndices = {2, 4, 6};
constexpr std::array<float, 4> kCornerDists = {0.45f, 1.00f, 1.75f, 2.60f};

inline float clampf(float v, float lo, float hi)
{
  return std::max(lo, std::min(hi, v));
}

inline float wrapAngle(float a)
{
  constexpr float kPi = 3.14159265358979323846f;
  constexpr float kTwoPi = 2.0f * kPi;
  float r = std::fmod(a + kPi, kTwoPi);
  if (r < 0.0f) {
    r += kTwoPi;
  }
  return r - kPi;
}

inline void worldToTangent(float vx, float vy, float psi, float & ux, float & uy)
{
  const float c = std::cos(psi);
  const float s = std::sin(psi);
  ux = c * vx + s * vy;
  uy = -s * vx + c * vy;
}

inline Vec2 tangentToWorld(float ux, float uy, float psi)
{
  const float c = std::cos(psi);
  const float s = std::sin(psi);
  return Vec2{c * ux - s * uy, s * ux + c * uy};
}

}  // namespace

// ============================================================================
// Pure-C++ Zero-Dependency MLP Inference (bit-exact match to PyTorch/ONNX)
// ============================================================================

bool MlpPolicy::loadBinary(const std::string & path, uint32_t expected_in_dim)
{
  std::ifstream ifs(path, std::ios::binary);
  if (!ifs.is_open()) {
    return false;
  }

  uint32_t header[5] = {0, 0, 0, 0, 0};
  ifs.read(reinterpret_cast<char *>(header), sizeof(header));
  if (!ifs || header[0] != kWeightsMagic) {
    return false;
  }

  in_dim = header[1];
  h1 = header[2];
  h2 = header[3];
  out_dim = header[4];
  if (in_dim != expected_in_dim || out_dim != 2) {
    return false;
  }

  w0.resize(static_cast<size_t>(h1) * in_dim);
  b0.resize(h1);
  w1.resize(static_cast<size_t>(h2) * h1);
  b1.resize(h2);
  w2.resize(static_cast<size_t>(out_dim) * h2);
  b2.resize(out_dim);

  auto readVec = [&](std::vector<float> & vec) -> bool {
    ifs.read(reinterpret_cast<char *>(vec.data()), static_cast<std::streamsize>(vec.size() * sizeof(float)));
    return static_cast<bool>(ifs);
  };

  if (!readVec(w0) || !readVec(b0) || !readVec(w1) || !readVec(b1) || !readVec(w2) || !readVec(b2)) {
    return false;
  }
  loaded = true;
  return true;
}

std::array<float, 2> MlpPolicy::predict(const std::vector<float> & obs) const
{
  std::vector<float> a1(h1, 0.0f);
  for (uint32_t i = 0; i < h1; ++i) {
    const float * row = &w0[static_cast<size_t>(i) * in_dim];
    float acc = b0[i];
    for (uint32_t j = 0; j < in_dim; ++j) {
      acc += row[j] * obs[j];
    }
    a1[i] = std::tanh(acc);
  }

  std::vector<float> a2(h2, 0.0f);
  for (uint32_t i = 0; i < h2; ++i) {
    const float * row = &w1[static_cast<size_t>(i) * h1];
    float acc = b1[i];
    for (uint32_t j = 0; j < h1; ++j) {
      acc += row[j] * a1[j];
    }
    a2[i] = std::tanh(acc);
  }

  std::array<float, 2> out{0.0f, 0.0f};
  for (uint32_t i = 0; i < 2; ++i) {
    const float * row = &w2[static_cast<size_t>(i) * h2];
    float acc = b2[i];
    for (uint32_t j = 0; j < h2; ++j) {
      acc += row[j] * a2[j];
    }
    out[i] = clampf(acc, -1.0f, 1.0f);
  }
  return out;
}

// ============================================================================
// Nav2 Controller Plugin Implementation
// ============================================================================

void RlPursuitController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  node_ = parent;
  if (!node) {
    throw nav2_core::PlannerException("RlPursuitController: unable to lock lifecycle node!");
  }

  tf_ = tf;
  costmap_ros_ = costmap_ros;
  plugin_name_ = name;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".drive_mode", rclcpp::ParameterValue(std::string("omni")));
  node->get_parameter(plugin_name_ + ".drive_mode", drive_mode_);
  if (drive_mode_ != "omni" && drive_mode_ != "diff" && drive_mode_ != "omni_costmap") {
    throw nav2_core::PlannerException(
      "RlPursuitController: drive_mode must be omni, omni_costmap, or diff, got: " + drive_mode_);
  }

  const std::string default_bin_name =
    drive_mode_ == "omni_costmap" ? "omni_lesson5_final_review.bin" :
    (drive_mode_ == "diff" ? "diff_v1_2mps_smooth.bin" : "omni_v4_2p5mps_smooth.bin");
  std::string pkg_share;
  std::string default_weights;
  try {
    pkg_share = ament_index_cpp::get_package_share_directory("pb_rl_pursuit_controller");
    default_weights = pkg_share + "/models/" + default_bin_name;
  } catch (const std::exception &) {
    default_weights = "models/" + default_bin_name;
  }

  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".weights_path", rclcpp::ParameterValue(default_weights));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".v_model_max", rclcpp::ParameterValue(2.5));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".v_cap", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".yaw_lead_time", rclcpp::ParameterValue(0.08));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".goal_stop_dist", rclcpp::ParameterValue(0.08));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".transform_tolerance", rclcpp::ParameterValue(0.2));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".vel_filter_alpha", rclcpp::ParameterValue(0.65));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".w_filter_alpha", rclcpp::ParameterValue(0.40));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".cmd_smooth_alpha", rclcpp::ParameterValue(0.50));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".cmd_smooth_alpha_w", rclcpp::ParameterValue(0.35));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".lateral_gain", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".angular_gain", rclcpp::ParameterValue(0.90));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".w_deadband", rclcpp::ParameterValue(0.08));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".w_max_accel", rclcpp::ParameterValue(3.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".plan_update_threshold", rclcpp::ParameterValue(0.10));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".align_goal_yaw", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".goal_align_dist", rclcpp::ParameterValue(0.15));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".goal_yaw_tolerance", rclcpp::ParameterValue(0.20));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".goal_yaw_kp", rclcpp::ParameterValue(2.2));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".goal_yaw_w_max", rclcpp::ParameterValue(1.5));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".goal_yaw_w_min", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".w_model_max", rclcpp::ParameterValue(3.0));

  node->get_parameter(plugin_name_ + ".weights_path", weights_path_);
  if (weights_path_.empty()) {
    weights_path_ = default_weights;
  } else if (weights_path_[0] != '/' && !pkg_share.empty()) {
    // 支持相对路径（如 "models/omni_v4_2p5mps_smooth.bin" 或 "omni_v4_2p5mps_smooth.bin"），跨机器拷贝免改路径
    if (weights_path_.rfind("models/", 0) == 0) {
      weights_path_ = pkg_share + "/" + weights_path_;
    } else {
      weights_path_ = pkg_share + "/models/" + weights_path_;
    }
  }
  node->get_parameter(plugin_name_ + ".v_model_max", v_model_max_);
  node->get_parameter(plugin_name_ + ".v_cap", v_cap_);
  node->get_parameter(plugin_name_ + ".yaw_lead_time", yaw_lead_time_);
  node->get_parameter(plugin_name_ + ".goal_stop_dist", goal_stop_dist_);
  node->get_parameter(plugin_name_ + ".transform_tolerance", transform_tolerance_);
  node->get_parameter(plugin_name_ + ".vel_filter_alpha", vel_filter_alpha_);
  node->get_parameter(plugin_name_ + ".w_filter_alpha", w_filter_alpha_);
  node->get_parameter(plugin_name_ + ".cmd_smooth_alpha", cmd_smooth_alpha_);
  node->get_parameter(plugin_name_ + ".cmd_smooth_alpha_w", cmd_smooth_alpha_w_);
  node->get_parameter(plugin_name_ + ".lateral_gain", lateral_gain_);
  node->get_parameter(plugin_name_ + ".angular_gain", angular_gain_);
  node->get_parameter(plugin_name_ + ".w_deadband", w_deadband_);
  node->get_parameter(plugin_name_ + ".w_max_accel", w_max_accel_);
  node->get_parameter(plugin_name_ + ".plan_update_threshold", plan_update_threshold_);
  node->get_parameter(plugin_name_ + ".align_goal_yaw", align_goal_yaw_);
  node->get_parameter(plugin_name_ + ".goal_align_dist", goal_align_dist_);
  node->get_parameter(plugin_name_ + ".goal_yaw_tolerance", goal_yaw_tolerance_);
  node->get_parameter(plugin_name_ + ".goal_yaw_kp", goal_yaw_kp_);
  node->get_parameter(plugin_name_ + ".goal_yaw_w_max", goal_yaw_w_max_);
  node->get_parameter(plugin_name_ + ".goal_yaw_w_min", goal_yaw_w_min_);
  node->get_parameter(plugin_name_ + ".w_model_max", w_model_max_);
  speed_limit_cap_ = v_model_max_;

  const bool costmap_policy = drive_mode_ == "omni_costmap";
  if (costmap_policy && std::abs(v_model_max_ - kCostmapModelMax) > 1e-6) {
    throw nav2_core::PlannerException("RlPursuitController: omni_costmap requires v_model_max=2.5");
  }
  const uint32_t expected_dim = costmap_policy ? kObsDimCostmap :
    (drive_mode_ == "diff" ? kObsDimDiff : kObsDim);
  if (!policy_.loadBinary(weights_path_, expected_dim)) {
    throw nav2_core::PlannerException(
      "RlPursuitController: failed to load " + drive_mode_ + " weights (expected obs dim " +
      std::to_string(expected_dim) + ") from: " + weights_path_);
  }

  local_path_pub_ = node->create_publisher<nav_msgs::msg::Path>("local_plan", 1);
  tunnel_limit_sub_ = node->create_subscription<geometry_msgs::msg::Vector3>(
    "rl_speed_limit", 10,
    std::bind(&RlPursuitController::speedLimitCallback, this, std::placeholders::_1));

  RCLCPP_INFO(
    logger_,
    "RlPursuitController configured: weights=%s (in=%u, h1=%u, h2=%u, out=%u) | "
    "drive_mode=%s, v_model_max=%.2f m/s, w_model_max=%.2f rad/s, v_cap=%.2f m/s, yaw_lead=%.3f s",
    weights_path_.c_str(), policy_.in_dim, policy_.h1, policy_.h2, policy_.out_dim,
    drive_mode_.c_str(), v_model_max_, w_model_max_, v_cap_, yaw_lead_time_);
}

void RlPursuitController::cleanup()
{
  RCLCPP_INFO(logger_, "Cleaning up RlPursuitController");
  local_path_pub_.reset();
  tunnel_limit_sub_.reset();
  dyn_params_handler_.reset();
}

void RlPursuitController::activate()
{
  if (drive_mode_ == "omni_costmap") {
    has_prev_pose_ = false;
    vel_world_filt_ = vel_prev_world_ = act_prev1_world_ = act_prev2_world_ = Vec2{};
    motion_history_.fill(MotionSample{});
    yaw_rate_filt_ = 0.;
  }
  RCLCPP_INFO(logger_, "Activating RlPursuitController");
  local_path_pub_->on_activate();
  auto node = node_.lock();
  if (node) {
    dyn_params_handler_ = node->add_on_set_parameters_callback(
      std::bind(&RlPursuitController::dynamicParametersCallback, this, std::placeholders::_1));
  }
}

void RlPursuitController::deactivate()
{
  RCLCPP_INFO(logger_, "Deactivating RlPursuitController");
  local_path_pub_->on_deactivate();
  dyn_params_handler_.reset();
}

void RlPursuitController::speedLimitCallback(const geometry_msgs::msg::Vector3::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  v_limit_now_ = clampf(static_cast<float>(msg->x), 0.0f, static_cast<float>(v_model_max_));
  v_limit_ahead_ = clampf(static_cast<float>(msg->y), 0.0f, static_cast<float>(v_model_max_));
  dist_to_limit_ = static_cast<float>(msg->z);
  last_tunnel_limit_time_ = clock_->now();
  has_tunnel_limit_ = true;
}

void RlPursuitController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (speed_limit <= 0.0) {
    speed_limit_cap_ = v_model_max_;
  } else if (percentage) {
    speed_limit_cap_ = std::max(0.1, v_model_max_ * speed_limit / 100.0);
  } else {
    speed_limit_cap_ = std::min(v_model_max_, speed_limit);
  }
}

void RlPursuitController::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (path.poses.empty()) {
    path_pts_.clear();
    arc_s_.clear();
    hint_idx_ = -1;
    return;
  }

  const std::string new_frame = path.header.frame_id.empty() ? "map" : path.header.frame_id;
  // Always capture the goal's target orientation (e.g. RViz2 2D Goal Pose arrow)
  const auto & goal_q = path.poses.back().pose.orientation;
  const double q_norm =
    goal_q.x * goal_q.x + goal_q.y * goal_q.y + goal_q.z * goal_q.z + goal_q.w * goal_q.w;
  if (q_norm > 1e-6) {
    goal_yaw_ = tf2::getYaw(goal_q);
    has_goal_yaw_ = true;
  }

  std::vector<Vec2> raw;
  raw.reserve(path.poses.size());
  for (const auto & ps : path.poses) {
    raw.push_back(Vec2{static_cast<float>(ps.pose.position.x), static_cast<float>(ps.pose.position.y)});
  }

  const bool goal_moved =
    path_pts_.empty() ||
    std::hypot(raw.back().x - path_pts_.back().x, raw.back().y - path_pts_.back().y) >= 0.15f;
  if (goal_moved) {
    aligning_goal_yaw_ = false;
  }

  // Anti-jitter plan hysteresis: ignore 8Hz Theta* grid quantization wobble (< plan_update_threshold_)
  // when goal hasn't moved, robot is still near the existing path, and no real detour/obstacle appeared.
  if (
    plan_update_threshold_ > 1e-4 && has_prev_pose_ &&
    path_pts_.size() >= 2 && raw.size() >= 2 && new_frame == plan_frame_)
  {
    const float goal_shift = std::hypot(
      raw.back().x - path_pts_.back().x, raw.back().y - path_pts_.back().y);
    if (goal_shift < 0.15f) {
      float cur_s = 0.0f, cur_cte = 0.0f;
      int cur_seg = 0;
      Vec2 cur_proj;
      projectOntoPath(prev_pos_, hint_idx_, cur_s, cur_cte, cur_seg, cur_proj);
      if (cur_cte < 0.25f) {
        // Measure max lateral deviation of new plan (up to 3.2m ahead) from current smooth path
        float max_dev = 0.0f;
        float accum = 0.0f;
        const size_t stride = std::max<size_t>(1, raw.size() / 24);
        for (size_t i = 0; i < raw.size(); i += stride) {
          if (i > 0) {
            accum += std::hypot(raw[i].x - raw[i - stride].x, raw[i].y - raw[i - stride].y);
          }
          if (accum > 3.5f) {
            break;
          }
          float ds_tmp = 0.0f, d_tmp = 0.0f;
          int seg_tmp = 0;
          Vec2 pt_tmp;
          projectOntoPath(raw[i], -1, ds_tmp, d_tmp, seg_tmp, pt_tmp);
          if (d_tmp > max_dev) {
            max_dev = d_tmp;
          }
        }
        if (max_dev < static_cast<float>(plan_update_threshold_)) {
          return;  // Same corridor, only grid jitter -> keep existing smooth path!
        }
      }
    }
  }

  if (plan_frame_ != new_frame && drive_mode_ == "omni_costmap") {
    has_prev_pose_ = false;
    vel_world_filt_ = vel_prev_world_ = act_prev1_world_ = act_prev2_world_ = Vec2{};
    motion_history_.fill(MotionSample{});
    yaw_rate_filt_ = 0.;
  }
  plan_frame_ = new_frame;
  resamplePath(raw, 0.05f);
  hint_idx_ = -1;  // Plan meaningfully changed -> re-localize closest segment cleanly
}

void RlPursuitController::resamplePath(const std::vector<Vec2> & raw_pts, float step)
{
  std::vector<Vec2> clean;
  clean.reserve(raw_pts.size());
  for (const auto & p : raw_pts) {
    if (clean.empty()) {
      clean.push_back(p);
    } else {
      const float dx = p.x - clean.back().x;
      const float dy = p.y - clean.back().y;
      if (std::hypot(dx, dy) > 1e-4f) {
        clean.push_back(p);
      }
    }
  }

  if (clean.size() < 2) {
    path_pts_ = clean;
    arc_s_.assign(clean.size(), 0.0f);
    return;
  }

  std::vector<float> s_raw(clean.size(), 0.0f);
  for (size_t i = 1; i < clean.size(); ++i) {
    s_raw[i] = s_raw[i - 1] + std::hypot(clean[i].x - clean[i - 1].x, clean[i].y - clean[i - 1].y);
  }
  const float total_len = s_raw.back();
  if (total_len < 1e-4f) {
    path_pts_ = {clean.front()};
    arc_s_ = {0.0f};
    return;
  }

  const size_t n_samples = std::max<size_t>(2, static_cast<size_t>(std::ceil(total_len / step)) + 1);
  path_pts_.resize(n_samples);
  arc_s_.resize(n_samples);

  size_t seg = 0;
  for (size_t k = 0; k < n_samples; ++k) {
    const float sq = (k + 1 == n_samples) ? total_len : (total_len * static_cast<float>(k) / static_cast<float>(n_samples - 1));
    while (seg + 1 < s_raw.size() - 1 && s_raw[seg + 1] < sq) {
      ++seg;
    }
    const float denom = s_raw[seg + 1] - s_raw[seg];
    const float t = (denom > 1e-6f) ? clampf((sq - s_raw[seg]) / denom, 0.0f, 1.0f) : 0.0f;
    path_pts_[k] = Vec2{
      clean[seg].x + t * (clean[seg + 1].x - clean[seg].x),
      clean[seg].y + t * (clean[seg + 1].y - clean[seg].y)};
    arc_s_[k] = sq;
  }

  // Lightly smooth interior waypoints (2 passes of [0.1,0.2,0.4,0.2,0.1]) to remove
  // 5cm Theta* grid stair-stepping & 8Hz replanning heading jumps while keeping endpoints exact.
  if (n_samples >= 7) {
    std::vector<Vec2> tmp = path_pts_;
    for (int pass = 0; pass < 2; ++pass) {
      for (size_t k = 2; k + 2 < n_samples; ++k) {
        tmp[k].x = 0.1f * path_pts_[k - 2].x + 0.2f * path_pts_[k - 1].x + 0.4f * path_pts_[k].x +
          0.2f * path_pts_[k + 1].x + 0.1f * path_pts_[k + 2].x;
        tmp[k].y = 0.1f * path_pts_[k - 2].y + 0.2f * path_pts_[k - 1].y + 0.4f * path_pts_[k].y +
          0.2f * path_pts_[k + 1].y + 0.1f * path_pts_[k + 2].y;
      }
      path_pts_.swap(tmp);
    }
    arc_s_[0] = 0.0f;
    for (size_t k = 1; k < n_samples; ++k) {
      arc_s_[k] = arc_s_[k - 1] + std::hypot(
        path_pts_[k].x - path_pts_[k - 1].x, path_pts_[k].y - path_pts_[k - 1].y);
    }
  }
}

void RlPursuitController::projectOntoPath(
  const Vec2 & pos,
  int hint_idx,
  float & proj_s,
  float & cte,
  int & best_seg,
  Vec2 & proj_pt) const
{
  const int n = static_cast<int>(path_pts_.size());
  if (n <= 1) {
    proj_s = 0.0f;
    best_seg = 0;
    proj_pt = (n == 1) ? path_pts_[0] : pos;
    cte = std::hypot(pos.x - proj_pt.x, pos.y - proj_pt.y);
    return;
  }

  int i0 = 0;
  int i1 = n - 1;
  if (hint_idx >= 0) {
    i0 = std::max(0, hint_idx - 25);
    i1 = std::min(n - 1, hint_idx + 90);
    if (i1 <= i0) {
      i0 = 0;
      i1 = n - 1;
    }
  }

  float best_d2 = std::numeric_limits<float>::infinity();
  best_seg = i0;
  float best_t = 0.0f;
  proj_pt = path_pts_[i0];

  for (int i = i0; i < i1; ++i) {
    const Vec2 & a = path_pts_[i];
    const Vec2 & b = path_pts_[i + 1];
    const float abx = b.x - a.x;
    const float aby = b.y - a.y;
    const float ab2 = abx * abx + aby * aby;
    const float apx = pos.x - a.x;
    const float apy = pos.y - a.y;
    const float t = (ab2 > 1e-10f) ? clampf((apx * abx + apy * aby) / ab2, 0.0f, 1.0f) : 0.0f;
    const float px = a.x + t * abx;
    const float py = a.y + t * aby;
    const float dx = pos.x - px;
    const float dy = pos.y - py;
    const float d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best_seg = i;
      best_t = t;
      proj_pt = Vec2{px, py};
    }
  }

  cte = std::sqrt(best_d2);
  proj_s = arc_s_[best_seg] + best_t * (arc_s_[best_seg + 1] - arc_s_[best_seg]);
}

Vec2 RlPursuitController::interpPath(float s_query) const
{
  if (path_pts_.empty()) {
    return Vec2{0.0f, 0.0f};
  }
  if (path_pts_.size() == 1 || s_query <= arc_s_.front()) {
    return path_pts_.front();
  }
  if (s_query >= arc_s_.back()) {
    return path_pts_.back();
  }
  auto it = std::lower_bound(arc_s_.begin(), arc_s_.end(), s_query);
  size_t idx = static_cast<size_t>(std::distance(arc_s_.begin(), it));
  if (idx == 0) {
    return path_pts_.front();
  }
  const size_t i0 = idx - 1;
  const float denom = arc_s_[idx] - arc_s_[i0];
  const float t = (denom > 1e-6f) ? clampf((s_query - arc_s_[i0]) / denom, 0.0f, 1.0f) : 0.0f;
  return Vec2{
    path_pts_[i0].x + t * (path_pts_[idx].x - path_pts_[i0].x),
    path_pts_[i0].y + t * (path_pts_[idx].y - path_pts_[i0].y)};
}

float RlPursuitController::computePathHeading(float s_query, float window) const
{
  const float total_s = arc_s_.back();
  if (total_s < 1e-3f) {
    return 0.0f;
  }
  float s0 = std::max(0.0f, std::min(s_query, std::max(0.0f, total_s - window)));
  float s1 = std::min(total_s, s0 + window);
  if (s1 - s0 < 1e-3f) {
    s0 = std::max(0.0f, total_s - window);
    s1 = total_s;
  }
  const Vec2 p0 = interpPath(s0);
  const Vec2 p1 = interpPath(s1);
  const float dx = p1.x - p0.x;
  const float dy = p1.y - p0.y;
  if (dx * dx + dy * dy < 1e-10f) {
    return 0.0f;
  }
  return std::atan2(dy, dx);
}

bool RlPursuitController::transformPoseToFrame(
  const std::string & target_frame,
  const geometry_msgs::msg::PoseStamped & in_pose,
  geometry_msgs::msg::PoseStamped & out_pose) const
{
  if (in_pose.header.frame_id == target_frame) {
    out_pose = in_pose;
    return true;
  }
  try {
    tf_->transform(in_pose, out_pose, target_frame, tf2::durationFromSec(transform_tolerance_));
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 1000,
      "RlPursuitController TF transform (%s -> %s) failed: %s",
      in_pose.header.frame_id.c_str(), target_frame.c_str(), ex.what());
    return false;
  }
}

void RlPursuitController::recordMotion(const Vec2 & command)
{
  std::rotate(motion_history_.begin(), motion_history_.begin() + 1, motion_history_.end());
  motion_history_.back() = MotionSample{vel_world_filt_, command};
}

void RlPursuitController::appendCostmapFeatures(
  std::vector<float> & obs, const geometry_msgs::msg::PoseStamped & robot_in_plan,
  const Vec2 & position, float progress, float path_heading)
{
  geometry_msgs::msg::PoseStamped robot_in_costmap;
  if (!transformPoseToFrame(costmap_ros_->getGlobalFrameID(), robot_in_plan, robot_in_costmap)) {
    throw nav2_core::PlannerException("RlPursuitController: failed to transform costmap samples");
  }
  const double frame_yaw = tf2::getYaw(robot_in_costmap.pose.orientation) -
    tf2::getYaw(robot_in_plan.pose.orientation);
  const double cos_frame = std::cos(frame_yaw);
  const double sin_frame = std::sin(frame_yaw);
  auto * costmap = costmap_ros_->getCostmap();
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*costmap->getMutex());
  const double resolution = costmap->getResolution();
  const double origin_x = costmap->getOriginX();
  const double origin_y = costmap->getOriginY();
  const int width = static_cast<int>(costmap->getSizeInCellsX());
  const int height = static_cast<int>(costmap->getSizeInCellsY());
  auto append_footprint = [&](const Vec2 & center) {
    const double dx = center.x - position.x;
    const double dy = center.y - position.y;
    const double x = robot_in_costmap.pose.position.x + cos_frame * dx - sin_frame * dy;
    const double y = robot_in_costmap.pose.position.y + sin_frame * dx + cos_frame * dy;
    const int left = static_cast<int>(std::floor((x - kHalfFootprint - origin_x) / resolution));
    const int right = static_cast<int>(std::floor((x + kHalfFootprint - origin_x) / resolution));
    const int bottom = static_cast<int>(std::floor((y - kHalfFootprint - origin_y) / resolution));
    const int top = static_cast<int>(std::floor((y + kHalfFootprint - origin_y) / resolution));
    constexpr int occupied = nav2_costmap_2d::LETHAL_OBSTACLE;
    int total = 0;
    int peak = 0;
    for (int row = bottom; row <= top; ++row) {
      for (int col = left; col <= right; ++col) {
        const int cost = row < 0 || col < 0 || row >= height || col >= width ? occupied :
          std::min(occupied, static_cast<int>(costmap->getCost(col, row)));
        total += cost;
        peak = std::max(peak, cost);
      }
    }
    obs.push_back(static_cast<float>(total) / (occupied * (right - left + 1) * (top - bottom + 1)));
    obs.push_back(static_cast<float>(peak) / occupied);
  };

  // Match env_local_costmap.py: center, then eight path-frame directions at each radius,
  // followed by six path samples. Each square supplies mean and peak cost.
  append_footprint(position);
  constexpr float kEighthTurn = 0.7853981633974483f;
  for (float radius : {0.15f, 0.60f, 1.20f}) {
    for (int direction = 0; direction < 8; ++direction) {
      const auto offset = tangentToWorld(radius, 0.f, path_heading + direction * kEighthTurn);
      append_footprint(Vec2{position.x + offset.x, position.y + offset.y});
    }
  }
  for (float distance : {0.60f, 1.20f, 1.80f, 2.40f, 3.00f, 3.60f}) {
    append_footprint(interpPath(progress + distance));
  }
}

geometry_msgs::msg::TwistStamped RlPursuitController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & /*velocity*/,
  nav2_core::GoalChecker * /*goal_checker*/)
{
  std::lock_guard<std::mutex> lock(mutex_);

  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header = pose.header;
  cmd_vel.header.frame_id = costmap_ros_->getBaseFrameID();

  if (!policy_.loaded || path_pts_.size() < 2) {
    return cmd_vel;
  }

  // 1. Transform robot pose into the global plan's frame (typically "map")
  geometry_msgs::msg::PoseStamped robot_in_map;
  if (!transformPoseToFrame(plan_frame_, pose, robot_in_map)) {
    throw nav2_core::PlannerException("RlPursuitController: failed to transform robot pose into plan frame");
  }

  const Vec2 pos_map{
    static_cast<float>(robot_in_map.pose.position.x),
    static_cast<float>(robot_in_map.pose.position.y)};
  const double robot_yaw = tf2::getYaw(robot_in_map.pose.orientation);
  const rclcpp::Time cur_stamp =
    (pose.header.stamp.sec == 0 && pose.header.stamp.nanosec == 0) ? clock_->now() : rclcpp::Time(pose.header.stamp);

  // 2. Clean world-frame velocity & yaw_rate estimation from TF/pose (immune to /odometry twist spikes!)
  if (has_prev_pose_) {
    const double dt = (cur_stamp - prev_stamp_).seconds();
    if (dt > 0.005 && dt < 0.5) {
      const float raw_vx = clampf((pos_map.x - prev_pos_.x) / static_cast<float>(dt), -4.0f, 4.0f);
      const float raw_vy = clampf((pos_map.y - prev_pos_.y) / static_cast<float>(dt), -4.0f, 4.0f);
      const double raw_wz = clampf(
        wrapAngle(static_cast<float>(robot_yaw - prev_yaw_)) / static_cast<float>(dt), -10.0f, 10.0f);
      const float a = static_cast<float>(vel_filter_alpha_);
      const double aw = std::max(0.05, std::min(1.0, w_filter_alpha_));
      vel_world_filt_.x = a * raw_vx + (1.0f - a) * vel_world_filt_.x;
      vel_world_filt_.y = a * raw_vy + (1.0f - a) * vel_world_filt_.y;
      yaw_rate_filt_ = aw * raw_wz + (1.0 - aw) * yaw_rate_filt_;
      // Body-frame forward speed (signed) for diff mode
      const float cy = static_cast<float>(std::cos(robot_yaw));
      const float sy = static_cast<float>(std::sin(robot_yaw));
      const float raw_vb = cy * raw_vx + sy * raw_vy;
      v_body_filt_ = a * raw_vb + (1.0f - a) * v_body_filt_;
      w_body_filt_ = static_cast<float>(yaw_rate_filt_);
    } else if (dt >= 0.5 || dt < 0.) {
      aligning_goal_yaw_ = false;
      v_body_filt_ = 0.0f;
      w_body_filt_ = 0.0f;
      v_body_prev_ = 0.0f;
      w_body_prev_ = 0.0f;
      diff_cmd_prev1_ = {0.0f, 0.0f};
      diff_cmd_prev2_ = {0.0f, 0.0f};
      vel_world_filt_ = Vec2{0.0f, 0.0f};
      vel_prev_world_ = Vec2{0.0f, 0.0f};
      act_prev1_world_ = Vec2{0.0f, 0.0f};
      act_prev2_world_ = Vec2{0.0f, 0.0f};
      motion_history_.fill(MotionSample{});
      yaw_rate_filt_ = 0.0;
    }
  }
  prev_pos_ = pos_map;
  prev_yaw_ = robot_yaw;
  prev_stamp_ = cur_stamp;
  has_prev_pose_ = true;
  const bool costmap_policy = drive_mode_ == "omni_costmap";
  if (costmap_policy) {
    recordMotion(act_prev1_world_);
  }

  // 3. Project onto path
  float proj_s = 0.0f;
  float cte = 0.0f;
  int best_seg = 0;
  Vec2 proj_pt;
  projectOntoPath(pos_map, hint_idx_, proj_s, cte, best_seg, proj_pt);
  hint_idx_ = best_seg;

  const float total_s = arc_s_.back();
  const float rem_dist = std::max(0.0f, total_s - proj_s);
  const float goal_dist = std::hypot(path_pts_.back().x - pos_map.x, path_pts_.back().y - pos_map.y);
  const float psi = computePathHeading(proj_s, 0.25f);

  // Publish truncated local_plan for RViz2 & fake_vel_transform timestamp synchronization
  if (local_path_pub_ && local_path_pub_->is_activated()) {
    nav_msgs::msg::Path local_plan;
    local_plan.header.stamp = cur_stamp;
    local_plan.header.frame_id = plan_frame_;
    for (float d : kLookaheadDists) {
      const Vec2 pt = interpPath(std::min(proj_s + d, total_s));
      geometry_msgs::msg::PoseStamped ps;
      ps.header = local_plan.header;
      ps.pose.position.x = pt.x;
      ps.pose.position.y = pt.y;
      ps.pose.orientation.w = 1.0;
      local_plan.poses.push_back(ps);
    }
    local_path_pub_->publish(local_plan);
  }

  // Diff mode: in-place final goal heading alignment once inside `goal_align_dist_`
  if (drive_mode_ == "diff" && align_goal_yaw_ && has_goal_yaw_) {
    const float align_enter = static_cast<float>(std::max(goal_stop_dist_, goal_align_dist_));
    if (goal_dist <= align_enter) {
      aligning_goal_yaw_ = true;
    } else if (goal_dist > align_enter + 0.10f) {
      aligning_goal_yaw_ = false;
    }

    if (aligning_goal_yaw_) {
      const float yaw_err = wrapAngle(static_cast<float>(goal_yaw_ - robot_yaw));
      const float tol = static_cast<float>(std::max(0.02, goal_yaw_tolerance_));
      float w_cmd = 0.0f;
      if (std::fabs(yaw_err) > tol) {
        const float w_max = static_cast<float>(std::min(w_model_max_, std::max(0.2, goal_yaw_w_max_)));
        const float w_min = static_cast<float>(std::min(static_cast<double>(w_max), std::max(0.0, goal_yaw_w_min_)));
        float w_raw = clampf(static_cast<float>(goal_yaw_kp_) * yaw_err, -w_max, w_max);
        if (std::fabs(w_raw) < w_min) {
          w_raw = std::copysign(w_min, yaw_err);
        }
        const float ca_w = clampf(static_cast<float>(cmd_smooth_alpha_w_), 0.1f, 1.0f);
        w_cmd = ca_w * w_raw + (1.0f - ca_w) * diff_cmd_prev1_[1];
        const float max_dw = static_cast<float>(std::max(0.5, w_max_accel_)) * 0.05f;
        w_cmd = diff_cmd_prev1_[1] + clampf(w_cmd - diff_cmd_prev1_[1], -max_dw, max_dw);
        w_cmd = clampf(w_cmd, -w_max, w_max);
      }

      v_body_prev_ = v_body_filt_;
      w_body_prev_ = w_body_filt_;
      diff_cmd_prev2_ = diff_cmd_prev1_;
      diff_cmd_prev1_ = {0.0f, w_cmd};

      cmd_vel.twist.linear.x = 0.0;
      cmd_vel.twist.linear.y = 0.0;
      cmd_vel.twist.angular.z = w_cmd;

      RCLCPP_INFO_THROTTLE(
        logger_, *clock_, 400,
        "[RL diff align] goal_dist=%.2fm yaw_err=%+.1fdeg -> wz=%+.2frad/s (tol=%.1fdeg)",
        goal_dist, yaw_err * 57.29578f, w_cmd, tol * 57.29578f);
      return cmd_vel;
    }
  }

  // Deadband stop right on goal
  if (goal_dist <= static_cast<float>(goal_stop_dist_)) {
    vel_prev_world_ = vel_world_filt_;
    act_prev2_world_ = act_prev1_world_;
    act_prev1_world_ = Vec2{0.0f, 0.0f};
    v_body_prev_ = v_body_filt_;
    w_body_prev_ = w_body_filt_;
    diff_cmd_prev2_ = diff_cmd_prev1_;
    diff_cmd_prev1_ = {0.0f, 0.0f};
    return cmd_vel;
  }

  if (drive_mode_ == "diff") {
    return computeDiffCommand(cmd_vel, pos_map, robot_yaw, proj_s, total_s, rem_dist, psi, proj_pt);
  }

  // 4. Build the common path features, then append the selected model's inputs.
  std::vector<float> obs;
  obs.reserve(costmap_policy ? kObsDimCostmap : kObsDim);

  std::array<float, 12> dy_look{};
  for (size_t k = 0; k < kLookaheadDists.size(); ++k) {
    const Vec2 pt = interpPath(std::min(proj_s + kLookaheadDists[k], total_s));
    float dxt = 0.0f, dyt = 0.0f;
    worldToTangent(pt.x - pos_map.x, pt.y - pos_map.y, psi, dxt, dyt);
    dy_look[k] = dyt;
    obs.push_back(clampf(dxt / kLookaheadScale, -2.0f, 2.0f));
    obs.push_back(clampf(dyt / kLookaheadScale, -2.0f, 2.0f));
  }

  // High-sensitivity signed CTE (2cm -> 0.10)
  float dummy_dx = 0.0f, dy_proj_t = 0.0f;
  worldToTangent(proj_pt.x - pos_map.x, proj_pt.y - pos_map.y, psi, dummy_dx, dy_proj_t);
  obs.push_back(clampf(dy_proj_t / 0.20f, -2.5f, 2.5f));

  // Near-field lateral offsets
  for (size_t idx : kNearDyIndices) {
    obs.push_back(clampf(dy_look[idx] / 0.40f, -2.5f, 2.5f));
  }

  // Upcoming corner heading changes
  constexpr float kPi = 3.14159265358979323846f;
  for (float d : kCornerDists) {
    const float psi_ahead = computePathHeading(std::min(proj_s + d, total_s), 0.25f);
    obs.push_back(wrapAngle(psi_ahead - psi) / kPi);
  }

  // Signed goal relative vector
  float gxt = 0.0f, gyt = 0.0f;
  worldToTangent(path_pts_.back().x - pos_map.x, path_pts_.back().y - pos_map.y, psi, gxt, gyt);
  obs.push_back(clampf(gxt / 1.8f, -2.0f, 2.0f));
  obs.push_back(clampf(gyt / 0.5f, -2.0f, 2.0f));

  // Velocity & action history in path-tangent frame
  const float vmax_f = static_cast<float>(v_model_max_);
  auto pushTanVec = [&](const Vec2 & v) {
    float ux = 0.0f, uy = 0.0f;
    worldToTangent(v.x, v.y, psi, ux, uy);
    obs.push_back(clampf(ux / vmax_f, -1.5f, 1.5f));
    obs.push_back(clampf(uy / vmax_f, -1.5f, 1.5f));
  };
  pushTanVec(vel_world_filt_);
  pushTanVec(vel_prev_world_);
  pushTanVec(act_prev1_world_);
  pushTanVec(act_prev2_world_);

  // Remaining path distance
  obs.push_back(std::min(rem_dist / 3.5f, 1.0f));

  // Tunnel red/green light + active v_cap speed limit inputs (matches v4 native v_cap cruising!)
  const float eff_cap = static_cast<float>(std::min({v_model_max_, v_cap_, speed_limit_cap_}));
  float v_lim_now = eff_cap;
  float v_lim_ahead = eff_cap;
  float d_lim = kLimitDistScale;
  if (has_tunnel_limit_ && (clock_->now() - last_tunnel_limit_time_).seconds() < 0.5) {
    v_lim_now = std::min(v_limit_now_, eff_cap);
    v_lim_ahead = std::min(v_limit_ahead_, eff_cap);
    d_lim = dist_to_limit_;
  }
  if (costmap_policy) {
    obs.push_back(eff_cap / vmax_f);
    for (const auto & sample : motion_history_) {
      for (const auto & value : {sample.velocity, sample.command}) {
        float x, y;
        worldToTangent(value.x, value.y, psi, x, y);
        obs.push_back(clampf(x / vmax_f, -3.f, 3.f));
        obs.push_back(clampf(y / vmax_f, -3.f, 3.f));
      }
    }
    appendCostmapFeatures(obs, robot_in_map, pos_map, proj_s, psi);
  } else {
    obs.push_back(clampf(v_lim_now / vmax_f, 0.0f, 1.0f));
    obs.push_back(clampf(v_lim_ahead / vmax_f, 0.0f, 1.0f));
    obs.push_back(clampf(d_lim / kLimitDistScale, -0.5f, 1.0f));
  }

  // 5. MLP inference -> world velocity (m/s)
  const auto act = policy_.predict(obs);
  float ux = clampf(act[0], -1.0f, 1.0f) * vmax_f;
  float uy = clampf(act[1], -1.0f, 1.0f) * vmax_f * static_cast<float>(lateral_gain_);
  const float spd_raw = std::hypot(ux, uy);
  if (spd_raw > vmax_f) {
    const float scale = vmax_f / spd_raw;
    ux *= scale;
    uy *= scale;
  }

  // Apply real-robot safety speed cap `eff_cap`
  const float spd_cur = std::hypot(ux, uy);
  if (spd_cur > eff_cap && spd_cur > 1e-6f) {
    const float scale = eff_cap / spd_cur;
    ux *= scale;
    uy *= scale;
  }

  const Vec2 cmd_raw = tangentToWorld(ux, uy, psi);
  const float ca = static_cast<float>(clampf(static_cast<float>(cmd_smooth_alpha_), 0.1f, 1.0f));
  Vec2 cmd_world{
    ca * cmd_raw.x + (1.0f - ca) * act_prev1_world_.x,
    ca * cmd_raw.y + (1.0f - ca) * act_prev1_world_.y};
  if (costmap_policy) {
    // Training limits the magnitude of each 50 ms command change to 0.20 m/s.
    const Vec2 change{cmd_world.x - act_prev1_world_.x, cmd_world.y - act_prev1_world_.y};
    const float change_norm = std::hypot(change.x, change.y);
    const float rate_scale = change_norm > 0.20f ? 0.20f / change_norm : 1.f;
    cmd_world = Vec2{act_prev1_world_.x + rate_scale * change.x,
      act_prev1_world_.y + rate_scale * change.y};
    const float speed = std::hypot(cmd_world.x, cmd_world.y);
    if (speed > v_lim_now) {
      cmd_world = Vec2{cmd_world.x * (v_lim_now / speed), cmd_world.y * (v_lim_now / speed)};
    }
  }

  vel_prev_world_ = vel_world_filt_;
  act_prev2_world_ = act_prev1_world_;
  act_prev1_world_ = cmd_world;

  // 6. Rotate world velocity into robot_base_frame (with phase-lead compensation for spinning yaw)
  const double yaw_comp = robot_yaw + yaw_rate_filt_ * yaw_lead_time_;
  const double c = std::cos(yaw_comp);
  const double s = std::sin(yaw_comp);
  cmd_vel.twist.linear.x = cmd_world.x * c + cmd_world.y * s;
  cmd_vel.twist.linear.y = -cmd_world.x * s + cmd_world.y * c;
  cmd_vel.twist.angular.z = 0.0;

  RCLCPP_INFO_THROTTLE(
    logger_, *clock_, 500,
    "[RL] cte=%.1fcm rem=%.2fm v_w=(%+.2f,%+.2f) cmd_base=(%+.2f,%+.2f) wz=%+.1frad/s cap=%.2f",
    cte * 100.0f, goal_dist, vel_world_filt_.x, vel_world_filt_.y,
    cmd_vel.twist.linear.x, cmd_vel.twist.linear.y, yaw_rate_filt_, eff_cap);

  return cmd_vel;
}

geometry_msgs::msg::TwistStamped RlPursuitController::computeDiffCommand(
  geometry_msgs::msg::TwistStamped cmd_vel, const Vec2 & pos_map, double robot_yaw,
  float proj_s, float total_s, float rem_dist, float psi, const Vec2 & proj_pt)
{
  // Observation layout must match obs_utils_diff.build_observation_diff (45 dims).
  const float yaw = static_cast<float>(robot_yaw);
  const float cy = std::cos(yaw);
  const float sy = std::sin(yaw);
  auto worldToBody = [&](float dx, float dy, float & bx, float & by) {
    bx = cy * dx + sy * dy;
    by = -sy * dx + cy * dy;
  };
  const float vmax = static_cast<float>(v_model_max_);
  const float wmax = static_cast<float>(w_model_max_);

  std::vector<float> obs;
  obs.reserve(kObsDimDiff);
  for (float d : kLookaheadDists) {
    const Vec2 pt = interpPath(std::min(proj_s + d, total_s));
    float bx = 0.0f, by = 0.0f;
    worldToBody(pt.x - pos_map.x, pt.y - pos_map.y, bx, by);
    obs.push_back(clampf(bx / kLookaheadScale, -2.0f, 2.0f));
    obs.push_back(clampf(by / kLookaheadScale, -2.0f, 2.0f));
  }

  float dummy = 0.0f, dy_proj_t = 0.0f;
  worldToTangent(proj_pt.x - pos_map.x, proj_pt.y - pos_map.y, psi, dummy, dy_proj_t);
  obs.push_back(clampf(dy_proj_t / 0.20f, -2.5f, 2.5f));

  const float e_head = wrapAngle(psi - yaw);
  obs.push_back(std::sin(e_head));
  obs.push_back(std::cos(e_head));

  constexpr float kPi = 3.14159265358979323846f;
  for (float d : kCornerDists) {
    const float psi_ahead = computePathHeading(std::min(proj_s + d, total_s), 0.25f);
    obs.push_back(wrapAngle(psi_ahead - psi) / kPi);
  }

  float gx = 0.0f, gy = 0.0f;
  worldToBody(path_pts_.back().x - pos_map.x, path_pts_.back().y - pos_map.y, gx, gy);
  obs.push_back(clampf(gx / 1.8f, -2.0f, 2.0f));
  obs.push_back(clampf(gy / 0.5f, -2.0f, 2.0f));

  obs.push_back(clampf(v_body_filt_ / vmax, -1.5f, 1.5f));
  obs.push_back(clampf(w_body_filt_ / wmax, -1.5f, 1.5f));
  obs.push_back(clampf(v_body_prev_ / vmax, -1.5f, 1.5f));
  obs.push_back(clampf(w_body_prev_ / wmax, -1.5f, 1.5f));
  obs.push_back(clampf(diff_cmd_prev1_[0] / vmax, -1.5f, 1.5f));
  obs.push_back(clampf(diff_cmd_prev1_[1] / wmax, -1.5f, 1.5f));
  obs.push_back(clampf(diff_cmd_prev2_[0] / vmax, -1.5f, 1.5f));
  obs.push_back(clampf(diff_cmd_prev2_[1] / wmax, -1.5f, 1.5f));

  obs.push_back(std::min(rem_dist / 3.5f, 1.0f));

  const float eff_cap = static_cast<float>(std::min({v_model_max_, v_cap_, speed_limit_cap_}));
  float v_lim_now = eff_cap;
  float v_lim_ahead = eff_cap;
  float d_lim = kLimitDistScale;
  if (has_tunnel_limit_ && (clock_->now() - last_tunnel_limit_time_).seconds() < 0.5) {
    v_lim_now = std::min(v_limit_now_, eff_cap);
    v_lim_ahead = std::min(v_limit_ahead_, eff_cap);
    d_lim = dist_to_limit_;
  }
  obs.push_back(clampf(v_lim_now / vmax, 0.0f, 1.0f));
  obs.push_back(clampf(v_lim_ahead / vmax, 0.0f, 1.0f));
  obs.push_back(clampf(d_lim / kLimitDistScale, -0.5f, 1.0f));

  const auto act = policy_.predict(obs);
  const float v_raw = clampf(clampf(act[0], -1.0f, 1.0f) * vmax, -eff_cap, eff_cap);

  // Real-robot anti-jitter guard for steering (wz):
  // 1) online-tunable angular_gain_, 2) continuous soft deadband, 3) independent EMA,
  // 4) per-step slew-rate limit, 5) near-goal angular taper to stop parking wiggle.
  float w_raw = clampf(act[1], -1.0f, 1.0f) * wmax * static_cast<float>(angular_gain_);
  const float w_db = static_cast<float>(std::max(0.0, w_deadband_));
  if (w_db > 0.0f) {
    if (std::fabs(w_raw) <= w_db) {
      w_raw = 0.0f;
    } else {
      w_raw = std::copysign(std::fabs(w_raw) - w_db, w_raw);
    }
  }
  const float goal_dist = std::hypot(path_pts_.back().x - pos_map.x, path_pts_.back().y - pos_map.y);
  if (goal_dist < 0.22f) {
    w_raw *= clampf(goal_dist / 0.22f, 0.25f, 1.0f);
  }
  w_raw = clampf(w_raw, -wmax, wmax);

  const float ca_v = clampf(static_cast<float>(cmd_smooth_alpha_), 0.1f, 1.0f);
  const float ca_w = clampf(static_cast<float>(cmd_smooth_alpha_w_), 0.1f, 1.0f);
  const float v_cmd = ca_v * v_raw + (1.0f - ca_v) * diff_cmd_prev1_[0];
  float w_cmd = ca_w * w_raw + (1.0f - ca_w) * diff_cmd_prev1_[1];
  const float max_dw = static_cast<float>(std::max(0.5, w_max_accel_)) * 0.05f;
  w_cmd = diff_cmd_prev1_[1] + clampf(w_cmd - diff_cmd_prev1_[1], -max_dw, max_dw);
  w_cmd = clampf(w_cmd, -wmax, wmax);

  v_body_prev_ = v_body_filt_;
  w_body_prev_ = w_body_filt_;
  diff_cmd_prev2_ = diff_cmd_prev1_;
  diff_cmd_prev1_ = {v_cmd, w_cmd};

  cmd_vel.twist.linear.x = v_cmd;
  cmd_vel.twist.linear.y = 0.0;
  cmd_vel.twist.angular.z = w_cmd;

  RCLCPP_INFO_THROTTLE(
    logger_, *clock_, 500,
    "[RL diff] cte=%.1fcm head_err=%.1fdeg rem=%.2fm v=%.2f w=%.2f -> cmd v=%+.2f w=%+.2f cap=%.2f",
    std::fabs(dy_proj_t) * 100.0f, e_head * 180.0f / kPi, rem_dist, v_body_filt_, w_body_filt_,
    v_cmd, w_cmd, eff_cap);
  return cmd_vel;
}

rcl_interfaces::msg::SetParametersResult RlPursuitController::dynamicParametersCallback(
  std::vector<rclcpp::Parameter> parameters)
{
  std::lock_guard<std::mutex> lock(mutex_);
  rcl_interfaces::msg::SetParametersResult result;
  for (const auto & p : parameters) {
    if (p.get_type() == rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE) {
      if (p.get_name() == plugin_name_ + ".v_cap") {
        v_cap_ = std::max(0.1, p.as_double());
        RCLCPP_INFO(logger_, "RlPursuitController: updated v_cap = %.2f m/s", v_cap_);
      } else if (p.get_name() == plugin_name_ + ".yaw_lead_time") {
        yaw_lead_time_ = p.as_double();
      } else if (p.get_name() == plugin_name_ + ".goal_stop_dist") {
        goal_stop_dist_ = std::max(0.02, p.as_double());
      } else if (p.get_name() == plugin_name_ + ".vel_filter_alpha") {
        vel_filter_alpha_ = std::max(0.1, std::min(1.0, p.as_double()));
      } else if (p.get_name() == plugin_name_ + ".w_filter_alpha") {
        w_filter_alpha_ = std::max(0.1, std::min(1.0, p.as_double()));
      } else if (p.get_name() == plugin_name_ + ".cmd_smooth_alpha") {
        cmd_smooth_alpha_ = std::max(0.1, std::min(1.0, p.as_double()));
        RCLCPP_INFO(logger_, "RlPursuitController: updated cmd_smooth_alpha = %.2f", cmd_smooth_alpha_);
      } else if (p.get_name() == plugin_name_ + ".cmd_smooth_alpha_w") {
        cmd_smooth_alpha_w_ = std::max(0.1, std::min(1.0, p.as_double()));
        RCLCPP_INFO(logger_, "RlPursuitController: updated cmd_smooth_alpha_w = %.2f", cmd_smooth_alpha_w_);
      } else if (p.get_name() == plugin_name_ + ".lateral_gain") {
        lateral_gain_ = std::max(0.1, std::min(2.0, p.as_double()));
        RCLCPP_INFO(logger_, "RlPursuitController: updated lateral_gain = %.2f", lateral_gain_);
      } else if (p.get_name() == plugin_name_ + ".angular_gain") {
        angular_gain_ = std::max(0.2, std::min(1.5, p.as_double()));
        RCLCPP_INFO(logger_, "RlPursuitController: updated angular_gain = %.2f", angular_gain_);
      } else if (p.get_name() == plugin_name_ + ".w_deadband") {
        w_deadband_ = std::max(0.0, std::min(0.4, p.as_double()));
        RCLCPP_INFO(logger_, "RlPursuitController: updated w_deadband = %.3f rad/s", w_deadband_);
      } else if (p.get_name() == plugin_name_ + ".w_max_accel") {
        w_max_accel_ = std::max(0.5, std::min(10.0, p.as_double()));
        RCLCPP_INFO(logger_, "RlPursuitController: updated w_max_accel = %.2f rad/s^2", w_max_accel_);
      } else if (p.get_name() == plugin_name_ + ".plan_update_threshold") {
        plan_update_threshold_ = std::max(0.0, std::min(0.5, p.as_double()));
        RCLCPP_INFO(logger_, "RlPursuitController: updated plan_update_threshold = %.2f m", plan_update_threshold_);
      } else if (p.get_name() == plugin_name_ + ".goal_yaw_tolerance") {
        goal_yaw_tolerance_ = std::max(0.02, std::min(3.14, p.as_double()));
        RCLCPP_INFO(logger_, "RlPursuitController: updated goal_yaw_tolerance = %.2f rad", goal_yaw_tolerance_);
      } else if (p.get_name() == plugin_name_ + ".goal_yaw_kp") {
        goal_yaw_kp_ = std::max(0.2, std::min(6.0, p.as_double()));
      } else if (p.get_name() == plugin_name_ + ".goal_yaw_w_max") {
        goal_yaw_w_max_ = std::max(0.2, std::min(3.0, p.as_double()));
      } else if (p.get_name() == plugin_name_ + ".goal_yaw_w_min") {
        goal_yaw_w_min_ = std::max(0.0, std::min(1.0, p.as_double()));
      }
    } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      if (p.get_name() == plugin_name_ + ".align_goal_yaw") {
        align_goal_yaw_ = p.as_bool();
        RCLCPP_INFO(logger_, "RlPursuitController: updated align_goal_yaw = %s", align_goal_yaw_ ? "true" : "false");
      }
    }
  }
  result.successful = true;
  return result;
}

}  // namespace pb_rl_pursuit_controller

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  pb_rl_pursuit_controller::RlPursuitController, nav2_core::Controller)
