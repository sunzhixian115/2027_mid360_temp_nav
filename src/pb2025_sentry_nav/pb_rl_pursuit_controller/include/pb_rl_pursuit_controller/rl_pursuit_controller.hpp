#ifndef PB_RL_PURSUIT_CONTROLLER__RL_PURSUIT_CONTROLLER_HPP_
#define PB_RL_PURSUIT_CONTROLLER__RL_PURSUIT_CONTROLLER_HPP_

#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/vector3.hpp"
#include "nav2_core/controller.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pb_rl_pursuit_controller
{

struct MlpPolicy
{
  uint32_t in_dim{0};
  uint32_t h1{0};
  uint32_t h2{0};
  uint32_t out_dim{0};
  std::vector<float> w0, b0;
  std::vector<float> w1, b1;
  std::vector<float> w2, b2;
  bool loaded{false};

  bool loadBinary(const std::string & path, uint32_t expected_in_dim);
  std::array<float, 2> predict(const std::vector<float> & obs) const;
};

struct Vec2
{
  float x{0.0f};
  float y{0.0f};
};

class RlPursuitController : public nav2_core::Controller
{
public:
  RlPursuitController() = default;
  ~RlPursuitController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setPlan(const nav_msgs::msg::Path & path) override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  void speedLimitCallback(const geometry_msgs::msg::Vector3::SharedPtr msg);

  rcl_interfaces::msg::SetParametersResult dynamicParametersCallback(
    std::vector<rclcpp::Parameter> parameters);

  bool transformPoseToFrame(
    const std::string & target_frame,
    const geometry_msgs::msg::PoseStamped & in_pose,
    geometry_msgs::msg::PoseStamped & out_pose) const;

  void resamplePath(const std::vector<Vec2> & raw_pts, float step = 0.05f);

  void projectOntoPath(
    const Vec2 & pos,
    int hint_idx,
    float & proj_s,
    float & cte,
    int & best_seg,
    Vec2 & proj_pt) const;

  float computePathHeading(float s_query, float window = 0.25f) const;
  Vec2 interpPath(float s_query) const;
  void recordMotion(const Vec2 & command);
  void appendCostmapFeatures(
    std::vector<float> & obs, const geometry_msgs::msg::PoseStamped & robot_in_plan,
    const Vec2 & position, float progress, float path_heading);

  // Differential-drive mode (drive_mode: "diff"): body-frame (vx, wz), vy = 0
  geometry_msgs::msg::TwistStamped computeDiffCommand(
    geometry_msgs::msg::TwistStamped cmd_vel, const Vec2 & pos_map, double robot_yaw,
    float proj_s, float total_s, float rem_dist, float psi, const Vec2 & proj_pt);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_{rclcpp::get_logger("RlPursuitController")};
  rclcpp::Clock::SharedPtr clock_;
  std::string plugin_name_;

  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr local_path_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr tunnel_limit_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr dyn_params_handler_;

  std::mutex mutex_;
  MlpPolicy policy_;

  // Parameters
  std::string weights_path_;
  double v_model_max_{2.5};      // Must match training V_MAX (2.5 m/s)
  double v_cap_{1.0};            // Real-robot safety speed cap (ramp 1.0 -> 2.5 via param!)
  double speed_limit_cap_{2.5};  // Dynamic Nav2 speed limit
  double yaw_lead_time_{0.08};   // Phase-lead compensation (s) for spinning base_footprint
  double goal_stop_dist_{0.08};  // Deadband stop radius right on goal (m)
  double transform_tolerance_{0.2};
  double vel_filter_alpha_{0.65};
  double w_filter_alpha_{0.40};        // Cleaner LPF for TF-differentiated yaw rate
  double cmd_smooth_alpha_{0.50};      // Linear command EMA (0.50 matches training)
  double cmd_smooth_alpha_w_{0.35};    // Diff-mode angular command EMA (anti-jitter)
  double lateral_gain_{1.0};           // Omni-mode scale factor on path-lateral command
  double angular_gain_{0.90};          // Diff-mode steering gain (0.3~1.5, online tunable)
  double w_deadband_{0.08};            // Diff-mode soft steering deadband (rad/s)
  double w_max_accel_{3.0};            // Diff-mode steering slew-rate limit (rad/s^2)
  double plan_update_threshold_{0.10}; // Ignore 8Hz replan grid jitter below this deviation (m)
  bool align_goal_yaw_{true};          // Diff mode: pivot in-place at goal to match target heading
  double goal_align_dist_{0.15};       // Distance (m) to enter in-place goal heading alignment
  double goal_yaw_tolerance_{0.20};    // Controller stop tolerance (rad, ~11.5 deg < 15 deg checker)
  double goal_yaw_kp_{2.2};            // P gain for in-place goal heading alignment
  double goal_yaw_w_max_{1.5};         // Max angular speed during goal alignment (rad/s)
  double goal_yaw_w_min_{0.25};        // Min angular speed to overcome chassis static friction (rad/s)
  std::string drive_mode_{"omni"};     // "omni" (vx, vy in world) or "diff" (vx, wz in body)
  double w_model_max_{3.0};            // diff mode: must match training W_MAX

  // Differential-drive state (body frame)
  float v_body_filt_{0.0f};
  float w_body_filt_{0.0f};
  float v_body_prev_{0.0f};
  float w_body_prev_{0.0f};
  std::array<float, 2> diff_cmd_prev1_{0.0f, 0.0f};
  std::array<float, 2> diff_cmd_prev2_{0.0f, 0.0f};
  double goal_yaw_{0.0};
  bool has_goal_yaw_{false};
  bool aligning_goal_yaw_{false};

  // Cached plan in global_plan_.header.frame_id (typically "map")
  std::string plan_frame_{"map"};
  std::vector<Vec2> path_pts_;
  std::vector<float> arc_s_;
  int hint_idx_{-1};

  // Velocity estimation & action history in `plan_frame_`
  bool has_prev_pose_{false};
  Vec2 prev_pos_{0.0f, 0.0f};
  double prev_yaw_{0.0};
  rclcpp::Time prev_stamp_{0, 0, RCL_ROS_TIME};
  Vec2 vel_world_filt_{0.0f, 0.0f};
  Vec2 vel_prev_world_{0.0f, 0.0f};
  Vec2 act_prev1_world_{0.0f, 0.0f};
  Vec2 act_prev2_world_{0.0f, 0.0f};
  struct MotionSample {Vec2 velocity; Vec2 command;};
  std::array<MotionSample, 10> motion_history_{};
  double yaw_rate_filt_{0.0};

  // Optional tunnel red/green light inputs from external gatekeeper node
  bool has_tunnel_limit_{false};
  rclcpp::Time last_tunnel_limit_time_{0, 0, RCL_ROS_TIME};
  float v_limit_now_{2.5f};
  float v_limit_ahead_{2.5f};
  float dist_to_limit_{3.5f};
};

}  // namespace pb_rl_pursuit_controller

#endif  // PB_RL_PURSUIT_CONTROLLER__RL_PURSUIT_CONTROLLER_HPP_
