#include "red.h"

void RefereeSystemNode::loadPointParameter(// 加载点参数
  const std::string & name,
  geometry_msgs::msg::Point & point)
{
  get_parameter(name + ".x", point.x);
  get_parameter(name + ".y", point.y);
}

// ============================================================
// 回调函数
// ============================================================

void RefereeSystemNode::cmdVelCallback(// 命令速度回调
  const geometry_msgs::msg::Twist::SharedPtr msg)
{
  current_twist_ = *msg;
  // 收到新速度立刻下发串口，消除 50ms 定时器排队延迟
  sendCurrentTwist();
}

void RefereeSystemNode::gimbleYawCallback(// 云台角度回调
  const std_msgs::msg::Float64::SharedPtr msg)
{
  gimble_yaw_ = msg->data;
}
