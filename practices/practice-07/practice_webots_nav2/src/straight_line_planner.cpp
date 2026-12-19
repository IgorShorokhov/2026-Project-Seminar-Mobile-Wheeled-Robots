#include "practice_webots_nav2/straight_line_planner.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "nav2_core/planner_exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace practice_webots_nav2
{

void StraightLinePlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> /*tf*/,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("StraightLinePlanner: unable to lock the parent node");
  }

  clock_ = node->get_clock();
  logger_ = node->get_logger();
  name_ = std::move(name);
  global_frame_ = costmap_ros->getGlobalFrameID();

  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".interpolation_resolution", rclcpp::ParameterValue(0.05));
  node->get_parameter(name_ + ".interpolation_resolution", interpolation_resolution_);

  if (interpolation_resolution_ <= 0.0) {
    throw std::invalid_argument("StraightLinePlanner: interpolation_resolution must be positive");
  }

  RCLCPP_INFO(
    logger_, "Configured %s: frame '%s', interpolation_resolution %.3f m",
    name_.c_str(), global_frame_.c_str(), interpolation_resolution_);
}

void StraightLinePlanner::cleanup()
{
  RCLCPP_INFO(logger_, "Cleaning up %s", name_.c_str());
}

void StraightLinePlanner::activate()
{
  RCLCPP_INFO(logger_, "Activating %s", name_.c_str());
}

void StraightLinePlanner::deactivate()
{
  RCLCPP_INFO(logger_, "Deactivating %s", name_.c_str());
}

nav_msgs::msg::Path StraightLinePlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  if (start.header.frame_id != global_frame_ || goal.header.frame_id != global_frame_) {
    throw nav2_core::PlannerTFError(
            "StraightLinePlanner: start and goal must be in frame '" + global_frame_ + "'");
  }

  if (cancel_checker && cancel_checker()) {
    throw nav2_core::PlannerCancelled("StraightLinePlanner: planning was cancelled");
  }

  nav_msgs::msg::Path path;
  path.header.stamp = clock_->now();
  path.header.frame_id = global_frame_;

  const double dx = goal.pose.position.x - start.pose.position.x;
  const double dy = goal.pose.position.y - start.pose.position.y;
  const double distance = std::hypot(dx, dy);

  geometry_msgs::msg::PoseStamped pose;
  pose.header = path.header;

  if (distance < 1e-6) {
    pose.pose = goal.pose;
    path.poses.push_back(pose);
    return path;
  }

  const int steps = std::max(1, static_cast<int>(std::ceil(distance / interpolation_resolution_)));
  const double yaw = std::atan2(dy, dx);

  path.poses.reserve(static_cast<size_t>(steps) + 1);
  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(steps);
    pose.pose.position.x = start.pose.position.x + t * dx;
    pose.pose.position.y = start.pose.position.y + t * dy;
    pose.pose.position.z = 0.0;

    if (i == steps) {
      pose.pose.orientation = goal.pose.orientation;
    } else {
      pose.pose.orientation.x = 0.0;
      pose.pose.orientation.y = 0.0;
      pose.pose.orientation.z = std::sin(yaw / 2.0);
      pose.pose.orientation.w = std::cos(yaw / 2.0);
    }
    path.poses.push_back(pose);
  }

  return path;
}

}  // namespace practice_webots_nav2

PLUGINLIB_EXPORT_CLASS(practice_webots_nav2::StraightLinePlanner, nav2_core::GlobalPlanner)
