#include "robotbase_costmap_plugins/acknowledged_static_layer.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace robotbase_costmap_plugins
{
void AcknowledgedStaticLayer::onInitialize()
{
  StaticLayer::onInitialize();
  auto node = node_.lock();
  ack_pub_ = node->create_publisher<std_msgs::msg::Header>("static_map_applied", 10);
  ack_pub_->on_activate();
  auto qos = rclcpp::QoS(1).reliable();
  if (map_subscribe_transient_local_) {qos.transient_local();}
  // Replace the base subscription so the header and incoming map have one ordering.
  map_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(map_topic_, qos,
    [this](nav_msgs::msg::OccupancyGrid::SharedPtr grid) {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*getMutex());
      incomingMap(grid);
      if (map_buffer_ == grid || (map_received_ && received_header_.frame_id.empty())) {
        received_header_ = grid->header;
      }
    });
}

void AcknowledgedStaticLayer::updateBounds(
  double x, double y, double yaw, double * min_x, double * min_y,
  double * max_x, double * max_y)
{
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*getMutex());
  StaticLayer::updateBounds(x, y, yaw, min_x, min_y, max_x, max_y);
  if (map_received_in_update_bounds_ && !map_buffer_) {applied_header_ = received_header_;}
}

void AcknowledgedStaticLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j)
{
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*getMutex());
  current_ = false;
  StaticLayer::updateCosts(master, min_i, min_j, max_i, max_j);
  if (current_ && enabled_ && map_received_in_update_bounds_ &&
    !applied_header_.frame_id.empty() && map_frame_ == global_frame_)
  {
    ack_pub_->publish(applied_header_);
  }
}
}  // namespace robotbase_costmap_plugins

PLUGINLIB_EXPORT_CLASS(robotbase_costmap_plugins::AcknowledgedStaticLayer, nav2_costmap_2d::Layer)
