#ifndef ROBOTBASE_COSTMAP_PLUGINS__ACKNOWLEDGED_STATIC_LAYER_HPP_
#define ROBOTBASE_COSTMAP_PLUGINS__ACKNOWLEDGED_STATIC_LAYER_HPP_

#include "nav2_costmap_2d/static_layer.hpp"
#include "std_msgs/msg/header.hpp"

namespace robotbase_costmap_plugins
{
// Acknowledges the map incarnation after StaticLayer has copied it into the master.
// Costmap dimensions/publication alone cannot identify a map in a rolling window.
class AcknowledgedStaticLayer : public nav2_costmap_2d::StaticLayer
{
public:
  void onInitialize() override;
  void updateBounds(double x, double y, double yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override;
  void updateCosts(nav2_costmap_2d::Costmap2D & master, int min_i, int min_j,
    int max_i, int max_j) override;

private:
  std_msgs::msg::Header received_header_, applied_header_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Header>::SharedPtr ack_pub_;
};
}  // namespace robotbase_costmap_plugins
#endif
