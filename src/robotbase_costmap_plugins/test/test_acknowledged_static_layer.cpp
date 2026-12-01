#include <gtest/gtest.h>
#include <thread>
#include "robotbase_costmap_plugins/acknowledged_static_layer.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

TEST(AcknowledgedStaticLayer, OnlyAcknowledgesAfterMasterUpdateAndTracksMapReplacement)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<nav2_util::LifecycleNode>("static_layer_test", "/global_costmap");
  node->declare_parameter("track_unknown_space", true);
  node->declare_parameter("transform_tolerance", .1);
  node->declare_parameter("map_topic", "/test_handoff_map");
  node->declare_parameter("use_maximum", false);
  node->declare_parameter("lethal_cost_threshold", 100);
  node->declare_parameter("unknown_cost_value", 255);
  node->declare_parameter("trinary_costmap", true);
  auto tf = std::make_unique<tf2_ros::Buffer>(node->get_clock());
  tf->setUsingDedicatedThread(true);
  nav2_costmap_2d::LayeredCostmap map("map", true, true);
  map.resizeMap(10, 10, 1., 0., 0.);
  auto layer = std::make_shared<robotbase_costmap_plugins::AcknowledgedStaticLayer>();
  map.addPlugin(layer);
  layer->initialize(&map, "static_layer", tf.get(), node,
    node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
  std::vector<int> acknowledged;
  auto sub = node->create_subscription<std_msgs::msg::Header>("static_map_applied", 10,
    [&acknowledged](std_msgs::msg::Header::SharedPtr header) {
      acknowledged.push_back(header->stamp.sec);
    });
  auto pub = node->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "/test_handoff_map", rclcpp::QoS(1).transient_local().reliable());
  pub->on_activate();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  auto spin = [&exec]() {exec.spin_some(std::chrono::milliseconds(100));};
  nav_msgs::msg::OccupancyGrid grid;
  grid.header.frame_id = "map";
  grid.header.stamp.sec = 11;
  grid.info.width = grid.info.height = 10;
  grid.info.resolution = 1.;
  grid.info.origin.orientation.w = 1.;
  grid.data.assign(100, 0);
  grid.data[55] = 100;
  pub->publish(grid);
  for (int i = 0; i < 20; ++i) {
    spin();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_TRUE(acknowledged.empty());
  map.updateMap(5., 5., 0.);
  for (int i = 0; i < 20 && acknowledged.empty(); ++i) {
    spin();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_FALSE(acknowledged.empty());
  EXPECT_EQ(acknowledged.back(), 11);
  EXPECT_EQ(map.getCostmap()->getCost(5, 5), nav2_costmap_2d::LETHAL_OBSTACLE);
  grid.header.stamp.sec = 22;
  grid.data[55] = 0;
  grid.data[66] = 100;
  pub->publish(grid);
  for (int i = 0; i < 20; ++i) {spin(); std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  EXPECT_EQ(acknowledged.back(), 11);
  map.updateMap(5., 5., 0.);
  for (int i = 0; i < 20 && acknowledged.back() != 22; ++i) {
    spin(); std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(acknowledged.back(), 22);
  EXPECT_EQ(map.getCostmap()->getCost(5, 5), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(map.getCostmap()->getCost(6, 6), nav2_costmap_2d::LETHAL_OBSTACLE);
  exec.remove_node(node->get_node_base_interface());
  rclcpp::shutdown();
}
