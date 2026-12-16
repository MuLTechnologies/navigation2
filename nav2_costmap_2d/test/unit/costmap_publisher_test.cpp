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

// Tests the full_costmap_period option of Costmap2DPublisher: full grids at that period,
// updates in between.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "map_msgs/msg/occupancy_grid_update.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_2d_publisher.hpp"
#include "nav2_util/lifecycle_node.hpp"

using namespace std::chrono_literals;

class RclCppFixture
{
public:
  RclCppFixture() {rclcpp::init(0, nullptr);}
  ~RclCppFixture() {rclcpp::shutdown();}
};
RclCppFixture g_rclcppfixture;

namespace
{

struct Counts
{
  int full = 0;
  int updates = 0;
};

// Publishes every 50 ms for `duration`, marking a few cells as changed each time, and counts
// what a subscriber to both topics receives.
Counts runPublisher(
  const std::string & name, bool always_send_full_costmap, double full_costmap_period,
  std::chrono::milliseconds duration)
{
  auto node = std::make_shared<nav2_util::LifecycleNode>(name + "_publisher");
  nav2_costmap_2d::Costmap2D costmap(20, 20, 0.05, 0.0, 0.0, 0);
  nav2_costmap_2d::Costmap2DPublisher publisher(
    node, &costmap, "map", name + "/costmap", always_send_full_costmap, full_costmap_period);
  publisher.on_activate();

  auto sub_node = std::make_shared<rclcpp::Node>(name + "_subscriber");
  auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).transient_local().reliable();
  Counts counts;
  auto full_sub = sub_node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    name + "/costmap", qos,
    [&counts](nav_msgs::msg::OccupancyGrid::ConstSharedPtr) {counts.full++;});
  auto update_sub = sub_node->create_subscription<map_msgs::msg::OccupancyGridUpdate>(
    name + "/costmap_updates", qos,
    [&counts](map_msgs::msg::OccupancyGridUpdate::ConstSharedPtr) {counts.updates++;});

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(sub_node);

  // The publisher only builds a message when it sees a subscriber.
  const auto discovery_deadline = std::chrono::steady_clock::now() + 5s;
  while ((full_sub->get_publisher_count() == 0 || update_sub->get_publisher_count() == 0) &&
    std::chrono::steady_clock::now() < discovery_deadline)
  {
    std::this_thread::sleep_for(10ms);
  }
  std::this_thread::sleep_for(200ms);

  const auto end = std::chrono::steady_clock::now() + duration;
  unsigned char cost = 1;
  while (std::chrono::steady_clock::now() < end) {
    costmap.setCost(5, 5, cost++);
    publisher.updateBounds(4, 7, 4, 7);
    publisher.publishCostmap();
    executor.spin_some();
    std::this_thread::sleep_for(50ms);
  }
  // Collect what is still in flight.
  const auto drain_end = std::chrono::steady_clock::now() + 300ms;
  while (std::chrono::steady_clock::now() < drain_end) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }

  publisher.on_deactivate();
  return counts;
}

}  // namespace

TEST(CostmapPublisher, PeriodicFullGridWithUpdatesInBetween)
{
  // ~20 publishes over 1 s with a 0.2 s period: a full grid about every 4th publish.
  const auto counts = runPublisher("periodic", false, 0.2, 1000ms);
  EXPECT_GE(counts.full, 4);
  EXPECT_LE(counts.full, 7);
  EXPECT_GE(counts.updates, 10);
}

TEST(CostmapPublisher, NoPeriodSendsOnlyTheFirstFullGrid)
{
  const auto counts = runPublisher("no_period", false, 0.0, 1000ms);
  EXPECT_EQ(counts.full, 1);
  EXPECT_GE(counts.updates, 15);
}

TEST(CostmapPublisher, AlwaysFullIgnoresPeriod)
{
  const auto counts = runPublisher("always_full", true, 0.2, 1000ms);
  EXPECT_GE(counts.full, 15);
  EXPECT_EQ(counts.updates, 0);
}
