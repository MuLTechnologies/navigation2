// Copyright (c) 2026 MuLTechnologies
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

// Tests the full_costmap_period option of Costmap2DPublisher: full grids at that period, and an
// update on every publish. The publisher runs on sim time driven by the test, and every publish
// waits for its messages to arrive, so the counts do not depend on how fast the machine is.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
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

constexpr int kPublishes = 20;
constexpr int64_t kStepNs = 100'000'000;  // 0.1 s of sim time between publishes
// How long to wait for a message that should arrive. Only reached on failure.
constexpr auto kDeliveryTimeout = 5s;
// How long to wait for messages that should not arrive.
constexpr auto kQuietPeriod = 300ms;

struct Counts
{
  int full = 0;
  int updates = 0;
};

class PublisherHarness
{
public:
  PublisherHarness(const std::string & name, bool always_send_full_costmap, double period)
  : costmap_(20, 20, 0.05, 0.0, 0.0, 0)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
    node_ = std::make_shared<nav2_util::LifecycleNode>(name + "_publisher", "", options);

    sub_node_ = std::make_shared<rclcpp::Node>(name + "_subscriber");
    clock_pub_ = sub_node_->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS());
    setTime(1'000'000'000);

    publisher_ = std::make_unique<nav2_costmap_2d::Costmap2DPublisher>(
      node_, &costmap_, "map", name + "/costmap", always_send_full_costmap, period);
    publisher_->on_activate();

    // Deep enough that nothing is dropped while the test waits.
    auto qos = rclcpp::QoS(rclcpp::KeepLast(100)).transient_local().reliable();
    full_sub_ = sub_node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      name + "/costmap", qos,
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr) {counts_.full++;});
    update_sub_ = sub_node_->create_subscription<map_msgs::msg::OccupancyGridUpdate>(
      name + "/costmap_updates", qos,
      [this](map_msgs::msg::OccupancyGridUpdate::ConstSharedPtr) {counts_.updates++;});
    executor_.add_node(sub_node_);

    // The publisher only builds a message when it sees a subscriber.
    waitFor(
      [this] {
        return full_sub_->get_publisher_count() > 0 && update_sub_->get_publisher_count() > 0 &&
        publisherSeesSubscribers();
      });
  }

  ~PublisherHarness()
  {
    publisher_->on_deactivate();
  }

  // Advances sim time by one step, marks a cell as changed and publishes, then waits until the
  // expected messages have arrived.
  void publishStep(int expected_full, int expected_updates)
  {
    setTime(now_ns_ + kStepNs);
    costmap_.setCost(5, 5, static_cast<unsigned char>(1 + counts_.full + counts_.updates));
    publisher_->updateBounds(4, 7, 4, 7);
    publisher_->publishCostmap();
    const Counts target{counts_.full + expected_full, counts_.updates + expected_updates};
    waitFor([&] {return counts_.full >= target.full && counts_.updates >= target.updates;});
  }

  // Lets any unexpected message arrive, then returns the counts.
  Counts finish()
  {
    const auto end = std::chrono::steady_clock::now() + kQuietPeriod;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some();
      std::this_thread::sleep_for(10ms);
    }
    return counts_;
  }

private:
  void setTime(int64_t ns)
  {
    now_ns_ = ns;
    rosgraph_msgs::msg::Clock clock;
    clock.clock = rclcpp::Time(ns, RCL_ROS_TIME);
    // The publisher node reads /clock on its own clock thread. /clock is best effort, and the
    // first messages can go out before discovery, so publish until the node has the time.
    waitFor(
      [&] {
        if (node_->now().nanoseconds() == ns) {
          return true;
        }
        clock_pub_->publish(clock);
        return false;
      });
  }

  bool publisherSeesSubscribers()
  {
    return node_->count_subscribers(full_sub_->get_topic_name()) > 0 &&
           node_->count_subscribers(update_sub_->get_topic_name()) > 0;
  }

  void waitFor(const std::function<bool()> & done)
  {
    const auto deadline = std::chrono::steady_clock::now() + kDeliveryTimeout;
    while (!done()) {
      ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "Timed out waiting";
      executor_.spin_some();
      std::this_thread::sleep_for(1ms);
    }
  }

  nav2_costmap_2d::Costmap2D costmap_;
  nav2_util::LifecycleNode::SharedPtr node_;
  rclcpp::Node::SharedPtr sub_node_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  std::unique_ptr<nav2_costmap_2d::Costmap2DPublisher> publisher_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr full_sub_;
  rclcpp::Subscription<map_msgs::msg::OccupancyGridUpdate>::SharedPtr update_sub_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  Counts counts_;
  int64_t now_ns_ = 0;
};

}  // namespace

TEST(CostmapPublisher, PeriodicFullGridWithUpdatesOnEveryPublish)
{
  // Period 0.5 s, one publish per 0.1 s: a full grid on the first publish and on every 5th after.
  PublisherHarness harness("periodic", false, 0.5);
  for (int i = 0; i < kPublishes; ++i) {
    const bool full = i % 5 == 0;
    // The first publish sends only the full grid, as the grid has no size yet; after that every
    // publish sends an update, also when it sends a periodic full grid.
    harness.publishStep(full ? 1 : 0, i == 0 ? 0 : 1);
  }
  const auto counts = harness.finish();
  EXPECT_EQ(counts.full, kPublishes / 5);
  EXPECT_EQ(counts.updates, kPublishes - 1);
}

TEST(CostmapPublisher, NoPeriodSendsOnlyTheFirstFullGrid)
{
  PublisherHarness harness("no_period", false, 0.0);
  for (int i = 0; i < kPublishes; ++i) {
    harness.publishStep(i == 0 ? 1 : 0, i == 0 ? 0 : 1);
  }
  const auto counts = harness.finish();
  EXPECT_EQ(counts.full, 1);
  EXPECT_EQ(counts.updates, kPublishes - 1);
}

TEST(CostmapPublisher, AlwaysFullIgnoresPeriod)
{
  PublisherHarness harness("always_full", true, 0.5);
  for (int i = 0; i < kPublishes; ++i) {
    harness.publishStep(1, 0);
  }
  const auto counts = harness.finish();
  EXPECT_EQ(counts.full, kPublishes);
  EXPECT_EQ(counts.updates, 0);
}
