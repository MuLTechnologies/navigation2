// Copyright (c) 2018 Intel Corporation
// Copyright (c) 2020 Sarthak Mittal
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

#include <gtest/gtest.h>
#include <memory>
#include <set>
#include <string>

#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

#include "behaviortree_cpp_v3/bt_factory.h"

#include "../../test_action_server.hpp"
#include "nav2_behavior_tree/plugins/action/compute_path_to_pose_action.hpp"

class ComputePathToPoseActionServer : public TestActionServer<nav2_msgs::action::ComputePathToPose>
{
public:
  ComputePathToPoseActionServer()
  : TestActionServer("compute_path_to_pose")
  {}

protected:
  void execute(
    const typename std::shared_ptr<
      rclcpp_action::ServerGoalHandle<nav2_msgs::action::ComputePathToPose>> goal_handle)
  override
  {
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<nav2_msgs::action::ComputePathToPose::Result>();
    result->path.poses.resize(2);
    result->path.poses[1].pose.position.x = goal->goal.pose.position.x;
    if (goal->use_start) {
      result->path.poses[0].pose.position.x = goal->start.pose.position.x;
    } else {
      result->path.poses[0].pose.position.x = 0.0;
    }
    if (getReturnSuccess()) {
      goal_handle->succeed(result);
    } else {
      goal_handle->abort(std::make_shared<nav2_msgs::action::ComputePathToPose::Result>());
    }
  }
};

class ComputePathToPoseActionTestFixture : public ::testing::Test
{
public:
  static void SetUpTestCase()
  {
    node_ = std::make_shared<rclcpp::Node>("compute_path_to_pose_action_test_fixture");
    factory_ = std::make_shared<BT::BehaviorTreeFactory>();

    config_ = new BT::NodeConfiguration();

    // Create the blackboard that will be shared by all of the nodes in the tree
    config_->blackboard = BT::Blackboard::create();
    // Put items on the blackboard
    config_->blackboard->set<rclcpp::Node::SharedPtr>(
      "node",
      node_);
    config_->blackboard->set<std::chrono::milliseconds>(
      "server_timeout",
      std::chrono::milliseconds(20));
    config_->blackboard->set<std::chrono::milliseconds>(
      "bt_loop_duration",
      std::chrono::milliseconds(10));
    config_->blackboard->set<std::chrono::milliseconds>(
      "wait_for_service_timeout",
      std::chrono::milliseconds(1000));
    config_->blackboard->set<bool>("initial_pose_received", false);

    BT::NodeBuilder builder =
      [](const std::string & name, const BT::NodeConfiguration & config)
      {
        return std::make_unique<nav2_behavior_tree::ComputePathToPoseAction>(
          name, "compute_path_to_pose", config);
      };

    factory_->registerBuilder<nav2_behavior_tree::ComputePathToPoseAction>(
      "ComputePathToPose", builder);
  }

  static void TearDownTestCase()
  {
    delete config_;
    config_ = nullptr;
    node_.reset();
    action_server_.reset();
    factory_.reset();
  }

  void TearDown() override
  {
    tree_.reset();
  }

  static std::shared_ptr<ComputePathToPoseActionServer> action_server_;

protected:
  static rclcpp::Node::SharedPtr node_;
  static BT::NodeConfiguration * config_;
  static std::shared_ptr<BT::BehaviorTreeFactory> factory_;
  static std::shared_ptr<BT::Tree> tree_;
};

rclcpp::Node::SharedPtr ComputePathToPoseActionTestFixture::node_ = nullptr;
std::shared_ptr<ComputePathToPoseActionServer>
ComputePathToPoseActionTestFixture::action_server_ = nullptr;
BT::NodeConfiguration * ComputePathToPoseActionTestFixture::config_ = nullptr;
std::shared_ptr<BT::BehaviorTreeFactory> ComputePathToPoseActionTestFixture::factory_ = nullptr;
std::shared_ptr<BT::Tree> ComputePathToPoseActionTestFixture::tree_ = nullptr;

TEST_F(ComputePathToPoseActionTestFixture, test_tick)
{
  // create tree
  std::string xml_txt =
    R"(
      <root main_tree_to_execute = "MainTree" >
        <BehaviorTree ID="MainTree">
            <ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased"/>
        </BehaviorTree>
      </root>)";

  tree_ = std::make_shared<BT::Tree>(factory_->createTreeFromText(xml_txt, config_->blackboard));

  // create new goal and set it on blackboard
  geometry_msgs::msg::PoseStamped goal;
  goal.header.stamp = node_->now();
  goal.pose.position.x = 1.0;
  config_->blackboard->set("goal", goal);

  // tick until node succeeds
  while (tree_->rootNode()->status() != BT::NodeStatus::SUCCESS) {
    tree_->rootNode()->executeTick();
  }

  // the goal should have reached our server
  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree_->rootNode()->getInput<std::string>("planner_id"), std::string("GridBased"));
  EXPECT_EQ(action_server_->getCurrentGoal()->goal.pose.position.x, 1.0);
  EXPECT_FALSE(action_server_->getCurrentGoal()->use_start);
  EXPECT_EQ(action_server_->getCurrentGoal()->planner_id, std::string("GridBased"));

  // check if returned path is correct
  nav_msgs::msg::Path path;
  config_->blackboard->get<nav_msgs::msg::Path>("path", path);
  EXPECT_EQ(path.poses.size(), 2u);
  EXPECT_EQ(path.poses[0].pose.position.x, 0.0);
  EXPECT_EQ(path.poses[1].pose.position.x, 1.0);

  // halt node so another goal can be sent
  tree_->rootNode()->halt();
  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::IDLE);

  // set new goal
  goal.pose.position.x = -2.5;
  config_->blackboard->set("goal", goal);

  while (tree_->rootNode()->status() != BT::NodeStatus::SUCCESS) {
    tree_->rootNode()->executeTick();
  }

  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(action_server_->getCurrentGoal()->goal.pose.position.x, -2.5);

  config_->blackboard->get<nav_msgs::msg::Path>("path", path);
  EXPECT_EQ(path.poses.size(), 2u);
  EXPECT_EQ(path.poses[0].pose.position.x, 0.0);
  EXPECT_EQ(path.poses[1].pose.position.x, -2.5);
}

TEST_F(ComputePathToPoseActionTestFixture, test_tick_use_start)
{
  // create tree
  std::string xml_txt =
    R"(
      <root main_tree_to_execute = "MainTree" >
        <BehaviorTree ID="MainTree">
            <ComputePathToPose goal="{goal}" start="{start}" path="{path}" planner_id="GridBased"/>
        </BehaviorTree>
      </root>)";

  tree_ = std::make_shared<BT::Tree>(factory_->createTreeFromText(xml_txt, config_->blackboard));

  // create new start and set it on blackboard
  geometry_msgs::msg::PoseStamped start;
  start.header.stamp = node_->now();
  start.pose.position.x = 2.0;
  config_->blackboard->set("start", start);

  // create new goal and set it on blackboard
  geometry_msgs::msg::PoseStamped goal;
  goal.header.stamp = node_->now();
  goal.pose.position.x = 1.0;
  config_->blackboard->set("goal", goal);

  // tick until node succeeds
  while (tree_->rootNode()->status() != BT::NodeStatus::SUCCESS) {
    tree_->rootNode()->executeTick();
  }

  // the goal should have reached our server
  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree_->rootNode()->getInput<std::string>("planner_id"), std::string("GridBased"));
  EXPECT_EQ(action_server_->getCurrentGoal()->goal.pose.position.x, 1.0);
  EXPECT_EQ(action_server_->getCurrentGoal()->start.pose.position.x, 2.0);
  EXPECT_TRUE(action_server_->getCurrentGoal()->use_start);
  EXPECT_EQ(action_server_->getCurrentGoal()->planner_id, std::string("GridBased"));

  // check if returned path is correct
  nav_msgs::msg::Path path;
  config_->blackboard->get<nav_msgs::msg::Path>("path", path);
  EXPECT_EQ(path.poses.size(), 2u);
  EXPECT_EQ(path.poses[0].pose.position.x, 2.0);
  EXPECT_EQ(path.poses[1].pose.position.x, 1.0);

  // halt node so another goal can be sent
  tree_->rootNode()->halt();
  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::IDLE);

  // set new goal and new start
  goal.pose.position.x = -2.5;
  start.pose.position.x = -1.5;
  config_->blackboard->set("goal", goal);
  config_->blackboard->set("start", start);

  while (tree_->rootNode()->status() != BT::NodeStatus::SUCCESS) {
    tree_->rootNode()->executeTick();
  }

  EXPECT_EQ(tree_->rootNode()->status(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(action_server_->getCurrentGoal()->goal.pose.position.x, -2.5);

  config_->blackboard->get<nav_msgs::msg::Path>("path", path);
  EXPECT_EQ(path.poses.size(), 2u);
  EXPECT_EQ(path.poses[0].pose.position.x, -1.5);
  EXPECT_EQ(path.poses[1].pose.position.x, -2.5);
}

TEST_F(ComputePathToPoseActionTestFixture, test_keep_last_path_on_failure)
{
  // The parent sequence resets the node between requests without halting it,
  // as the control nodes of a navigation tree do
  const auto make_tree = [&](const std::string & keep) {
      std::string xml_txt =
        R"(
      <root main_tree_to_execute = "MainTree" >
        <BehaviorTree ID="MainTree">
          <Sequence>
            <ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased"
              server_timeout="2000" KEEP/>
          </Sequence>
        </BehaviorTree>
      </root>)";
      xml_txt.replace(xml_txt.find("KEEP"), 4, keep);
      tree_ = std::make_shared<BT::Tree>(
        factory_->createTreeFromText(xml_txt, config_->blackboard));
    };
  const auto tick_until = [&](const BT::NodeStatus wanted, const bool server_succeeds) {
      action_server_->setReturnSuccess(server_succeeds);
      BT::NodeStatus status = BT::NodeStatus::RUNNING;
      while (status == BT::NodeStatus::RUNNING) {
        status = tree_->rootNode()->executeTick();
      }
      EXPECT_EQ(status, wanted);
    };
  const auto path_size = [&]() {
      nav_msgs::msg::Path path;
      config_->blackboard->get<nav_msgs::msg::Path>("path", path);
      return path.poses.size();
    };

  geometry_msgs::msg::PoseStamped goal;
  goal.header.stamp = node_->now();
  goal.pose.position.x = 1.0;

  // Default: a failed request empties the path
  make_tree("");
  config_->blackboard->set("goal", goal);
  tick_until(BT::NodeStatus::SUCCESS, true);
  EXPECT_EQ(path_size(), 2u);
  tick_until(BT::NodeStatus::FAILURE, false);
  EXPECT_EQ(path_size(), 0u);

  // Asked to keep it: a failed request to the same goal leaves the last path in place
  make_tree(R"(keep_last_path_on_failure="true")");
  // Nothing to keep yet
  tick_until(BT::NodeStatus::FAILURE, false);
  EXPECT_EQ(path_size(), 0u);
  tick_until(BT::NodeStatus::SUCCESS, true);
  EXPECT_EQ(path_size(), 2u);
  for (int i = 0; i < 3; i++) {
    // The request time does not make it another goal
    goal.header.stamp = node_->now();
    config_->blackboard->set("goal", goal);
    tick_until(BT::NodeStatus::FAILURE, false);
    nav_msgs::msg::Path path;
    config_->blackboard->get<nav_msgs::msg::Path>("path", path);
    ASSERT_EQ(path.poses.size(), 2u);
    EXPECT_EQ(path.poses[1].pose.position.x, 1.0);
  }

  // A failed request to another goal does not keep the path of the old goal
  goal.pose.position.x = 3.0;
  config_->blackboard->set("goal", goal);
  tick_until(BT::NodeStatus::FAILURE, false);
  EXPECT_EQ(path_size(), 0u);

  // After a path to the new goal exists, that one is kept
  tick_until(BT::NodeStatus::SUCCESS, true);
  tick_until(BT::NodeStatus::FAILURE, false);
  {
    nav_msgs::msg::Path path;
    config_->blackboard->get<nav_msgs::msg::Path>("path", path);
    ASSERT_EQ(path.poses.size(), 2u);
    EXPECT_EQ(path.poses[1].pose.position.x, 3.0);
  }

  // Halting empties the path as before, and a failure after it has nothing to keep
  tick_until(BT::NodeStatus::SUCCESS, true);
  EXPECT_EQ(path_size(), 2u);
  tree_->haltTree();
  EXPECT_EQ(path_size(), 0u);
  tick_until(BT::NodeStatus::FAILURE, false);
  EXPECT_EQ(path_size(), 0u);

  action_server_->setReturnSuccess(true);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  // initialize ROS
  rclcpp::init(argc, argv);

  // initialize action server and spin on new thread
  ComputePathToPoseActionTestFixture::action_server_ =
    std::make_shared<ComputePathToPoseActionServer>();

  std::thread server_thread([]() {
      rclcpp::spin(ComputePathToPoseActionTestFixture::action_server_);
    });

  int all_successful = RUN_ALL_TESTS();

  // shutdown ROS
  rclcpp::shutdown();
  server_thread.join();

  return all_successful;
}
