// Copyright (c) 2026 robot_vision_ws contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_lifecycle_manager/lifecycle_manager.hpp"
#include "nav2_msgs/srv/manage_lifecycle_nodes.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;
using Manage = nav2_msgs::srv::ManageLifecycleNodes;

namespace
{

class ManagedNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  ManagedNode(const std::string & name, const rclcpp::NodeOptions & options)
  : LifecycleNode(name, "/ownership", options) {}

  using Return = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  Return on_configure(const rclcpp_lifecycle::State &) override
  {
    ++configured;
    return Return::SUCCESS;
  }
  Return on_activate(const rclcpp_lifecycle::State &) override
  {
    ++activated;
    return Return::SUCCESS;
  }
  Return on_deactivate(const rclcpp_lifecycle::State &) override {return Return::SUCCESS;}
  Return on_cleanup(const rclcpp_lifecycle::State &) override {return Return::SUCCESS;}
  Return on_shutdown(const rclcpp_lifecycle::State &) override {return Return::SUCCESS;}

  std::atomic<int> configured{0};
  std::atomic<int> activated{0};
};

class TestManager : public nav2_lifecycle_manager::LifecycleManager
{
public:
  explicit TestManager(const rclcpp::NodeOptions & options)
  : LifecycleManager(options) {}

  // Let a regression against the old implementation fail without leaving its
  // self-owned executor alive for the remainder of the test process.
  void releaseClientsForFailedTest() {destroyLifecycleServiceClients();}
};

class LifecycleManagerOwnership : public ::testing::TestWithParam<bool>
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    context_ = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions init_options;
    // A default-context helper cannot discover this managed node. This also
    // checks that relative service names retain the manager's namespace.
    const auto default_domain = rclcpp::contexts::get_global_default_context()->get_domain_id();
    init_options.set_domain_id((default_domain + 1) % 232);
    context_->init(0, nullptr, init_options);
    auto options = rclcpp::NodeOptions().context(context_).use_global_arguments(false);
    managed_ = std::make_shared<ManagedNode>(GetParam() ? "renamed" : "managed", options);
    driver_ = std::make_shared<rclcpp::Node>("driver", "/ownership", options);
    std::vector<std::string> arguments{"--ros-args", "-r", "__ns:=/ownership"};
    if (GetParam()) {
      arguments.insert(
        arguments.end(), {
          "-r", "managed/change_state:=/ownership/renamed/change_state",
          "-r", "managed/get_state:=/ownership/renamed/get_state"});
    }
    options.arguments(arguments);
    options.parameter_overrides(
      {
        rclcpp::Parameter("node_names", std::vector<std::string>{"managed"}),
        rclcpp::Parameter("autostart", false),
        rclcpp::Parameter("bond_timeout", 0.0)});
    manager_ = std::make_shared<TestManager>(options);
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(executor_options, 2);
    executor_->add_node(managed_->get_node_base_interface());
    executor_->add_node(driver_);
    executor_->add_node(manager_);
    commands_ = driver_->create_client<Manage>("lifecycle_manager/manage_nodes");
    auto active = driver_->create_client<std_srvs::srv::Trigger>("lifecycle_manager/is_active");
    spinner_ = std::thread([this]() {executor_->spin();});
    ASSERT_TRUE(active->wait_for_service(5s));
    ASSERT_TRUE(commands_->wait_for_service(5s));
    auto ready = active->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    // This response is handled by the manager's private executor, after its
    // initialization timer has created the lifecycle service clients.
    ASSERT_EQ(ready.wait_for(5s), std::future_status::ready);
    EXPECT_FALSE(ready.get()->success);
  }

  void stopExecutor()
  {
    if (executor_) {
      executor_->cancel();
    }
    if (spinner_.joinable()) {
      spinner_.join();
    }
    executor_.reset();
  }

  void TearDown() override
  {
    stopExecutor();
    if (manager_) {
      manager_->releaseClientsForFailedTest();
    }
    manager_.reset();
    commands_.reset();
    driver_.reset();
    managed_.reset();
    context_->shutdown("ownership test finished");
    context_.reset();
  }

  bool command(uint8_t value)
  {
    auto request = std::make_shared<Manage::Request>();
    request->command = value;
    auto pending = commands_->async_send_request(request);
    return pending.wait_for(5s) == std::future_status::ready && pending.get()->success;
  }

  void expectManagerReleased()
  {
    stopExecutor();
    std::weak_ptr<TestManager> weak = manager_;
    manager_.reset();
    const bool expired = weak.expired();
    if (!expired) {
      auto cleanup = weak.lock();
      cleanup->releaseClientsForFailedTest();
    }
    EXPECT_TRUE(expired) << "Lifecycle clients must not retain their manager";
  }

  rclcpp::Context::SharedPtr context_;
  std::shared_ptr<ManagedNode> managed_;
  std::shared_ptr<rclcpp::Node> driver_;
  std::shared_ptr<TestManager> manager_;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  rclcpp::Client<Manage>::SharedPtr commands_;
  std::thread spinner_;
};

TEST_P(LifecycleManagerOwnership, ReleasesActiveManagerAfterRestartInOwnContextAndNamespace)
{
  ASSERT_TRUE(command(Manage::Request::STARTUP));
  ASSERT_TRUE(command(Manage::Request::RESET));
  ASSERT_TRUE(command(Manage::Request::STARTUP));
  EXPECT_EQ(managed_->configured.load(), 2);
  EXPECT_EQ(managed_->activated.load(), 2);
  expectManagerReleased();
}

TEST_P(LifecycleManagerOwnership, ExplicitShutdownRemainsSupported)
{
  ASSERT_TRUE(command(Manage::Request::STARTUP));
  ASSERT_TRUE(command(Manage::Request::SHUTDOWN));
  EXPECT_EQ(
    managed_->get_current_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  expectManagerReleased();
}

INSTANTIATE_TEST_SUITE_P(ServiceNames, LifecycleManagerOwnership, ::testing::Bool());

}  // namespace
