// Copyright 2026 Pixel Robotics GmbH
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

// Run with RCLCPP_USE_CLOCK_THREAD=shared (CMakeLists.txt): one /clock thread for all nodes.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <future>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/time_source.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

using namespace std::chrono_literals;

class TestSharedClockThread : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    options_.append_parameter_override("use_sim_time", true);
    // keeps the shared clock thread alive while the nodes under test go
    other_node_ = std::make_shared<rclcpp::Node>("other_node", options_);
  }

  void TearDown() override
  {
    other_node_.reset();
    rclcpp::shutdown();
  }

  rclcpp::NodeOptions options_;
  rclcpp::Node::SharedPtr other_node_;
};

// The clock thread kept the last reference to the /clock subscription of a destroyed node and
// finalized it while the destroying thread finalized the rest: both changed the node's type cache
// in rcl, and the process ended with "string capacity was zero for allocated data".
TEST_F(TestSharedClockThread, detached_subscription_is_not_held_by_the_clock_thread) {
  auto node = std::make_shared<rclcpp::Node>("node", options_);
  const auto handle = node->get_node_base_interface()->get_shared_rcl_node_handle();
  const auto references = handle.use_count();
  for (int i = 0; i < 100; ++i) {
    rclcpp::TimeSource time_source(node);
    ASSERT_GT(handle.use_count(), references) << "no /clock subscription";
    // let the clock thread wait on the new subscription
    std::this_thread::sleep_for(1ms);
    time_source.detachNode();
    // a subscription holds the node handle
    ASSERT_EQ(references, handle.use_count()) << "round " << i;
  }
}

// Turning use_sim_time off waits for the clock thread, whose callback needs the node's lock.
TEST_F(TestSharedClockThread, use_sim_time_off_while_clock_messages_arrive) {
  auto clock_node = std::make_shared<rclcpp::Node>("clock_publisher");
  auto publisher =
    clock_node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  std::atomic<bool> stop{false};
  std::thread clock([&]() {
      rosgraph_msgs::msg::Clock msg;
      while (!stop) {
        ++msg.clock.sec;
        publisher->publish(msg);
      }
    });
  auto toggled = std::async(
    std::launch::async, [this]() {
      for (int i = 0; i < 200; ++i) {
        other_node_->set_parameter({"use_sim_time", i % 2 == 1});
      }
    });
  const bool in_time = toggled.wait_for(30s) == std::future_status::ready;
  if (!in_time) {
    // the future's destructor would wait forever
    std::cerr << "deadlock between set_parameter and the clock thread" << std::endl;
    std::_Exit(1);
  }
  stop = true;
  clock.join();
}
