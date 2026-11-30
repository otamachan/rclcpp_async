// Copyright 2025 Tamaki Nishino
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

#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

#include "rclcpp_async/rclcpp_async.hpp"

using namespace rclcpp_async;          // NOLINT(build/namespaces)
using namespace std::chrono_literals;  // NOLINT(build/namespaces)

class SleepTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("test_sleep_node");
    ctx_ = std::make_unique<CoContext>(*node_);
    executor_.add_node(node_);
  }

  void TearDown() override
  {
    ctx_.reset();
    node_.reset();
  }

  void spin_until_done(Task<void> & task, std::chrono::seconds timeout = 5s)
  {
    auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!task.handle.done() && std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some();
      std::this_thread::sleep_for(1ms);
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<CoContext> ctx_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

TEST_F(SleepTest, SleepCompletesWithOk)
{
  bool completed = false;

  auto coro = [&]() -> Task<void> {
    co_await ctx_->sleep(50ms);
    completed = true;
  };

  auto task = ctx_->create_task(coro());
  spin_until_done(task);

  ASSERT_TRUE(task.handle.done());
  EXPECT_TRUE(completed);
}

TEST_F(SleepTest, ZeroDurationIsImmediate)
{
  bool completed = false;

  auto coro = [&]() -> Task<void> {
    co_await ctx_->sleep(0ms);
    completed = true;
  };

  auto task = ctx_->create_task(coro());
  spin_until_done(task);

  ASSERT_TRUE(task.handle.done());
  EXPECT_TRUE(completed);
}

TEST_F(SleepTest, CancelDuringSleep)
{
  bool was_cancelled = false;

  auto coro = [&]() -> Task<void> {
    try {
      co_await ctx_->sleep(10s);
    } catch (const CancelledException &) {
      was_cancelled = true;
    }
  };

  auto task = ctx_->create_task(coro());

  // Let it start sleeping
  executor_.spin_some();
  std::this_thread::sleep_for(10ms);
  executor_.spin_some();

  task.cancel();
  spin_until_done(task);

  ASSERT_TRUE(task.handle.done());
  EXPECT_TRUE(was_cancelled);
}

TEST_F(SleepTest, AlreadyCancelledIsImmediate)
{
  bool was_cancelled = false;

  auto coro = [&]() -> Task<void> {
    try {
      co_await ctx_->sleep(10s);
    } catch (const CancelledException &) {
      was_cancelled = true;
    }
  };

  auto task = coro();
  task.cancel();  // Cancel before starting
  auto running = ctx_->create_task(std::move(task));
  spin_until_done(running);

  ASSERT_TRUE(running.handle.done());
  EXPECT_TRUE(was_cancelled);
}

// co_await a create_task'd Task (like Python's await asyncio.create_task())
TEST_F(SleepTest, AwaitCreateTaskValue)
{
  int result = 0;

  auto background = [&]() -> Task<int> {
    co_await ctx_->sleep(50ms);
    co_return 42;
  };

  auto coro = [&]() -> Task<void> {
    auto bg = ctx_->create_task(background());
    result = co_await bg;
  };

  auto task = ctx_->create_task(coro());
  spin_until_done(task);

  ASSERT_TRUE(task.handle.done());
  EXPECT_EQ(result, 42);
}

TEST_F(SleepTest, AwaitCreateTaskVoid)
{
  bool done = false;

  auto background = [&]() -> Task<void> {
    co_await ctx_->sleep(50ms);
    done = true;
  };

  auto coro = [&]() -> Task<void> {
    auto bg = ctx_->create_task(background());
    co_await bg;
  };

  auto task = ctx_->create_task(coro());
  spin_until_done(task);

  ASSERT_TRUE(task.handle.done());
  EXPECT_TRUE(done);
}

TEST_F(SleepTest, AwaitCreateTaskAlreadyDone)
{
  int result = 0;

  // Task that completes synchronously (no async suspension)
  auto background = [&]() -> Task<int> { co_return 99; };

  auto coro = [&]() -> Task<void> {
    auto bg = ctx_->create_task(background());
    // bg is already done by the time we co_await it
    result = co_await bg;
  };

  auto task = ctx_->create_task(coro());
  spin_until_done(task);

  ASSERT_TRUE(task.handle.done());
  EXPECT_EQ(result, 99);
}

TEST_F(SleepTest, CreateTaskKeepsTheLambdaAlive)
{
  auto captured = std::make_shared<int>(42);
  auto task = ctx_->create_task([this, captured]() -> Task<int> {
    co_await ctx_->sleep(10ms);
    co_return *captured;
  });
  // The lambda is a temporary of the statement above, yet still in use.
  ASSERT_EQ(captured.use_count(), 2);

  auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!task.handle.done() && std::chrono::steady_clock::now() < deadline) {
    executor_.spin_some();
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_TRUE(task.handle.done());
  EXPECT_EQ(task.result(), 42);
}

class SimTimeSleepTest : public SleepTest
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>(
      "test_sim_sleep_node",
      rclcpp::NodeOptions{}.parameter_overrides({rclcpp::Parameter{"use_sim_time", true}}));
    ctx_ = std::make_unique<CoContext>(*node_);
    executor_.add_node(node_);
    clock_pub_ = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS{});
    publish_clock(1s);
  }

  void TearDown() override
  {
    clock_pub_.reset();
    SleepTest::TearDown();
  }

  // Publish a simulated time and spin until the node clock has picked it up.
  void publish_clock(std::chrono::nanoseconds sim_time)
  {
    rosgraph_msgs::msg::Clock msg;
    msg.clock = rclcpp::Time{sim_time.count(), RCL_ROS_TIME};
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (node_->now() < rclcpp::Time{msg.clock, RCL_ROS_TIME} &&
           std::chrono::steady_clock::now() < deadline) {
      clock_pub_->publish(msg);
      executor_.spin_some();
      std::this_thread::sleep_for(1ms);
    }
    ASSERT_GE(node_->now(), rclcpp::Time(msg.clock, RCL_ROS_TIME));
  }

  void spin_for(std::chrono::milliseconds duration)
  {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some();
      std::this_thread::sleep_for(1ms);
    }
  }

  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
};

TEST_F(SimTimeSleepTest, SleepFollowsSimTime)
{
  bool completed = false;
  auto coro = [&]() -> Task<void> {
    co_await ctx_->sleep(100ms);
    completed = true;
  };
  auto task = ctx_->create_task(coro());

  // Simulated time is frozen, so the sleep must not complete on wall time.
  spin_for(500ms);
  EXPECT_FALSE(completed);

  publish_clock(1200ms);
  spin_until_done(task);
  ASSERT_TRUE(task.handle.done());
  EXPECT_TRUE(completed);
}

TEST_F(SimTimeSleepTest, WallSleepIgnoresSimTime)
{
  bool completed = false;
  auto coro = [&]() -> Task<void> {
    co_await ctx_->wall_sleep(50ms);
    completed = true;
  };
  auto task = ctx_->create_task(coro());

  // Simulated time stays frozen; the wall sleep completes anyway.
  spin_until_done(task);
  ASSERT_TRUE(task.handle.done());
  EXPECT_TRUE(completed);
}

TEST_F(SimTimeSleepTest, TimerStreamFollowsSimTime)
{
  int ticks = 0;
  auto coro = [&]() -> Task<void> {
    auto timer = ctx_->create_timer(100ms);
    co_await timer->next();
    ticks++;
  };
  auto task = ctx_->create_task(coro());

  spin_for(500ms);
  EXPECT_EQ(ticks, 0);

  publish_clock(1200ms);
  spin_until_done(task);
  ASSERT_TRUE(task.handle.done());
  EXPECT_EQ(ticks, 1);
}
