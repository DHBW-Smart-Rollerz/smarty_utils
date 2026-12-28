// Copyright (c) 2026 Smart Rollerz e.V.
// All rights reserved.

#include <gtest/gtest.h>

#include <unistd.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "frame_tracing/traced_node.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "std_msgs/msg/int16.hpp"

using frame_tracing::CallbackStats;
using frame_tracing::FrameEvent;
using frame_tracing::FrameEventBatch;
using geometry_msgs::msg::Vector3Stamped;

class TracedNodeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // Own domain: a running runtime analysis would enable the tracing
    rclcpp::InitOptions options;
    options.set_domain_id(100 + getpid() % 100);
    rclcpp::init(0, nullptr, options);
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  }
  void TearDown() override
  {
    executor_.reset();
    rclcpp::shutdown();
  }

  void spin_until(const std::function<bool()> & done, std::chrono::milliseconds timeout)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (!done() && std::chrono::steady_clock::now() < end) {
      executor_->spin_some(std::chrono::milliseconds(50));
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};

TEST_F(TracedNodeTest, ReportsFramesAndCallbacksWhileEnabled)
{
  auto node = std::make_shared<frame_tracing::TracedNode>("traced");
  auto analysis = std::make_shared<rclcpp::Node>("analysis");
  std::vector<FrameEventBatch> batches;
  auto events_sub = analysis->create_subscription<FrameEventBatch>(
    frame_tracing::kEventsTopic, rclcpp::QoS(50).reliable(),
    [&batches](const FrameEventBatch & batch) {batches.push_back(batch);});
  auto enable = analysis->create_publisher<std_msgs::msg::Bool>(
    frame_tracing::kEnableTopic, rclcpp::QoS(1).reliable().transient_local());

  // The callback signatures of the vehicle's nodes
  int received = 0, plain = 0, ticks = 0;
  auto sub_unique = node->create_subscription<Vector3Stamped>(
    "/in", 10, [&received](Vector3Stamped::UniquePtr) {received++;});
  auto sub_info = node->create_subscription<Vector3Stamped>(
    "/in", 10, [&received](const Vector3Stamped &, const rclcpp::MessageInfo &) {received++;});
  auto sub_plain = node->create_subscription<std_msgs::msg::Int16>(
    "/no_header", 10, [&plain](std_msgs::msg::Int16::SharedPtr) {plain++;});
  auto timer = node->create_wall_timer(std::chrono::milliseconds(50), [&ticks]() {ticks++;});
  auto source = analysis->create_publisher<Vector3Stamped>("/in", 10);
  auto plain_pub = analysis->create_publisher<std_msgs::msg::Int16>("/no_header", 10);

  executor_->add_node(node);
  executor_->add_node(analysis);
  spin_until([] {return false;}, std::chrono::milliseconds(500));  // discovery

  Vector3Stamped msg;
  msg.header.stamp.sec = 100;
  msg.header.stamp.nanosec = 5;
  msg.header.frame_id = "camera";

  // Disabled: messages are delivered, nothing is reported
  source->publish(msg);
  spin_until([&] {return received == 2;}, std::chrono::seconds(2));
  spin_until([] {return false;}, std::chrono::milliseconds(300));
  ASSERT_EQ(received, 2);
  EXPECT_TRUE(batches.empty());

  std_msgs::msg::Bool on;
  on.data = true;
  enable->publish(on);
  spin_until([] {return false;}, std::chrono::milliseconds(300));
  source->publish(msg);
  plain_pub->publish(std_msgs::msg::Int16());
  node->trace_published("/out", msg);
  spin_until(
    [&] {
      std::size_t events = 0;
      for (const auto & b : batches) {
        events += b.events.size();
      }
      return events >= 3 && plain == 1;
    }, std::chrono::seconds(5));
  spin_until([] {return false;}, std::chrono::milliseconds(300));  // last batch

  std::vector<FrameEvent> rx, tx;
  std::map<std::pair<uint8_t, std::string>, uint32_t> counts;
  for (const auto & batch : batches) {
    EXPECT_EQ(batch.node, "/traced");
    EXPECT_GT(batch.pid, 0u);
    for (const auto & e : batch.events) {
      (e.kind == FrameEvent::RECEIVED ? rx : tx).push_back(e);
    }
    for (const auto & s : batch.callbacks) {
      counts[{s.kind, s.name}] += s.count;
      EXPECT_LE(s.durations_ms.size(), s.count);
    }
  }
  ASSERT_EQ(rx.size(), 2u);  // both /in callbacks; the Int16 has no header
  for (const auto & e : rx) {
    EXPECT_EQ(e.topic, "/in");
    EXPECT_EQ(e.frame_id, "camera");
    EXPECT_EQ(e.frame_stamp.sec, 100);
    EXPECT_GT(e.source_time.sec, 0);
    EXPECT_GT(e.delivered_time.sec, 0);
  }
  ASSERT_EQ(tx.size(), 1u);
  EXPECT_EQ(tx[0].topic, "/out");
  EXPECT_EQ((counts[{CallbackStats::SUBSCRIPTION, "/in"}]), 2u);
  EXPECT_EQ((counts[{CallbackStats::SUBSCRIPTION, "/no_header"}]), 1u);
  EXPECT_EQ((counts[{CallbackStats::PUBLISHER, "/out"}]), 1u);
  EXPECT_GT((counts[{CallbackStats::TIMER, "timer 1 (0.05 s)"}]), 0u);

  // Disabled again: nothing more
  std_msgs::msg::Bool off;
  enable->publish(off);
  spin_until([] {return false;}, std::chrono::milliseconds(500));
  const auto count = batches.size();
  source->publish(msg);
  spin_until([] {return false;}, std::chrono::milliseconds(500));
  EXPECT_EQ(batches.size(), count);
  (void)events_sub;
  (void)sub_unique;
  (void)sub_info;
  (void)sub_plain;
  (void)timer;
}
