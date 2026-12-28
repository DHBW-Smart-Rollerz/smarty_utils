// Copyright (c) 2026 Smart Rollerz e.V.
// All rights reserved.

// Frame tracing of C++ nodes for the runtime analysis (see smarty_utils.frame_tracing
// for the Python nodes and the README of this package).

#ifndef FRAME_TRACING__TRACED_NODE_HPP_
#define FRAME_TRACING__TRACED_NODE_HPP_

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "rclcpp/rclcpp.hpp"
#include "runtime_analysis_msgs/msg/callback_stats.hpp"
#include "runtime_analysis_msgs/msg/frame_event.hpp"
#include "runtime_analysis_msgs/msg/frame_event_batch.hpp"
#include "std_msgs/msg/bool.hpp"

namespace frame_tracing
{

inline constexpr char kEnableTopic[] = "/runtime_analysis/enable";
inline constexpr char kEventsTopic[] = "/runtime_analysis/events";
// Tracing stops this long after the last enable message
inline constexpr std::chrono::seconds kEnableTimeout{3};
inline constexpr std::chrono::milliseconds kFlushPeriod{100};
// Events are dropped beyond this (e.g. stalled node)
inline constexpr std::size_t kMaxBufferedEvents = 10000;
// Durations sent per callback and batch (the count covers all)
inline constexpr std::size_t kMaxDurations = 200;

using runtime_analysis_msgs::msg::CallbackStats;
using runtime_analysis_msgs::msg::FrameEvent;
using runtime_analysis_msgs::msg::FrameEventBatch;

namespace detail
{

template<typename T, typename = void>
struct HasHeader : std::false_type {};

template<typename T>
struct HasHeader<T, std::void_t<decltype(std::declval<T>().header.stamp)>>
  : std::true_type {};

inline builtin_interfaces::msg::Time to_time(int64_t ns)
{
  builtin_interfaces::msg::Time time;
  time.sec = static_cast<int32_t>(ns / 1000000000);
  time.nanosec = static_cast<uint32_t>(ns % 1000000000);
  return time;
}

inline bool is_zero(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec == 0 && stamp.nanosec == 0;
}

// Calls a subscription callback with the signature it has
template<typename MessageT, typename CallbackT>
void invoke(
  CallbackT & callback, const std::shared_ptr<const MessageT> & msg,
  const rclcpp::MessageInfo & info)
{
  using ConstPtr = const std::shared_ptr<const MessageT> &;
  using Info = const rclcpp::MessageInfo &;
  if constexpr (std::is_invocable_v<CallbackT &, ConstPtr, Info>) {
    callback(msg, info);
  } else if constexpr (std::is_invocable_v<CallbackT &, ConstPtr>) {
    callback(msg);
  } else if constexpr (std::is_invocable_v<CallbackT &, const MessageT &, Info>) {
    callback(*msg, info);
  } else if constexpr (std::is_invocable_v<CallbackT &, const MessageT &>) {
    callback(*msg);
  } else if constexpr (std::is_invocable_v<CallbackT &, std::unique_ptr<MessageT>, Info>) {
    callback(std::make_unique<MessageT>(*msg), info);
  } else if constexpr (std::is_invocable_v<CallbackT &, std::unique_ptr<MessageT>>) {
    callback(std::make_unique<MessageT>(*msg));
  } else if constexpr (std::is_invocable_v<CallbackT &, std::shared_ptr<MessageT>, Info>) {
    callback(std::make_shared<MessageT>(*msg), info);
  } else {
    static_assert(
      std::is_invocable_v<CallbackT &, std::shared_ptr<MessageT>>,
      "unsupported subscription callback signature");
    callback(std::make_shared<MessageT>(*msg));
  }
}

}  // namespace detail

// Collects the frame events and callback statistics of a node and sends them in
// batches on /runtime_analysis/events while the runtime analysis is enabled
class FrameTracer
{
public:
  explicit FrameTracer(rclcpp::Node * node)
  : node_(node), pid_(static_cast<uint32_t>(getpid()))
  {
    publisher_ = node->create_publisher<FrameEventBatch>(
      kEventsTopic, rclcpp::QoS(50).reliable());
    enable_ = node->create_subscription<std_msgs::msg::Bool>(
      kEnableTopic, rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Bool & msg) {
        enabled_until_ = msg.data ? steady_ns() + timeout_ns() : 0;
      });
    timer_ = node->create_wall_timer(kFlushPeriod, [this]() {flush();});
  }

  bool enabled() const {return steady_ns() < enabled_until_.load();}

  int64_t now_ns() const {return node_->get_clock()->now().nanoseconds();}

  // Counts a callback (with its duration) or a published message
  void count(uint8_t kind, const std::string & name, std::optional<int64_t> duration_ns)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    Counter & counter = counters_[{kind, name}];
    counter.count++;
    if (!duration_ns) {
      return;
    }
    counter.total_ns += *duration_ns;
    counter.max_ns = std::max(counter.max_ns, *duration_ns);
    if (counter.durations.size() < kMaxDurations) {
      counter.durations.push_back(static_cast<float>(*duration_ns / 1e6));
    }
  }

  template<typename HeaderT>
  void received(
    const std::string & topic, const HeaderT & header, int64_t start_ns, int64_t end_ns,
    const rclcpp::MessageInfo & info)
  {
    const auto & rmw_info = info.get_rmw_message_info();
    FrameEvent event;
    event.kind = FrameEvent::RECEIVED;
    event.topic = topic;
    event.frame_stamp = header.stamp;
    event.frame_id = header.frame_id;
    event.time = detail::to_time(start_ns);
    event.callback_end = detail::to_time(end_ns);
    event.source_time = detail::to_time(rmw_info.source_timestamp);
    event.delivered_time = detail::to_time(rmw_info.received_timestamp);
    add(std::move(event));
  }

  template<typename HeaderT>
  void published(const std::string & topic, const HeaderT & header)
  {
    FrameEvent event;
    event.kind = FrameEvent::PUBLISHED;
    event.topic = topic;
    event.frame_stamp = header.stamp;
    event.frame_id = header.frame_id;
    event.time = detail::to_time(now_ns());
    add(std::move(event));
  }

  // Sends the collected events (called by the timer)
  void flush()
  {
    FrameEventBatch batch;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      batch.events.swap(events_);
      for (auto & [key, counter] : counters_) {
        CallbackStats stats;
        stats.kind = key.first;
        stats.name = key.second;
        stats.count = counter.count;
        stats.total_ms = counter.total_ns / 1e6;
        stats.max_ms = static_cast<float>(counter.max_ns / 1e6);
        stats.durations_ms = std::move(counter.durations);
        batch.callbacks.push_back(std::move(stats));
      }
      counters_.clear();
    }
    if ((batch.events.empty() && batch.callbacks.empty()) ||
      !node_->get_node_base_interface()->get_context()->is_valid())
    {
      return;
    }
    batch.node = node_->get_fully_qualified_name();
    batch.pid = pid_;
    publisher_->publish(batch);
  }

private:
  struct Counter
  {
    uint32_t count = 0;
    int64_t total_ns = 0;
    int64_t max_ns = 0;
    std::vector<float> durations;
  };

  static int64_t steady_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  static int64_t timeout_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(kEnableTimeout).count();
  }

  void add(FrameEvent && event)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (events_.size() < kMaxBufferedEvents) {
      events_.push_back(std::move(event));
    }
  }

  rclcpp::Node * node_;
  uint32_t pid_;
  std::atomic<int64_t> enabled_until_{0};
  std::mutex mutex_;
  std::vector<FrameEvent> events_;
  std::map<std::pair<uint8_t, std::string>, Counter> counters_;
  rclcpp::Publisher<FrameEventBatch>::SharedPtr publisher_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// rclcpp::Node that reports frame events and callback statistics for the runtime
// analysis. create_subscription and create_wall_timer hide those of rclcpp::Node
class TracedNode : public rclcpp::Node
{
public:
  explicit TracedNode(
    const std::string & node_name, const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node(node_name, options), tracer_(std::make_shared<FrameTracer>(this)) {}

  TracedNode(
    const std::string & node_name, const std::string & namespace_,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node(node_name, namespace_, options), tracer_(std::make_shared<FrameTracer>(this))
  {}

  template<typename MessageT, typename CallbackT>
  typename rclcpp::Subscription<MessageT>::SharedPtr create_subscription(
    const std::string & topic_name, const rclcpp::QoS & qos, CallbackT && callback,
    const rclcpp::SubscriptionOptions & options = rclcpp::SubscriptionOptions())
  {
    auto topic = std::make_shared<std::string>(topic_name);
    // Held by pointer: rclcpp doesn't accept mutable lambdas
    auto user_callback = std::make_shared<std::decay_t<CallbackT>>(
      std::forward<CallbackT>(callback));
    auto subscription = rclcpp::Node::create_subscription<MessageT>(
      topic_name, qos,
      [tracer = tracer_, topic, user_callback](
        const std::shared_ptr<const MessageT> & msg, const rclcpp::MessageInfo & info)
      {
        if (!tracer->enabled()) {
          detail::invoke<MessageT>(*user_callback, msg, info);
          return;
        }
        const int64_t start = tracer->now_ns();
        detail::invoke<MessageT>(*user_callback, msg, info);
        const int64_t end = tracer->now_ns();
        tracer->count(CallbackStats::SUBSCRIPTION, *topic, end - start);
        if constexpr (detail::HasHeader<MessageT>::value) {
          if (!detail::is_zero(msg->header.stamp)) {
            tracer->received(*topic, msg->header, start, end, info);
          }
        }
      },
      options);
    *topic = subscription->get_topic_name();  // resolved name
    return subscription;
  }

  template<typename DurationRepT, typename DurationT, typename CallbackT>
  rclcpp::TimerBase::SharedPtr create_wall_timer(
    std::chrono::duration<DurationRepT, DurationT> period, CallbackT callback,
    rclcpp::CallbackGroup::SharedPtr group = nullptr, bool autostart = true)
  {
    const double period_s = std::chrono::duration<double>(period).count();
    char name[64];
    std::snprintf(name, sizeof(name), "timer %zu (%g s)", ++timers_, period_s);
    auto user_callback = std::make_shared<CallbackT>(std::move(callback));
    return rclcpp::Node::create_wall_timer(
      period,
      [tracer = tracer_, name = std::string(name), user_callback]() {
        if (!tracer->enabled()) {
          (*user_callback)();
          return;
        }
        const int64_t start = tracer->now_ns();
        (*user_callback)();
        tracer->count(CallbackStats::TIMER, name, tracer->now_ns() - start);
      },
      group, autostart);
  }

  // Records a message of a frame (with header) right before it is published
  template<typename MessageT>
  void trace_published(const std::string & topic, const MessageT & msg)
  {
    if (!tracer_->enabled()) {
      return;
    }
    tracer_->count(CallbackStats::PUBLISHER, topic, std::nullopt);
    if constexpr (detail::HasHeader<MessageT>::value) {
      if (!detail::is_zero(msg.header.stamp)) {
        tracer_->published(topic, msg.header);
      }
    }
  }

private:
  std::shared_ptr<FrameTracer> tracer_;
  std::size_t timers_ = 0;
};

}  // namespace frame_tracing

#endif  // FRAME_TRACING__TRACED_NODE_HPP_
