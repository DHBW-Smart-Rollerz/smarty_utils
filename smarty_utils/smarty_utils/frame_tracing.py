"""Frame tracing for the runtime analysis.

`TracedNode` is a drop-in replacement for `rclpy.node.Node` (`SmartyNode` derives
from it). While the runtime analysis is enabled, it reports for every message with a
`header` that the node receives or publishes a `runtime_analysis_msgs/FrameEvent`:
when the callback started and ended, the middleware timestamps of the message, and
when a message was published. In addition, it counts all callbacks of its
subscriptions and timers (with their durations) and all published messages, also
those without a header (`runtime_analysis_msgs/CallbackStats`). Both are sent in
batches on `/runtime_analysis/events`.

The header stamp identifies the camera frame a message was derived from (see "Frame
timestamps" in the state_msgs README), so the runtime analysis can follow every
frame through all pipelines without knowing them in advance.

The runtime analysis node enables the tracing by publishing `True` on
`/runtime_analysis/enable` once per second. The nodes stop tracing a few seconds
after the last message, e.g. when the runtime analysis is stopped.
"""

from __future__ import annotations

import inspect
import os
import threading
import time
from typing import TYPE_CHECKING, Any

from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from runtime_analysis_msgs.msg import CallbackStats, FrameEvent, FrameEventBatch

if TYPE_CHECKING:
    from collections.abc import Callable, Mapping

    from rclpy.publisher import Publisher
    from rclpy.subscription import Subscription
    from rclpy.timer import Timer

ENABLE_TOPIC = "/runtime_analysis/enable"
EVENTS_TOPIC = "/runtime_analysis/events"
# Latched, so nodes started later get the current state at once
ENABLE_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
EVENTS_QOS = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
INTERNAL_TOPICS = {ENABLE_TOPIC, EVENTS_TOPIC}

ENABLE_TIMEOUT_S = 3.0  # tracing stops this long after the last enable message
FLUSH_PERIOD_S = 0.1
MAX_BUFFERED_EVENTS = 10_000  # events are dropped beyond this (e.g. stalled node)
MAX_DURATIONS = 200  # durations sent per callback and batch (count covers all)


def _time(ns: int) -> Time:
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def _header(msg: object) -> Any:
    """Return the header of a message if it has a stamp, else None."""
    header = getattr(msg, "header", None)
    stamp = getattr(header, "stamp", None)
    if stamp is None or (stamp.sec == 0 and stamp.nanosec == 0):
        return None
    return header


def _accepts_message_info(callback: Callable) -> bool:
    """Return True if rclpy would pass the MessageInfo to the callback."""
    try:
        inspect.signature(callback).bind(object())
    except TypeError:
        return True
    except ValueError:
        return False  # no signature (e.g. builtins)
    return False


class _Counter:
    """Callbacks (or published messages) of one subscription, timer or publisher."""

    __slots__ = ("count", "durations", "max_ns", "total_ns")

    def __init__(self) -> None:
        self.count = 0
        self.total_ns = 0
        self.max_ns = 0
        self.durations: list[float] = []

    def add(self, duration_ns: int | None) -> None:
        self.count += 1
        if duration_ns is None:
            return
        self.total_ns += duration_ns
        self.max_ns = max(self.max_ns, duration_ns)
        if len(self.durations) < MAX_DURATIONS:
            self.durations.append(duration_ns / 1e6)

    def as_msg(self, kind: int, name: str) -> CallbackStats:
        return CallbackStats(
            kind=kind,
            name=name,
            count=self.count,
            total_ms=self.total_ns / 1e6,
            max_ms=self.max_ns / 1e6,
            durations_ms=self.durations,
        )


class FrameTracer:
    """Collects the frame events of a node and sends them in batches."""

    def __init__(self, node: Node) -> None:
        """Create the enable subscription, the event publisher and the flush timer.

        Args:
            node: The traced node.
        """
        self._node = node
        self._enabled_until = 0.0
        self._lock = threading.Lock()
        self._events: list[FrameEvent] = []
        self._counters: dict[tuple[int, str], _Counter] = {}
        self._pid = os.getpid()
        self._publisher = node.create_publisher(
            FrameEventBatch, EVENTS_TOPIC, EVENTS_QOS
        )
        node.create_subscription(Bool, ENABLE_TOPIC, self._on_enable, ENABLE_QOS)
        node.create_timer(FLUSH_PERIOD_S, self.flush)

    @property
    def enabled(self) -> bool:
        """Return True while the runtime analysis is enabled."""
        return time.monotonic() < self._enabled_until

    def _on_enable(self, msg: Bool) -> None:
        self._enabled_until = time.monotonic() + ENABLE_TIMEOUT_S if msg.data else 0.0

    def now_ns(self) -> int:
        """Return the current time of the node clock in ns."""
        return self._node.get_clock().now().nanoseconds

    def _add(self, event: FrameEvent) -> None:
        with self._lock:
            if len(self._events) < MAX_BUFFERED_EVENTS:
                self._events.append(event)

    def count(self, kind: int, name: str, duration_ns: int | None = None) -> None:
        """Count a callback (with its duration) or a published message."""
        with self._lock:
            counter = self._counters.get((kind, name))
            if counter is None:
                counter = self._counters[(kind, name)] = _Counter()
            counter.add(duration_ns)

    def received(
        self,
        topic: str,
        header: Any,
        start_ns: int,
        end_ns: int,
        msg_info: Mapping | None,
    ) -> None:
        """Record that a callback for a message of a frame ran."""
        info = msg_info or {}
        self._add(
            FrameEvent(
                kind=FrameEvent.RECEIVED,
                topic=topic,
                frame_stamp=header.stamp,
                frame_id=header.frame_id,
                time=_time(start_ns),
                callback_end=_time(end_ns),
                source_time=_time(info.get("source_timestamp") or 0),
                delivered_time=_time(info.get("received_timestamp") or 0),
            )
        )

    def published(self, topic: str, header: Any, time_ns: int) -> None:
        """Record that a message of a frame was published."""
        self._add(
            FrameEvent(
                kind=FrameEvent.PUBLISHED,
                topic=topic,
                frame_stamp=header.stamp,
                frame_id=header.frame_id,
                time=_time(time_ns),
            )
        )

    def flush(self) -> None:
        """Send the collected events (called by the timer)."""
        with self._lock:
            events, self._events = self._events, []
            counters, self._counters = self._counters, {}
        if (events or counters) and self._node.context.ok():
            self._publisher.publish(
                FrameEventBatch(
                    node=self._node.get_fully_qualified_name(),
                    pid=self._pid,
                    events=events,
                    callbacks=[
                        counter.as_msg(kind, name)
                        for (kind, name), counter in counters.items()
                    ],
                )
            )

    def wrap_publisher(self, publisher: Publisher) -> None:
        """Make the publisher record the frame of every message it publishes."""
        publish = publisher.publish
        topic = publisher.topic_name

        def traced_publish(msg: Any) -> None:
            if self.enabled:
                self.count(CallbackStats.PUBLISHER, topic)
                header = _header(msg)
                if header is not None:
                    self.published(topic, header, self.now_ns())
            publish(msg)

        publisher.publish = traced_publish

    def wrap_callback(
        self, callback: Callable, topic_holder: dict[str, str]
    ) -> Callable:
        """Return a callback that records the frame of every message it gets."""
        wants_info = _accepts_message_info(callback)

        def traced_callback(msg: Any, msg_info: Mapping) -> Any:
            if not self.enabled:
                return callback(msg, msg_info) if wants_info else callback(msg)
            start = self.now_ns()
            try:
                return callback(msg, msg_info) if wants_info else callback(msg)
            finally:
                end = self.now_ns()
                topic = topic_holder["topic"]
                self.count(CallbackStats.SUBSCRIPTION, topic, end - start)
                header = _header(msg)
                if header is not None:
                    self.received(topic, header, start, end, msg_info)

        return traced_callback

    def wrap_timer_callback(self, callback: Callable, name: str) -> Callable:
        """Return a timer callback that counts its calls and durations."""

        def traced_callback() -> Any:
            if not self.enabled:
                return callback()
            start = self.now_ns()
            try:
                return callback()
            finally:
                self.count(CallbackStats.TIMER, name, self.now_ns() - start)

        return traced_callback


class TracedNode(Node):
    """`rclpy.node.Node` that reports frame events for the runtime analysis."""

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        """Initialize the node (same arguments as `rclpy.node.Node`)."""
        self._frame_tracer: FrameTracer | None = None
        super().__init__(*args, **kwargs)
        self._frame_tracer = FrameTracer(self)

    def create_publisher(
        self, msg_type: Any, topic: str, *args: Any, **kwargs: Any
    ) -> Publisher:
        """Create a publisher (see `rclpy.node.Node.create_publisher`)."""
        publisher = super().create_publisher(msg_type, topic, *args, **kwargs)
        if (
            self._frame_tracer is not None
            and publisher.topic_name not in INTERNAL_TOPICS
        ):
            self._frame_tracer.wrap_publisher(publisher)
        return publisher

    def create_subscription(
        self,
        msg_type: Any,
        topic: str,
        callback: Callable,
        *args: Any,
        **kwargs: Any,
    ) -> Subscription:
        """Create a subscription (see `rclpy.node.Node.create_subscription`)."""
        tracer = self._frame_tracer
        if (
            tracer is None
            or kwargs.get("raw")
            or inspect.iscoroutinefunction(callback)
            or topic in INTERNAL_TOPICS
        ):
            return super().create_subscription(
                msg_type, topic, callback, *args, **kwargs
            )
        holder = {"topic": topic}
        subscription: Subscription = super().create_subscription(
            msg_type, topic, tracer.wrap_callback(callback, holder), *args, **kwargs
        )
        holder["topic"] = subscription.topic_name
        return subscription

    def create_timer(
        self, timer_period_sec: float, callback: Callable, *args: Any, **kwargs: Any
    ) -> Timer:
        """Create a timer (see `rclpy.node.Node.create_timer`)."""
        tracer = self._frame_tracer
        if (
            tracer is not None
            and callback is not None
            and not inspect.iscoroutinefunction(callback)
        ):
            name = getattr(callback, "__qualname__", "timer")
            callback = tracer.wrap_timer_callback(
                callback, f"{name} ({timer_period_sec:g} s)"
            )
        return super().create_timer(timer_period_sec, callback, *args, **kwargs)
