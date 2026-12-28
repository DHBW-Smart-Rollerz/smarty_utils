import os
import time

import pytest

rclpy = pytest.importorskip("rclpy")

from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import Vector3Stamped  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from smarty_utils.frame_tracing import (  # noqa: E402
    ENABLE_QOS,
    ENABLE_TOPIC,
    EVENTS_QOS,
    EVENTS_TOPIC,
    TracedNode,
)
from std_msgs.msg import Bool, Header, Int16  # noqa: E402

from runtime_analysis_msgs.msg import (  # noqa: E402
    CallbackStats,
    FrameEvent,
    FrameEventBatch,
)

FRAME = Time(sec=100, nanosec=5)
STAMPED = Vector3Stamped(header=Header(stamp=FRAME, frame_id="camera"))


@pytest.fixture
def context():
    context = rclpy.Context()
    # Own domain: a running runtime analysis would enable the tracing
    rclpy.init(context=context, domain_id=100 + os.getpid() % 100)
    yield context
    rclpy.shutdown(context=context)


def spin(executor, condition, timeout=5.0):
    end = time.monotonic() + timeout
    while not condition() and time.monotonic() < end:
        executor.spin_once(timeout_sec=0.05)


def check_frame_events(batches):
    """Frame events for the messages with a header."""
    events = [e for b in batches for e in b.events]
    assert {b.node for b in batches} == {"/traced"}
    assert all(b.pid > 0 for b in batches)
    rx = [e for e in events if e.kind == FrameEvent.RECEIVED]
    tx = [e for e in events if e.kind == FrameEvent.PUBLISHED]
    assert len(rx) == 2  # both /in callbacks; the Int16 has no header
    assert all(e.topic == "/in" and e.frame_id == "camera" for e in rx)
    assert all(e.frame_stamp == FRAME for e in events)
    assert all(e.source_time.sec > 0 and e.delivered_time.sec > 0 for e in rx)
    assert [e.topic for e in tx] == ["/out"]


def check_callback_stats(batches):
    """Callback statistics cover all messages (also without header) and timers."""
    counts: dict[tuple[int, str], int] = {}
    for stats in (s for b in batches for s in b.callbacks):
        counts[(stats.kind, stats.name)] = (
            counts.get((stats.kind, stats.name), 0) + stats.count
        )
        assert len(stats.durations_ms) <= stats.count
    assert counts[(CallbackStats.SUBSCRIPTION, "/in")] == 2
    assert counts[(CallbackStats.SUBSCRIPTION, "/no_header")] == 1
    assert counts[(CallbackStats.PUBLISHER, "/out")] == 1
    timers = [n for k, n in counts if k == CallbackStats.TIMER]
    assert len(timers) == 1
    assert timers[0].endswith("(0.05 s)")


def test_traced_node_reports_frames_while_enabled(context):
    node = TracedNode("traced", context=context)
    analysis = rclpy.create_node("analysis", context=context)
    batches = []
    analysis.create_subscription(
        FrameEventBatch, EVENTS_TOPIC, batches.append, EVENTS_QOS
    )
    enable = analysis.create_publisher(Bool, ENABLE_TOPIC, ENABLE_QOS)

    received, with_info = [], []
    node.create_subscription(Vector3Stamped, "/in", received.append, 10)
    node.create_subscription(
        Vector3Stamped, "/in", lambda m, i: with_info.append(i), 10
    )
    node.create_subscription(Int16, "/no_header", lambda m: None, 10)
    out = node.create_publisher(Vector3Stamped, "/out", 10)
    ticks = []
    node.create_timer(0.05, lambda: ticks.append(1))
    source = analysis.create_publisher(Vector3Stamped, "/in", 10)
    plain = analysis.create_publisher(Int16, "/no_header", 10)

    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    executor.add_node(analysis)
    spin(executor, lambda: False, timeout=0.5)  # discovery

    # Disabled: messages are delivered, but nothing is reported
    source.publish(STAMPED)
    spin(executor, lambda: received, timeout=2)
    spin(executor, lambda: batches, timeout=0.5)
    assert received
    assert batches == []

    enable.publish(Bool(data=True))
    spin(executor, lambda: False, timeout=0.3)
    source.publish(STAMPED)
    plain.publish(Int16(data=1))
    out.publish(STAMPED)
    spin(executor, lambda: sum(len(b.events) for b in batches) >= 3)

    check_frame_events(batches)
    assert with_info  # still gets the info
    assert "source_timestamp" in with_info[-1]

    check_callback_stats(batches)
    assert ticks

    # Disabled again (e.g. the analysis stopped): nothing more
    enable.publish(Bool(data=False))
    spin(executor, lambda: False, timeout=0.5)  # incl. the last batch while enabled
    count = len(batches)
    out.publish(STAMPED)
    spin(executor, lambda: False, timeout=0.5)
    assert len(batches) == count

    executor.shutdown()
    node.destroy_node()
    analysis.destroy_node()
