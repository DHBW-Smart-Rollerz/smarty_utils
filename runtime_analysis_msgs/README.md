# runtime_analysis_msgs

Messages of the runtime analysis (see the `runtime_analysis` package).

- `FrameEvent.msg`: one step of a camera frame in a node: a message of the frame was
  received (callback start and end, middleware timestamps) or published.
- `CallbackStats.msg`: the callbacks of one subscription or timer (count and
  durations) or the messages of one publisher of a node, for all messages, also
  those without a header.
- `FrameEventBatch.msg`: the frame events and callback statistics of one node,
  published on `/runtime_analysis/events` while the runtime analysis is enabled.
