# frame_tracing

Frame tracing of C++ nodes for the runtime analysis, the counterpart of
`smarty_utils.frame_tracing` (Python). Header-only.

Derive the node from `frame_tracing::TracedNode` instead of `rclcpp::Node`:

```cpp
#include "frame_tracing/traced_node.hpp"

class MyNode : public frame_tracing::TracedNode
{
public:
  MyNode() : TracedNode("my_node") {...}
};
```

```cmake
find_package(frame_tracing REQUIRED)
target_link_libraries(my_node frame_tracing::frame_tracing)
```

While the runtime analysis is enabled, the node then reports

- the calls and durations of its subscription callbacks (`create_subscription`)
  and wall timers (`create_wall_timer`),
- a frame event for every received message with a header (the stamp identifies
  the camera frame, see "Frame timestamps" in the state_msgs README).

`publish()` of rclcpp can't be wrapped. A node that creates frames (e.g. the camera
driver) or wants its outputs in the frame events calls
`trace_published(topic, msg)` right before publishing. The rates of all topics are
measured by the runtime analysis anyway.

Only `create_subscription` and `create_wall_timer` called on the node itself are
traced (not those of `rclcpp::create_subscription(node, ...)` or of other node
interfaces).
