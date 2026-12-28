# Copyright (c) 2026 Smart Rollerz e.V.
# All rights reserved.

# The frame events and callback statistics of one node since its previous batch
# (sent about 10 times per second while the runtime analysis is enabled).

string node    # fully qualified node name
uint32 pid     # process of the node (for its CPU load)
FrameEvent[] events
CallbackStats[] callbacks
