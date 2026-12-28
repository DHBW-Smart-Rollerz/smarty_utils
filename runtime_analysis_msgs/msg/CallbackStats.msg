# Copyright (c) 2026 Smart Rollerz e.V.
# All rights reserved.

# The callbacks of one subscription or timer of a node, or the messages of one
# publisher, since the previous batch. Unlike the FrameEvents, these cover all
# messages (also those without a header) and timers.

uint8 SUBSCRIPTION=0  # name: the topic
uint8 TIMER=1         # name: the timer callback and its period
uint8 PUBLISHER=2     # name: the topic (only count)

uint8 kind
string name
uint32 count       # callbacks (published messages)
float64 total_ms   # summed duration of the callbacks
float32 max_ms     # longest callback
float32[] durations_ms  # durations of the callbacks (the first ones if there are many)
