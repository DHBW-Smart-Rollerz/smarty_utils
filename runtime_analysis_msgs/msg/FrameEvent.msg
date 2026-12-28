# Copyright (c) 2026 Smart Rollerz e.V.
# All rights reserved.

# One step of a camera frame in a node: a message of the frame was received or
# published. The frame is identified by the header of the message (stamp = capture
# time of the camera image, see "Frame timestamps" in the state_msgs README).

uint8 RECEIVED=0   # a subscription callback started for a message of the frame
uint8 PUBLISHED=1  # a message of the frame was published

uint8 kind
string topic

# Header stamp and frame id of the message (identify the frame)
builtin_interfaces/Time frame_stamp
string frame_id

# RECEIVED: start of the callback, PUBLISHED: right before publish()
builtin_interfaces/Time time

# RECEIVED only (zero otherwise):
builtin_interfaces/Time callback_end    # end of the callback
builtin_interfaces/Time source_time     # the publisher's middleware wrote the message
builtin_interfaces/Time delivered_time  # this process received the message
