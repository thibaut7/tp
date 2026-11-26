#!/bin/bash
#ros2 topic echo /chat std_msgs/msg/String
#ros2 topic info /chat
#ros2 topic pub --once /chat std_msgs/msg/String "{data: 'Hello World'}"
#ros2 topic pub -t 10 -r 10 /chat std_msgs/msg/String "{data: 'Hello World'}"
#ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}"
#ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.0}}}"
#ros2 service call /sound turtlebot3_msgs/srv/Sound "{value: 3}"
