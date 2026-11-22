#!/usr/bin/sh
direction="${1:-left}"

if [[ "$direction" == "left" ]]; then
  direction_z="0.5"
elif [[ "$direction" == "right" ]]; then
  direction_z="-0.5"
fi
echo "tourne de 90 degre vers $direction"

ros2 topic pub -t 31 -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.0}, {angular: {x: 0.0, y: 0.0, z: $direction_z}}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.0}, angular: {z: 0.0}}}"
