#!/bin/bash
source /opt/ros/jazzy/setup.bash

gz sim -s -r ~/lunar_nav_ws/worlds/lunar_experiment.sdf &
GZ_PID=$!

trap 'kill $(jobs -pr) 2>/dev/null' EXIT
trap 'exit 130' INT TERM

echo "Waiting for Gazebo..."

until gz service -l | grep -qx "/world/lunar/create"; do
    if ! kill -0 "$GZ_PID" 2>/dev/null; then
        echo "Gazebo failed to start."
        exit 1
    fi
    sleep 1
done

ros2 run ros_gz_sim create \
    -world lunar \
    -file ~/lunar_nav_ws/models/rover_ground_truth.sdf \
    -name lunar_rover \
    -x 0 -y 0 -z 2 || exit 1

ros2 run ros_gz_bridge parameter_bridge \
    '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
    '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
    '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' &

echo "Checking rover has spawned..."

until gz model --list | grep -q "lunar_rover"; do
    if ! kill -0 "$GZ_PID" 2>/dev/null; then
        echo "Gazebo server stopped."
        exit 1
    fi
    sleep 1
done

echo "Rover found. Opening Gazebo GUI..."

gz sim -g &

echo "Lunar simulation ready!"
wait "$GZ_PID"
