# Lunar Rover Navigation and Mapping

Simulation testbed for robotic exploration and mapping in
high-contrast environments of the lunar south pole.

Developed as part of the Cranfield University MSc Astronautics
and Space Engineering Group Design Project.

## Current capabilities

- MARE-generated procedural lunar terrain
- Gazebo Harmonic simulation
- Lunar gravity and low-angle solar illumination
- Four-wheeled differential-drive rover
- Keyboard control
- ROS 2 Jazzy integration
- Wheel odometry

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic

## Launch

    bash scripts/launch_lunar.sh

## Drive

In a separate terminal:

    bash scripts/drive.sh

## Planned development

- Time-of-flight camera integration
- Stereo vision
- IMU and wheel odometry fusion
- EKF state estimation
- RTAB-Map 3D mapping
- Sensor degradation modelling
- Adaptive sensor switching
- Localisation and mapping performance evaluation

## Terrain

Procedurally generated using MARE Terrain Studio:
https://github.com/raulcastar/Unreal-Moon-Terrain-Generation

The terrain is vertically rescaled for initial development
and is not a geographically accurate lunar surface.
