# Robotics coursework · Arm kinematics and mobile navigation

## KUKA-type manipulator · Robotics I

**Nikolaos Kordas · NTUA**

I studied a six-axis arm with the wrist fixed. I planned a ten-second round trip between (50, −5, 85) and (70, 5, 85) cm and computed the first three joint angles analytically.

[Original MATLAB script](coursework/kuka.m) · [Report figures, pp. 14–17](FIGURES.md#kuka)

| Motion sequence | Joint angles |
|---|---|
| ![Arm configurations](assets/report/k17-arm.png) | ![Joint angles](assets/report/k16-angles.png) |

The animation draws the desired endpoint directly. It cannot verify the inverse solution independently. The original script uses `sqrt(1-c3)` where the cosine should be squared and divides by sin(q₁) at the y = 0 crossing. The velocity plots show differences per sample with a 1 ms step. The submitted code and figures retain these limitations.

## Mobile robot · Robotics II

**Nikolaos Kordas and Dimitrios Pantazis · NTUA**

We developed the controller, estimator and simulation analysis together. We used front sonar for PD speed control and two sonar ranges for steering. We integrated forward acceleration and corrected heading with IMU yaw in a planar extended Kalman filter.

[Original ROS 1 controller](coursework/robo2_mobile/scripts/follower.py) · [Launch file](coursework/robo2_mobile/launch/mobile_partA.launch) · [Report figures, pp. 2 and 5–6](FIGURES.md#mobile-robot)

| Estimated path · p. 6 | Gazebo scene · p. 6 |
|---|---|
| ![Estimated path](assets/report/m06-path.png) | ![Gazebo track](assets/report/m06-scene-a.png) |

![Sonar measurements and yaw command, p. 5](assets/report/m05-angular.png)

Short sonar readings produced spikes in the reciprocal steering law. The [command log](coursework/robo2_mobile/scripts/ang_vel.txt) records requested yaw rates. Actual angular velocity and position ground truth were not recorded in these files. The path is an estimate.

The course simulation environment is required for ROS execution. The controller opens its output files in write mode. Keep the [original logs](coursework/robo2_mobile/scripts/) separate on reruns.

[Separate Codex-assisted replay using synthetic inputs](REPLAY.md)

The ROS material includes course scaffolding. Package manifests with third-party contact details and the external simulation world are omitted.
