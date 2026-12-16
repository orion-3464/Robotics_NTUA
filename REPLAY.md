# Codex-assisted numerical replay · Robotics experiments · Geometry and sensor edge cases

## Three-axis industrial arm

![Joint coordinates and rates](assets/result.png)

A simplified KUKA-type geometry freezes the wrist. The tool travels between (50, −5, 85) and (70, 5, 85) cm using a cosine timing law. A radial distance from hypot avoids division by zero at y = 0. Two inverse branches use the law of cosines. Independent forward kinematics reconstructs the tool from link lengths with numerical error below 1e−10 cm. Rates are differentiated against seconds. Joint limits and full six-axis pose recovery are outside scope.

## Mobile robot

![Synthetic range sweep](assets/sonar.png)

A synthetic sweep explores reciprocal steering at short range. The 2 rad/s cap is illustrative. Invalid readings return zero yaw command. No translational controller or hardware safety response is modeled.

![Estimated position during a yaw dropout](assets/estimation.png)

A planar EKF integrates biased speed and yaw rate, wraps angular innovations and uses the Joseph covariance update. On a seeded 20 s unit circle with a two-second yaw dropout, position RMSE is 0.0323 m. This synthetic test cannot validate the original IMU integration. Absolute position drift remains unobservable from yaw alone.

The arm model follows Nikolaos Kordas’s individual robotics exercise. Mobile experiments revisit joint coursework by Nikolaos Kordas and Dimitrios Pantazis. The original project was developed jointly throughout. This replay runs without ROS.

## Reproduce locally

Tested on Linux with Python 3.13.5. From this repository in a clean virtual environment, run

```bash
python -m pip install -r requirements.txt
python -m unittest -v
python demo.py
```

The demo prints numerical results and regenerates plots in `assets/`. The workflow runs the Python checks only. The workflow does not run coursework files. The code, tests and documentation in this revision were developed with Codex assistance.
