# ME3600 Ball Balancer

Launch the simulator and start trying shit. Enter your own settings, run a trial, change them, and try again.

Requires MATLAB, Simulink, Simscape, and Simscape Multibody. Tested with MATLAB R2024b.

## Live version

Keep `launch_ball_balancer_live.m` and `ball_balancer_live.slx` together in `live_interactive/`.

From the repository folder, run:

```matlab
addpath('live_interactive')
launch_ball_balancer_live
```

1. Choose a static, circle, or diagonal goal.
2. Enter your numerator and denominator as numeric coefficient vectors, in descending powers of s.
3. Set the goal and initial conditions, then press **Start**.
4. Edit the numerator, denominator, or reference settings and click **Run again** to try another trial. The button turns light green when settings change.
5. Drag and release the ball to push it. Use **Pause** to stop temporarily, **Start** to continue, or **Reset** to restart the current trial.

The denominator must be nonzero, and the numerator degree cannot exceed the denominator degree. Entries must contain finite real numbers. Cancel a setup dialog to cancel the launch.

## Original version

Keep `launch_ball_balancer.m` and `ball_balancer_simscape.slx` together. From their folder, run:

```matlab
launch_ball_balancer
```

Enter your settings in the prompts. Use **Start** to view the result, then change settings and choose **Run again** to try another trial.
