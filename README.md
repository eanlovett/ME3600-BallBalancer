# ME3600-BallBalancer
An interactive MATLAB/Simulink ball-balancer simulation inspired by Quanser’s 2-DOF system. Features Simscape contact dynamics, an orange ping-pong ball, shared X/Y PID tuning, and static, circular, or diagonal position goals. A unified dashboard synchronizes 3D playback with motor-voltage and position-error plots.



# Start with the 3D physical model

The Simscape Multibody model is now built and tested. Open
`ball_balancer_simscape.slx` or run `out = launch_ball_balancer;` in MATLAB.
See [PING_PONG_GUIDE.md](PING_PONG_GUIDE.md) for the current ping-pong ball,
student scenario prompts and gain examples. See [SIMSCAPE_README.md](SIMSCAPE_README.md) for the earlier 3D scene, controls,
physical assumptions and verification. The material below documents the
original reduced Simulink model, which is retained for comparison.

# Quanser 2 DOF ball balancer: PID simulation starter

## Run

In MATLAB, change to this folder and run:

```matlab
build_ball_balancer
out = sim('ball_balancer_pid');
figure;
plot(out.positionX.Time, out.positionX.Data);
xlabel('Time (s)'); ylabel('X position (m)'); grid on;
```

The builder creates and saves `ball_balancer_pid.slx`, with separate X and Y subsystems. It refuses to overwrite an existing saved model. MATLAB and Simulink are required. QUARC and Control System Toolbox are not required for building or simulation. The model stores its parameters in its model workspace. Edit `parameters.m` before rebuilding, or edit `p` in Model Explorer for an existing model. MATLAB is unavailable in the authoring environment, so the builder has not been executed or validated in Simulink.

`python3 simulate_reference.py` runs a separate numerical check and writes CSV data and metrics in `results`. This uses a semi-implicit Euler scheme, not the Simulink solver, and is not a hardware validation. The Y example is the sign-reversed X example.

## Dynamic basis

Use SI units, radians, and plate-centered coordinates. Define positive tilt alpha as downhill in positive X, and beta as downhill in positive Y. These are slope coordinates, not automatically the mechanical roll/pitch signs. Identify signs from the actual encoders and camera before hardware use.

For a rolling sphere on a stationary inclined plane:

    m*a = m*g*sin(alpha) - F
    J*(a/r) = F*r
    a = b*sin(alpha),  b = g/(1 + J/(m*r^2))

For a homogeneous solid sphere, J = (2/5)*m*r^2, so b = 5*g/7 = 7.0071 m/s^2. Ball mass cancels. Hollow or nonuniform balls require their actual inertia ratio. The familiar g*sin(alpha) sliding-particle equation omits rotational inertia.

The simulation uses this reduced, finite-slope model independently on each axis:

    x_dot = vx
    vx_dot = b*sin(alpha) - c*vx
    y_dot = vy
    vy_dot = b*sin(beta) - c*vy

Here c [1/s] is an optional empirical viscous loss. This is a near-level control model, not a full nonlinear multibody model. It assumes no slip, maintained contact, gentle plate motion, negligible axis coupling and negligible ball reaction on the drive. It omits angular-rate/acceleration effects of the moving plate, linkage nonlinearities, Coulomb friction and impacts. Do not use it to claim large-angle or rapid-motion accuracy. A full moving-plate model requires actual gimbal geometry, rolling constraints and inertias; the public product page is insufficient for that derivation.

Linearizing about rest on a level plate gives:

    x_ddot = b*alpha,   y_ddot = b*beta
    X(s)/Alpha(s) = Y(s)/Beta(s) = b/s^2

With state z = [x vx y vy]' and input u = [alpha beta]':

    A = [0 1 0 0; 0 -c 0 0; 0 0 0 1; 0 0 0 -c]
    B = [0 0; b 0; 0 0; 0 b]
    C = [1 0 0 0; 0 0 1 0], D = zeros(2)

## Servo and linkage

Per axis, use an identified load-shaft model:

    tau*theta_ddot + theta_dot = K*V
    Theta(s)/V(s) = K/[s*(tau*s+1)]
    alpha = k_link*theta

This is a reduced DC motor model neglecting electrical inductance and explicit load torque. A more detailed identification can start from:

    L*i_dot + R*i + ke*G*theta_dot = V
    Jeq*theta_ddot + Beq*theta_dot = eta*G*kt*i - Tload

G is motor speed/load speed; Jeq and Beq are reflected to the load shaft. Eliminating current with L approximately zero and Tload approximately zero gives:

    Btotal = Beq + eta*G^2*kt*ke/R
    tau = Jeq/Btotal, K = (eta*G*kt/R)/Btotal

Identify K and tau for the mounted apparatus. Measure plate tilt versus servo angle to find k_link, including signs and cross-axis effects. The published lever/support lengths alone do not establish a complete linkage Jacobian. If cross-coupling matters, replace the scalar linkage with [alpha beta]' = H*[thetaX thetaY]' and allocate commands with the calibrated inverse H.

## PID architecture

For each axis:

    reference -> position PID -> tilt saturation -> inverse linkage
              -> servo PD -> voltage saturation -> servo -> linkage
              -> rolling-ball plant -> camera sample + delay -> position feedback

The servo angle has separate direct feedback. Position PID is implemented as a PI block minus a filtered derivative of the measured position:

    e = reference - measured_position
    d = Kd*N*s/(s+N) * measured_position
    raw_tilt = Kp*e + integral - d
    commanded_tilt = clip(raw_tilt, +/-tiltMax)
    integral_dot = Ki*e + Kt*(commanded_tilt - raw_tilt)

Simulink tracking mode receives commanded_tilt + d, so the PI block tracks its correct share of the saturated command. This avoids derivative kick on position reference steps and unwinds the integrator at the tilt limit. Inner PD uses filtered derivative on servo error and voltage saturation. It contains no integrator. Outer anti-windup currently covers tilt saturation; persistent inner voltage saturation or blocked actuators need additional actuator-tracking logic.

The starter gains are analytical estimates, not Quanser gains. With an ideal inner loop, no delay/filter and c=0, the position characteristic polynomial is:

    s^3 + b*Kd*s^2 + b*Kp*s + b*Ki

Match it to (s+a)*(s^2+2*zeta*wn*s+wn^2):

    Kd = (2*zeta*wn+a)/b
    Kp = (wn^2+2*zeta*wn*a)/b
    Ki = a*wn^2/b

The example uses wn=1.2 rad/s, zeta=0.9, a=0.4 rad/s, giving approximately Kp=0.329, Ki=0.0822, Kd=0.365. Units are rad/m, rad/(m*s), and rad*s/m. N=12 rad/s is the derivative filter pole.

The inner ideal PD polynomial is tau*s^2+(1+K*Kd_inner)*s+K*Kp_inner. Matching wn_inner=25 rad/s and zeta_inner=0.9 gives the starter inner gains. Filters, sampling and limits alter these pole-placement results; verify the complete loop.

Tune the servo loop first with the outer loop disconnected, then start outer control with Ki=0 and establish damped PD behavior. Add integral action slowly to remove bias. Retain substantially faster inner dynamics than outer dynamics. Evaluate both axes, disturbances, changed payload/inertia, camera noise, delay, and saturation before hardware deployment. Use smooth trajectory references for tracking tasks.

## Parameters and boundaries

Source-confirmed values used here: 0.275 m square plate and nominal 30 FPS full-resolution camera. Assumptions: solid sphere, radius 12.5 mm, linkage ratio 0.25, servo K=1.5 rad/s/V and tau=0.025 s, +/-5 V simulation limit, +/-5 degree tilt-command limit, zero rolling damping and one frame of processing latency. None of these assumed actuator values is a verified device specification.

The plant does not impose physical tilt stops or plate-edge collisions. A command limit is not a mechanical stop. Treat any result where abs(x) or abs(y) exceeds plateWidth/2-ballRadius as invalid (conservative edge criterion); a hardware implementation needs a ball-loss watchdog, encoder/voltage limits, and invalid-camera handling. The reference numerical check reports this edge criterion. The camera model uses exact positions sampled at 30 Hz with one Unit Delay; it does not simulate optical tracking failures or pixel calibration. `p.cameraDelay` documents that fixed one-frame assumption; changing latency requires modifying the delay implementation.

For real-time implementation, discretize the controller, run the outer update on valid camera frames, choose an inner rate supported by the DAQ, and replace simulated sensors/actuators with the appropriate QUARC blocks. The current model uses continuous controllers with sampled position feedback for offline simulation.

## Sources

- Quanser product details and specifications: https://www.quanser.com/products/2-dof-ball-balancer/
- MathWorks PID block and tracking mode: https://www.mathworks.com/help/simulink/slref/pidcontroller.html
- MathWorks anti-windup guidance: https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html

Equations and gains above are engineering derivations under stated assumptions, not a reproduction of Quanser's proprietary courseware.
