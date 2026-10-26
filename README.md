# ME3600 Ball Balancer

An interactive MATLAB/Simulink and Simscape Multibody simulation inspired by the [Quanser 2-DOF Ball Balancer](https://www.quanser.com/products/2-dof-ball-balancer/). Students tune one shared X/Y PID controller to hold a position or track a circle or diagonal. A dashboard combines the simulated motion, applied motor voltages, and position errors.

This README describes the **current two-file student version**. The mathematical model has two parts: voltage-driven servo dynamics prescribe the plate motion, and Simscape computes the free ball's motion, including contact, slip, impacts, and flight. The familiar rolling-ball equation is a useful control approximation, rather than the equation used during every phase of the 3D simulation.

## 1. Files and requirements

Keep these two files together:

| File | Purpose |
|---|---|
| `launch_ball_balancer.m` | Student launcher, setup dialogs, simulation helpers, and dashboard; all runtime functions are in this file. |
| `ball_balancer_simscape.slx` | Physical model, controllers, reference generators, sensors, and actuator cutoff. |

Requires MATLAB, Simulink, Simscape, and Simscape Multibody. Developed and tested with **R2024b**. QUARC and Control System Toolbox are not required to run this student version. The `.slx` file is already built; no builder script is needed.

## 2. Coordinates and physical parameters

Use metres, seconds, kilograms, radians, and volts in equations and scripted scenarios. The interactive dialogs use **mm** and **mm/s** for positions and velocities.

- $X,Y,Z$: world coordinates; positive $Z$ points upward.
- $x,y,z_p$: ball-centre coordinates relative to the plate's centre frame.
- $\theta_x,\theta_y$: servo load-gear angles.
- $\alpha_x,\alpha_y$: tilt coordinates chosen so positive tilt accelerates a rolling ball toward positive $x$ or $y$ in the one-axis approximation.
- $V_x,V_y$: applied motor voltages.

| Quantity | Symbol | Current value |
|---|---|---:|
| Ball mass | $m$ | $0.0027\ \mathrm{kg}$ |
| Ball radius | $r$ | $0.020\ \mathrm{m}$ |
| Ball principal moment of inertia | $J_b$ | $7.2\times10^{-7}\ \mathrm{kg\,m^2}$ |
| Gravity | $g$ | $9.81\ \mathrm{m/s^2}$ |
| Square plate side length | $L$ | $0.275\ \mathrm{m}$ |
| Plate thickness | $h_p$ | $0.008\ \mathrm{m}$ |
| Plate mass | $m_p$ | $0.5\ \mathrm{kg}$ |
| Plate pivot height | $Z_0$ | $0.200\ \mathrm{m}$ |

The orange ping-pong ball is approximated as a uniform, thin hollow spherical shell:

$$
J_b=\frac{2}{3}mr^2.
$$

The plate is initially level. If the release clearance is $c_0$, the initial world height of the ball's centre is

$$
Z(0)=Z_0+\frac{h_p}{2}+r+c_0=0.224+c_0.
$$

Clearance is the gap below the ball, not the ball-centre height. Initial ball spin is zero. The ball is rigid; shell deformation, aerodynamic drag, and spin-dependent lift are not modeled.

### Equation constants and approximate numerical values

The tables below collect the constants used in the equations. Values are **configured simulation values**, rounded where appropriate for readability; they are not measurement tolerances or a claim of hardware calibration. The geometry/ball constants $m,r,J_b,g,L,h_p,m_p,Z_0$ are listed immediately above. The servo gain and time constant come from the reference equations supplied for this project; linkage, voltage-limit, and contact settings are teaching-model assumptions.

**Actuator and controller constants**

| Symbol | Meaning | Approximate value | Units / interpretation |
|---|---|---:|---|
| $K$ | Motor voltage-to-speed constant | $1.53$ | $\mathrm{rad/(V\,s)}$ |
| $\tau$ | Servo time constant | $0.0248$ | s, or 24.8 ms |
| $k_\ell$ | Linkage ratio $2r_{\mathrm{arm}}/L$ | $0.25$ | Dimensionless |
| $r_{\mathrm{arm}}$ | Arm radius implied by the chosen ratio | $0.034375$ | m, or 34.375 mm; derived |
| $V_{\max}$ | Magnitude of the motor-voltage saturation bound | $5$ | V; applied bounds are -5 to +5 V |
| $\alpha_{\max}$ | Magnitude of the outer tilt-command bound | $0.0872665$ | rad, approximately 5 degrees |
| $N$ | Position-derivative filter pole | $12$ | $\mathrm{s^{-1}}$; filter time constant $1/N\approx0.08333$ s |

**Contact and numerical constants**

| Symbol | Meaning | Approximate value | Units / interpretation |
|---|---|---:|---|
| $k_n$ | Normal contact stiffness | $100$ | N/m |
| $c_n$ | Normal contact damping | $0.055$ | N·s/m |
| $w$ | Contact-force transition width | $0.0001$ | m, or 0.1 mm |
| $\mu_s$ | Static-friction coefficient parameter | $0.3$ | Dimensionless |
| $\mu_d$ | Dynamic-friction coefficient parameter | $0.2$ | Dimensionless |
| $v_c$ | Friction critical velocity | $0.02$ | m/s, or 20 mm/s |
| $h$ | Fixed integration step and cutoff sampling interval | $0.01$ | s, or 10 ms |
| $T_s$ | Camera sampling interval | $0.03$ | s, or 30 ms; approximately 33.33 Hz |
| $T_{\mathrm{delay}}$ | Camera measurement delay | $0.03$ | s; one camera sample |
| $T_{\mathrm{log}}$ | Signal logging interval | $0.01$ | s |
| $Z_{\mathrm{trip}}$ | World-height threshold for the actuator cutoff | $0$ | m; trigger is strictly $Z<0$ |

$\mu_{\mathrm{eff}}$ is **not a fixed constant**: the contact block calculates it from slip speed using $\mu_s,\mu_d,v_c$. Likewise, the smoothing factor $s(d,w)$ changes with penetration.

**Derived constants used in the rolling approximation**

| Expression | Meaning | Approximate value |
|---|---|---:|
| $J_b/(mr^2)$ | Thin-shell inertia ratio | $2/3\approx0.666667$ |
| $b=g/(1+J_b/(mr^2))$ | Rolling acceleration coefficient | $5.886\ \mathrm{m/s^2}$ |
| $b k_\ell$ | Gear-angle acceleration coefficient in $\ddot x=bk_\ell\sin\theta_x$ | $1.4715\ \mathrm{m/s^2}$ |
| $b k_\ell K$ | Numerator coefficient of the small-angle voltage-to-position transfer function | $2.251395\ \mathrm{m/(V\,s^3)}$, treating radians as dimensionless |
| $L/2-r$ | Conservative maximum target coordinate magnitude | $0.1175\ \mathrm{m}$, or 117.5 mm |
| $Z_0+h_p/2+r$ | Initial ball-centre height at zero release clearance | $0.224\ \mathrm{m}$ |

**Student-selected quantities are adjustable parameters, not universal constants.** $K_p,K_i,K_d$ each begin at zero in a new interactive experiment, with units rad/m, rad/(m·s), and rad·s/m, respectively. The reference centre $(c_x,c_y)$, amplitude $A$, period $T$, initial position/velocities, and clearance $c_0$ are chosen for each trial. Scripted scenarios that omit `Amplitude` or `Period` use $A=0.04$ m and $T=20$ s; interactive path amplitudes may be reduced to fit the chosen centre. For that example period, $\omega_r=2\pi/T\approx0.314159\ \mathrm{rad/s}$, rather than a fixed frequency for every experiment.

In the vector equations, $I_3$ is the $3\times3$ identity matrix and $\mathbf e_Z=[0,0,1]^T$ is the upward world unit vector. The mathematical constant $\pi\approx3.141593$ is used to convert cycle periods into angular frequency.

## 3. Governing equations of motion

### 3.1 Motor voltage to gear angle

Each axis uses the supplied servo model

$$
\tau\ddot\theta_i+\dot\theta_i=K V_i,
\qquad i\in\{x,y\},
$$

with

$$
K=1.53\ \mathrm{rad/(V\,s)},\qquad \tau=0.0248\ \mathrm{s}.
$$

Equivalently, with $\omega_i=\dot\theta_i$,

$$
\dot\theta_i=\omega_i,\qquad
\dot\omega_i=\frac{K V_i-\omega_i}{\tau},\qquad
\frac{\Theta_i(s)}{V_i(s)}=\frac{K}{s(\tau s+1)}.
$$

Voltage controls gear angular acceleration through this model; it is not an instantaneous plate-angle command. Electrical current dynamics and changes in motor motion caused by reaction loads are not included.

### 3.2 Gear angle to plate tilt

The linkage geometry is represented by

$$
\frac{L}{2}\sin\alpha_i=r_{\mathrm{arm}}\sin\theta_i,
\qquad
\sin\alpha_i=k_\ell\sin\theta_i,
\qquad
\alpha_i=f(\theta_i)=\arcsin(k_\ell\sin\theta_i).
$$

The chosen illustrative ratio is $k_\ell=2r_{\mathrm{arm}}/L=0.25$. For this plate, it implies $r_{\mathrm{arm}}=0.034375\ \mathrm{m}$; that dimension is an assumption, not a measured Quanser linkage.

The model drives each gimbal with consistent angle, velocity, and acceleration:

$$
\dot\alpha_i=f'(\theta_i)\dot\theta_i,\qquad
\ddot\alpha_i=f'(\theta_i)\ddot\theta_i+f''(\theta_i)\dot\theta_i^2,
$$

$$
f'(\theta)=\frac{k_\ell\cos\theta}{\sqrt{1-k_\ell^2\sin^2\theta}},\qquad
f''(\theta)=\frac{k_\ell(k_\ell^2-1)\sin\theta}{(1-k_\ell^2\sin^2\theta)^{3/2}}.
$$

The physical gimbal rotation is

$$
R=R_y(\alpha_x)R_x(-\alpha_y),\qquad
\mathbf p_C=\begin{bmatrix}0 \\ 0 \\ Z_0 \end{bmatrix}
+R\begin{bmatrix} x \\ y \\ z_p \end{bmatrix}.
$$

Here $R_x,R_y$ are standard right-handed rotation matrices and $\mathbf p_C$ is the ball-centre world position. The negative sign on the second gimbal implements the positive-downhill $y$ convention. Simscape solves the physical motion; the dashboard reconstructs this same pose from the logged signals.

<details>
<summary>3.3 Full ball dynamics, contact, and flight</summary>

The ball has free translation and rotation. Its Newton–Euler equations are

$$
m\ddot{\mathbf p}_C=-mg\mathbf e_Z+F_n\mathbf n+\mathbf F_t,
$$

$$
\mathbf J\dot{\boldsymbol\omega}
+\boldsymbol\omega\times(\mathbf J\boldsymbol\omega)
=\boldsymbol\rho\times(F_n\mathbf n+\mathbf F_t),\qquad
\mathbf J=J_b I_3.
$$

$\mathbf n$ points outward from the plate at contact, $\boldsymbol\rho$ runs from the ball centre to the contact point, and $\boldsymbol\omega$ is the ball's angular velocity. The contact-point slip velocity depends on both bodies:

$$
\mathbf v_s=(I_3-\mathbf n\mathbf n^T)
\left(\dot{\mathbf p}_C+\boldsymbol\omega\times\boldsymbol\rho-\mathbf v_{P,c}\right),
$$

where $\mathbf v_{P,c}$ is the velocity of the plate's contact point. This includes the plate's rotation.

The Spatial Contact Force block uses the documented smooth spring–damper law during penetration,

$$
F_n=s(d,w)(k_n d+c_n\dot d),
$$

and smooth stick–slip friction opposing $\mathbf v_s$, with magnitude

$$
\|\mathbf F_t\|=\mu_{\mathrm{eff}}(\|\mathbf v_s\|)\,|F_n|.
$$

Here $d$ is penetration, $w$ is the transition width, and $s$ ramps from zero to one across that width. The effective friction coefficient depends on slip speed. These are the block's built-in contact laws, not separately added forces. See the [MathWorks Spatial Contact Force documentation](https://www.mathworks.com/help/sm/ref/spatialcontactforce.html).

Current **fast-mode** contact settings are:

| Parameter | Value |
|---|---:|
| Normal stiffness $k_n$ | $100\ \mathrm{N/m}$ |
| Normal damping $c_n$ | $0.055\ \mathrm{N\,s/m}$ |
| Transition width $w$ | $10^{-4}\ \mathrm{m}$ |
| Static/dynamic friction coefficients | $0.3/0.2$ |
| Friction critical velocity | $0.02\ \mathrm{m/s}$ |

These deliberately soft, smoothed assumptions make the 0.01-second fast simulation practical. They change penetration, bounce, and low-speed slip; they are not a calibrated ball/plate material model. The finite plate geometry determines whether contact exists, including near its edges.

When the ball is airborne, $F_n=0$ and $\mathbf F_t=\mathbf0$, giving

$$
\ddot X=0,\qquad \ddot Y=0,\qquad \ddot Z=-g.
$$

Bounce emerges from contact integration. There is no separately imposed coefficient of restitution or prescribed ball trajectory.

</details>

### 3.4 Rolling approximation for control analysis

For one axis, assume maintained contact, no slip, and a stationary or slowly tilting plate. Let $\gamma$ be the ball's rolling angle and $F_t$ the resisting tangential-force magnitude. Then

$$
m\ddot x=mg\sin\alpha_x-F_t,\qquad
J_b\ddot\gamma=F_t r,\qquad
\ddot x=r\ddot\gamma.
$$

Eliminating $F_t$ and $\gamma$ gives

$$
\ddot x=\frac{mgr^2}{mr^2+J_b}\sin\alpha_x
=\frac{g}{1+J_b/(mr^2)}\sin\alpha_x
=\frac{3g}{5}\sin\alpha_x.
$$

The same derivation applies along $y$. Combining this with the linkage gives

$$
\ddot x=b k_\ell\sin\theta_x,\qquad
\ddot y=b k_\ell\sin\theta_y,\qquad
b=\frac{3g}{5}=5.886\ \mathrm{m/s^2}.
$$

For small angles, $\sin\theta\approx\theta$. Before closing the inner servo loop, the corresponding one-axis voltage-to-position approximation is

$$
\frac{X(s)}{V_x(s)}\approx
\frac{b k_\ell K}{s^3(\tau s+1)}
=\frac{2.251395}{s^3(0.0248s+1)}.
$$

This reduced equation is useful for understanding control design. It does **not** describe flight, impacts, appreciable slip, or all moving-plate coupling terms. Simscape already accounts for rotational inertia and friction; adding the rolling-resistance term again would double-count it.

## 4. Controller, sampling, and limits

### Shared outer position PID

Both axes use the student's same $K_p,K_i,K_d$. The controller output requests plate tilt, while an inner servo produces motor voltage. Therefore the student gains are **position-to-tilt gains**, not direct position-to-voltage gains.

For either coordinate $q\in\{x,y\}$, let $q_r$ be its reference and $q_m$ the sampled, delayed measurement. The implemented controller is

$$
e=q_r-q_m,\qquad
u=K_p e+I-d_D,\qquad
\alpha_r=\operatorname{sat}_{[-\alpha_{\max},\alpha_{\max}]}(u),
$$

$$
\dot\eta=N(q_m-\eta),\qquad
d_D=K_d N(q_m-\eta),\qquad N=12\ \mathrm{s^{-1}},
$$

$$
\dot I=K_i e+K_t(\alpha_r-u),\qquad K_t=2\ \mathrm{s^{-1}}.
$$

The derivative acts on measured position, with $\eta(0)=q(0)$, rather than differentiating reference steps. The tracking term unwinds the integral contribution when the requested tilt saturates. It does not provide separate tracking of inner motor-voltage saturation.

| Student gain | Units |
|---|---|
| $K_p$ | $\mathrm{rad/m}$ |
| $K_i$ | $\mathrm{rad/(m\,s)}$ |
| $K_d$ | $\mathrm{rad\,s/m}$ |

The requested tilt is limited to $\alpha_{\max}=0.0872665\ \mathrm{rad}$, approximately $5^\circ$. This command limit is not a modeled mechanical hard stop.

<details>
<summary>Inner gear-angle servo and voltage saturation</summary>

The requested gear angle and limited voltage are

$$
\theta_r=\arcsin\left(\frac{\sin\alpha_r}{k_\ell}\right),\qquad
V_{\mathrm{lim}}=\operatorname{sat}_{[-5,5]}
\left[k_{p,\mathrm{in}}(\theta_r-\theta)-k_{d,\mathrm{in}}\dot\theta\right].
$$

The fixed inner gains are

$$
k_{p,\mathrm{in}}=10.13071895\ \mathrm{V/rad},\qquad
k_{d,\mathrm{in}}=0.07581699\ \mathrm{V\,s/rad}.
$$

The nominal inner-loop design uses $\omega_{n,\mathrm{in}}=25\ \mathrm{rad/s}$ and $\zeta_{\mathrm{in}}=0.9$. Thus $2\zeta_{\mathrm{in}}\omega_{n,\mathrm{in}}=45\ \mathrm{s^{-1}}$ and $\omega_{n,\mathrm{in}}^2=625\ \mathrm{s^{-2}}$.

Ignoring saturation, they produce nominal gear-angle dynamics

$$
\frac{\Theta(s)}{\Theta_r(s)}=
\frac{Kk_{p,\mathrm{in}}}{\tau s^2+(1+Kk_{d,\mathrm{in}})s+Kk_{p,\mathrm{in}}}
=\frac{625}{s^2+45s+625}.
$$

Both motor saturation blocks use the model-workspace variable `motorVoltageLimit = 5`. This is an illustrative simulation limit, not a verified hardware rating. The linkage, inner servo, derivative filter, camera delay, and saturation must all be considered when tuning; the reduced rolling plant alone is not the complete closed loop.

</details>

### Sampling and integration

The physical model and continuous controller states are numerically integrated using **fixed-step `ode4` (Runge–Kutta), with $h=0.01\ \mathrm{s}$**. These are continuous-time controller blocks integrated at a fixed numerical step, not a separately designed digital PID.

Camera sampling is $T_s=0.03\ \mathrm{s}$, about 33.33 Hz, with one sample of measurement delay. Away from initialization,

$$
q_m(t)=q((k-1)T_s),\qquad kT_s\le t<(k+1)T_s.
$$

The first delayed value is initialized from the initial ball position. Signals are logged every 0.01 seconds. The camera is ideal apart from sampling and delay: no image processing, noise, or missed detections are simulated.

<details>
<summary>Ball-loss motor cutoff</summary>

Let $L_k$ be the latched loss flag at the 0.01-second sample times. The model implements

$$
L_0=0,\qquad L_{k+1}=L_k\lor[Z_k<0],\qquad
V_{i,\mathrm{applied}}=(1-L_k)V_{i,\mathrm{lim}}.
$$

The cutoff uses **world $Z$**, not plate-relative height. Both applied voltages become zero within one simulation step after the ball crosses below world $Z=0$ and stay zero for that trial. Starting a new simulation resets the latch. Zero voltage allows the modeled servo speed to decay according to its motor equation; it does not instantaneously lock the plate or end the simulation.

</details>

## 5. Reference trajectories

Let $(c_x,c_y)$ be the selected target or path centre, $A$ the radius or per-axis half-span, and $T>0$ the full-cycle period. Set $\omega_r=2\pi/T$.

**Static position — `GoalMode = 1`:**

$$
x_r(t)=c_x,\qquad y_r(t)=c_y.
$$

**Counterclockwise circle — `GoalMode = 2`:**

$$
x_r(t)=c_x+A\cos(\omega_r t),\qquad
y_r(t)=c_y+A\sin(\omega_r t).
$$

The circle begins on the centre's positive-$x$ side.

**Back-and-forth diagonal — `GoalMode = 3`:**

$$
x_r(t)=c_x+A\sin(\omega_r t),\qquad
y_r(t)=c_y+A\sin(\omega_r t).
$$

The diagonal runs between $(c_x-A,c_y-A)$ and $(c_x+A,c_y+A)$. Its total endpoint-to-endpoint distance is $2\sqrt2A$; sinusoidal timing gives smooth reversals. The ball starts tracking at the centre toward positive $x$ and $y$.

A conservative centre-coordinate bound is $L/2-r=0.1175\ \mathrm{m}$. Static goals must satisfy $|c_x|,|c_y|\le0.1175$. Moving paths must satisfy

$$
|c_x|+A\le0.1175,\qquad |c_y|+A\le0.1175.
$$

These constraints keep the requested path inside the usable region; they do not guarantee that an overshooting or poorly controlled ball stays on the plate. Faster reference motion generally increases tracking error.

## 6. Run an experiment

In MATLAB, change to the folder containing the two student files and run:

```matlab
[out, gains, app] = launch_ball_balancer;
```

1. **Choose the reference first:** static, circle, or diagonal.
2. Enter shared $K_p,K_i,K_d$. New interactive experiments default to **all zeros**; these are an untuned starting point, not recommended tracking gains.
3. Enter the target/path centre and initial X/Y, release clearance, and X/Y/Z velocities.
4. For moving paths, enter radius or half-span and full-cycle period.
5. After simulation, click **Start** in the dashboard to view the synchronized motion and signal cursors.

Cancelling a setup dialog cancels the run. Numeric entries must be finite real numbers; enter `0.5`, not an expression such as `1/2`. Zero, negative, and potentially destabilizing gains are accepted.

The model loads in the background. The launcher suppresses separate Simulink, Mechanics Explorer, and Scope windows and routes generated cache files to the temporary directory. Existing windows opened manually are not closed by the launcher. The dashboard reconstructs the recorded Simscape pose; it is not an embedded Mechanics Explorer or a second physics simulation. Ball spin is not drawn on its uniform sphere.

### Change settings without restarting MATLAB

- Edit Kp, Ki, Kd, or choose another reference and edit its path settings.
- **Run again turns light green** when settings differ from the displayed trial.
- Click **Run again** to perform a new simulation. It restarts from the same initial ball state and refreshes the same window. The green highlight clears after success; invalid entries leave the previous result intact.
- Click **Start** to view the new trial. During playback, the button becomes **Pause**. **Reset** returns playback to its beginning; it does not run the physics again.

Playback is at 1x speed. There is no time slider or playback-speed menu. For moving goals, dashboard reruns extend the duration when needed to include at least one selected reference cycle.

## 7. Function usage

### Interactive, explicit-gain, and scripted launches

```matlab
% Interactive: reference selection, gains, and initial-state dialogs.
[out, gains, app] = launch_ball_balancer;

% Skip dialogs and use the current model scenario with explicit shared gains.
% These example gains are illustrative, not a hardware tuning prescription.
[out, gains, app] = launch_ball_balancer([0.39 0.098 0.435]);
```

For a reproducible scripted experiment, supply a scenario in **SI units**:

```matlab
scenario = struct( ...
    'Goal',      [0 0], ...                 % static target or path centre [m]
    'Initial',   [0.03 0 0.03 0 0 0], ...   % [x y clearance vx vy vz], m and m/s
    'GoalMode',  2, ...                     % 1=static, 2=circle, 3=diagonal
    'Amplitude', 0.03, ...                  % radius / per-axis half-span [m]
    'Period',    20, ...                    % full reference cycle [s]
    'Duration',  40);                       % simulation stop time [s]

[out, gains, app] = launch_ball_balancer([0.39 0.098 0.435], scenario);
```

`Goal` and `Initial` are required when a scenario is supplied. Optional fields default to `GoalMode=1`, `Amplitude=0.04`, and `Period=20`. If `Duration` is omitted, the model's Stop Time is used. Set the initial launch duration to at least the period if you want to see a full moving-reference cycle. Initial XY is bounded by +/-0.1175 m and clearance by 0 to 0.2 m; positive initial Z velocity points upward.

Scripted launches skip setup dialogs and restore the model's previous gain/scenario settings afterward. Dashboard controls are initialized from the trial's recorded settings.

### Dashboard functions

The third output, `app`, provides these functions:

| Function | Action |
|---|---|
| `app.play()` | Start/resume 1x playback; equivalent to the dashboard's **Start** button. |
| `app.pause()` | Pause playback. |
| `app.seek(t)` | Programmatically inspect simulation time `t` in seconds; no slider is displayed. |
| `app.time()` | Return the current displayed simulation time. |
| `app.rerun()` | Simulate with the dashboard's current gains/reference fields. |
| `app.results()` | Return the latest successfully completed trial. |
| `app.close()` | Close the dashboard and delete its playback timer. |

For example:

```matlab
app.pause();
app.seek(5);
latest = app.results();
```

`out` and `gains` returned by the original launch are snapshots. After dashboard reruns, use `app.results()` to obtain the new data and `latest.runScenario.Gains` to obtain the gains actually used.

To replay an existing result without simulating again:

```matlab
[~, ~, app] = launch_ball_balancer('replay', latest);
```

The setup, validation, simulation, goal-generation, and dashboard helpers are **local functions inside `launch_ball_balancer.m`**, not separate functions students need to find or call. The launcher's `'setup'` and `'rerun'` actions support model/dashboard callbacks; use the interactive, numeric-gain, or replay forms above for normal work.

### Recorded outputs

`out` is a `Simulink.SimulationOutput`. Its principal logged signals are MATLAB `timeseries` objects:

| Signal | Meaning / units |
|---|---|
| `out.ballX`, `out.ballY` | Actual ball-centre position in the plate frame, m. |
| `out.ballHeight` | Ball-centre plate-frame Z coordinate, m; not release clearance. |
| `out.ballWorldZ` | Actual ball-centre world height, m; used by the cutoff. |
| `out.goalX`, `out.goalY` | Reference positions delivered to the controllers, m. |
| `out.plateAngleX`, `out.plateAngleY` | Downhill tilt coordinates before physical axis-sign conversion, rad. |
| `out.motorVoltageX`, `out.motorVoltageY` | Applied motor voltages after saturation and cutoff, V. |
| `out.actuatorVoltages` | Two-column X/Y applied-voltage signal, V. |
| `out.positionErrorsMm` | Two-column reference-minus-delayed-camera error signal, mm. |
| `out.actuatorsEnabled` | 1 while enabled, 0 after the latched cutoff. |
| `out.runScenario` | Struct recording `Gains`, `Goal`, `Initial`, `GoalMode`, `Amplitude`, and `Period`. |

Plot actual and desired X position using the latest trial:

```matlab
latest = app.results();
figure;
plot(latest.ballX.Time, 1000*latest.ballX.Data, ...
     latest.goalX.Time, 1000*latest.goalX.Data, '--');
xlabel('Simulation time (s)');
ylabel('X position (mm)');
legend('Ball', 'Reference');
grid on;
```

## 8. Interpretation and limitations

This is an educational simulation, not a calibrated Quanser digital twin or a hardware controller. The linkage ratio, voltage limit, contact coefficients, and material assumptions should be identified for any real apparatus. Motion-actuated gimbals follow the servo model; the model does not close a reaction-load/current loop around a detailed electromechanical drive.

The 0.01-second step and softened contact trade impact accuracy for computation speed. Sample delay, derivative filtering, finite plate geometry, voltage/tilt saturation, and slip can make the physical response differ from the ideal small-angle rolling model. A bounded plotted response alone is not a proof of stability, and stable regulation at one static target does not imply zero error when tracking a moving path.
