# MPC Controller for PX4

ROS 2 translational MPC for PX4 External Attitude Mode. The current
runtime is a coupled 3D OCP-QP solved by HPIPM with BLASFEO.
PX4 owns the inner attitude/rate loops, motor allocation and flight-mode/arming
management. Mission items generate references; they do not send arm or land commands.

The algorithm below follows the current source and the YAML files loaded by
[`mpc_external_mode.launch.py`](ros2/launch/mpc_external_mode.launch.py).
C++ defaults can differ from the launch configuration.

## Current status

- Runtime solver: HPIPM + BLASFEO, built by default and linked to
  `mpc_controller_node`.
- Control loop: 100 Hz; prediction grid: 30 future transitions × 0.20 s;
  prediction horizon: 6.0 s.
- Reference contract: timed `p`, `v`, `a`, yaw and yaw-rate samples. The MPC
  command path no longer consumes a discrete waypoint-plan message.
- Mission execution: runtime load through
  `/reference_generator_node/load_and_start_mission`; mode selection and
  arming remain operator/PX4 responsibilities.
- The runtime solver is HPIPM. `make solver-replay` exports the same OCP-QP
  instances for HPIPM and available offline comparison backends.
- Command mapping: measured-tilt compensation → Euler roll/pitch → quaternion;
  normalized thrust uses the configured four-rotor model.
- Default UAV profile: `gz_x500`, total mass 2.064307692 kg, rotor coefficient
  `8.54858e-6`, maximum rotor speed 1000 rad/s.
- Build, test and flight results must be tied to a source revision and runtime
  configuration. This README does not establish SITL/HITL or flight validation.

### Flight performance dashboard

Record MPC telemetry during a run. Each recorder creates a unique file such as
`/tmp/mpc_controller_sim/flight_telemetry_<run_id>.csv` and an initial manifest;
starting another recorder never truncates an earlier run. On a clean shutdown,
it finalizes and archives the log, then generates a self-contained offline HTML report and
machine-readable metrics. `make dashboard` regenerates a report or compares
saved runs:

```bash
make record-start RECORDER_ENVIRONMENT=hitl  # or real; make sim records as sitl
make mission-start CONTROLLER=mpc MISSION_PATH=/absolute/path/mission.json
make record-stop
make dashboard LOG=logs/latest_flight.csv
make dashboard LOG=logs/run_a.csv COMPARE=logs/run_b.csv
# Include the latest deterministic offline solver replay when present:
make solver-replay QP_REPLAY_SAMPLES=8
make dashboard LOG=logs/latest_flight.csv
# Measured-only PX4 ULog replay is also supported:
python3 scripts/performance_dashboard.py path/to/flight.ulg
```

Open the generated `reports/<run_id>_dashboard.html` locally. The dashboard
contains a true 3D overview and an equal-scale XY replay. XY Play/Resume,
Pause, Reverse, ±1 second steps and the time slider move the vehicle/reference
markers and grow/shrink the flown trail. A faint full path is optional; missing
samples never borrow a future marker. Drag/scroll or use the toolbar to change
the 3D camera; `Reset camera` restores the overview. PNG export captures the
current view. Figures use thin measured lines, more visible dashed references,
a dark background, and stacked X/Y/Z position, velocity and acceleration plots.
The replay cursor, tracking plots and run comparison use the PX4 position
sample time when available. The cycle reference uses the controller timestamp;
preview uses that timestamp plus the recorded first-reference offset. Tracking
error shows signed X/Y/Z differences around zero and a separate 3D error norm.
Preview and cycle-time reference are hidden context traces available through
the legend.
`Save view` / `Load view` preserve replay time, camera, XY ranges, evaluation
interval, playback speed and full-path visibility for the same run. Parameter assessment lists
evidence-linked items to inspect; it does not auto-tune the controller.
The offline solver benchmark panel is independent of the flight run. It reads
`reports/solver_replay_latest.json` when that artifact exists, shows the QP hash,
scenario, solver availability, success counts, solve/setup percentiles, 9 ms
reference-budget misses and solution checks. The chart uses a log scale so
fast and slow backends remain visible together. Run a specific artifact with
`python3 scripts/performance_dashboard.py LOG --solver-benchmark PATH`.

`logs/latest_flight_manifest.json` records the source revision, dirty flag,
configuration contents/hashes, mission snapshots/events, run timestamps and log hashes.
Revision and configuration are captured at recording start; dirty work is
identified and relevant source files are hashed. Effective ROS parameters are
read asynchronously when their nodes are available and stored separately from
YAML. The assessment states when that evidence is incomplete. `logs/latest_flight_state.csv`
records `vehicle_state` independently of MPC output, so output gaps remain
visible. Set `RECORDER_ENVIRONMENT=hitl` or `real` when running `record-start`
outside SITL; environment is provenance, not proof of flight validation.

The reference horizon now includes a current-time sample `r0` for diagnostics,
followed by the same 30 future solver targets. The solver still fixes measured
`x0` and applies the first target to `x1`. Tracking metrics require measured
position and mission reference at the same PX4 position sample timestamp. When
source time is not synchronized, the report marks those metrics unavailable;
the current-cycle and first-future references remain useful visual context.
Rolling reference history supplies reference at delayed PX4 position timestamps;
sampling outside recorded reference coverage is rejected. Metrics count each
position sample once and require a known-active MPC mode. Error curves and
interval KPIs share this mask. Active aligned coverage uses active samples as
its denominator, and remains unavailable when there are none. Mode transitions
are latched, with a 1 Hz heartbeat and a 3 s recorder timeout.
The solver deadline comes from runtime readback when available, otherwise the
run's YAML snapshot (normally 9 ms). Missing deadline flags are reported as
unavailable unless durations can be evaluated against a known run deadline.
Requested collective specific force, PX4 thrust setpoint and motor commands
are distinct channels; no measured collective force is claimed.
Asynchronous channels require finite values and fresh source and reception
timestamps (default 0.25 s, configurable with recorder `--channel-max-age`).
Unknown clock domains and stale channels are blank, rather than zero.

Choose an evaluation interval above the plots to restrict tracking KPIs/error
curves. Solver cards and parameter assessment explicitly cover the full active
run. Comparisons use a unique recorded mission-start timestamp when available;
fallback origins are labeled and are not treated as evidence of matched missions.
Mission hashes, environment, revision, effective parameters and parameter
differences are shown below comparison curves. Gain directions are withheld
when alignment, actuator/status coverage or effective configuration is incomplete.

`make stop` waits for recorder finalization before terminating simulator groups.
If finalization exceeds the wait, it keeps the PID and asks for another
`make record-stop`; report failure never removes the original run. An interrupted
run retains its unique CSV and a manifest marked `recording`, and can be inspected
or regenerated explicitly. For isolated checks, use
`RECORDER_ARCHIVE_DIR=/absolute/path/to/test/logs` with `make sim`/`record-start`.
The vendored Plotly gl3d bundle keeps the HTML usable without network access.

Verification commands (source ROS and `install/local_setup.bash` first):

```bash
ctest --test-dir build/mpc_controller --output-on-failure
python3 -m pytest -q test/unit/scripts
# dashboard_ui_test.py additionally needs Playwright and Chromium;
# without Playwright it is skipped, so passing data tests does not certify the UI.
```

For HITL/real acceptance, record a short known mission with the intended runtime
parameters, verify clock synchronization, same-time tracking coverage, mode
transitions, source freshness, solver status and independent PX4 commands, then
check clean shutdown/archive/report generation. Inspect gap intervals and the
selected mission phase before tuning. SITL checks do not establish HITL or real
flight acceptance.

The dashboard layout takes inspiration from the results presentation in
[uav_gnc_ws](https://github.com/BrilliantCarrot/uav_gnc_ws) and the trajectory
presentation in [Drone-optimal-trajectory](https://github.com/Relo02/Drone-optimal-trajectory).
All runtime and metric definitions above are specific to this repository.

## 1. Runtime architecture

The default ROS launch starts four executables. The attitude executable
contains two nodes: `px4_attitude_mode_node` and `vehicle_state_bridge_node`.
`make sim` additionally starts PX4 SITL, Gazebo and the DDS agent.

```mermaid
%%{init: {"flowchart": {"curve": "linear", "htmlLabels": false}}}%%
flowchart LR
    PX4["PX4 SITL / FMU"] -->|VehicleLocalPosition\nVehicleAttitude\nVehicleAngularVelocity| Bridge["vehicle_state_bridge_node"]
    Bridge -->|VehicleState ENU/FLU| Ref["reference_generator_node"]
    Bridge -->|VehicleState ENU/FLU| MPC["mpc_controller_node"]
    Mission["Mission JSON"] --> Ref
    Ref -->|ReferenceTrajectory p/v/a/yaw| MPC
    Ref -->|ReferenceTrajectory| PID["pid_mode_node"]
    PID -->|TrajectorySetpoint NED| PX4
    MPC -->|ForceAttitudeSetpoint| Mode["px4_attitude_mode_node"]
    Mode -->|VehicleAttitudeSetpoint| PX4
    MPC -->|diagnostics| Logs["ROS topics / validation logs"]
    Mode <-->|External Mode registration| PX4
```

The authoritative data flow is:

```mermaid
%%{init: {"flowchart": {"curve": "linear", "htmlLabels": false}}}%%
flowchart TD
    Mission["Mission JSON"] --> Loader["RuntimeMissionLoader"]
    Loader --> Traj["MissionTrajectory + MissionProgressTracker"]
    Traj --> Ref["timed ReferenceTrajectory [p, v, a, yaw, yaw_rate]"]
    Ref --> Sampler["TrajectoryResampler (30 MPC stages over 6 s)"]
    Sampler --> QP["HPIPM coupled OCP-QP"]
    QP --> A1["first predicted acceleration a1"]
    A1 --> Thrust["Z acceleration + measured tilt → T/m"]
    Measured["Measured quaternion FLU → ENU"] --> Thrust
    Thrust --> Euler["XY acceleration + T/m + yaw → roll/pitch"]
    A1 --> Euler
    Euler --> Map["roll/pitch/yaw → quaternion"]
    Thrust --> Normalize["m(T/m) / (4 b omega_max²), clamp"]
    Map --> PX4["PX4 External Attitude Mode"]
    Normalize --> PX4
```

`MissionProgressTracker` is planner-side state only. It validates measured
acceptance, dwell and completion; it does not generate a second controller
command. The MPC optimizes jerk over the horizon and publishes the first
predicted acceleration. `pid_mode_node` samples the same reference at the
current time and sends position/velocity/acceleration feedforward to PX4;
its PID gains live inside PX4.

### Main interfaces

| Interface | Contract |
| --- | --- |
| PX4 → bridge | PX4 local position, attitude and angular velocity topics |
| `vehicle_state` | ENU position/velocity/acceleration, wxyz FLU→ENU attitude, yaw and validity/readiness |
| `reference_trajectory` | Timed position, velocity, acceleration, yaw, yaw-rate and tracking limits |
| `force_attitude_setpoint` | Requested acceleration, commanded world specific force, collective T/m, wxyz FLU→ENU attitude and ENU yaw-rate |
| `mpc_translational_output` | Acceleration command, first predicted acceleration, predictions and solver diagnostics |
| `/reference_generator_node/mission_completed` | Reference-side mission completion; it is not a landing command |

The bridge subscribes directly to:

```text
/fmu/out/vehicle_local_position_v1
/fmu/out/vehicle_attitude
/fmu/out/vehicle_angular_velocity
```

The internal project frame is ENU/FLU. Conversion to PX4 NED/FRD is kept at
the PX4 adapter boundary. The bridge uses PX4 local-position acceleration
directly after frame conversion; it does not derive acceleration from the
attitude or differentiate velocity. Angular velocity participates in state
admission; it is not an MPC state component.

`MpcTranslationalOutput.control_input` contains the downstream acceleration
command (or recovery acceleration), despite the older message comment calling
it optimizer `u0`. In the optimizer itself, `u0` is jerk.

## 2. Control loop and OCP-QP

The ROS callback runs at 100 Hz, independently from the sparse prediction
grid. The measured state is `x[0]`; the solver predicts `x[1] ... x[30]`.

```mermaid
%%{init: {"flowchart": {"curve": "linear", "htmlLabels": false}}}%%
flowchart TD
    State["Measured VehicleState"] --> Gate{"Admitted inputs and sampled horizon?"}
    Ref["Timed ReferenceTrajectory"] --> Gate
    Gate -->|No| Skip["No new MPC setpoint"]
    Gate -->|Yes| QP["Build / warm-start HPIPM OCP-QP"]
    QP --> Solve["Solve, then check deadline and limits"]
    Solve --> Check{"Valid result?"}
    Check -->|Yes| A1["Use first predicted acceleration a1"]
    Check -->|No| Recovery["Bounded recovery acceleration; reset solver"]
    A1 --> Map["Measured-tilt thrust + Euler attitude"]
    Recovery --> Map
    Map --> Valid{"Valid mapping?"}
    Valid -->|Yes| Publish["Publish ForceAttitudeSetpoint"]
    Valid -->|No| Skip
```

The physical state and command are:

```math
x=[p^T,v^T,a^T]^T\in R^9,\qquad u=[u_x,u_y,u_z]^T\in R^3
```

Per axis, the controller uses a triple integrator:

```math
\dot p=v,\qquad \dot v=a,\qquad \dot a=u
```

The input `u` is jerk in `m/s³`. The model contains no actuator time constant.
The optimizer returns `u0` as jerk. `LinearMPC` selects `a1`, the acceleration
component of the first predicted state, as the downstream command:

```math
a_{des}=a_1^*=a_{measured}+\Delta t_0 u_0^*
```

The mapper then computes attitude and collective specific force from `a_des`.
The measured acceleration is fed back each callback; the previous-input memory
stores the last successful optimal jerk. Desired yaw and yaw-rate come from the
first sampled horizon reference at `now + dt_first`; yaw is not an optimized
state or input in this translational QP.

The HPIPM problem augments the 9-state physical model with the previous input,
so each OCP state has dimension 12. The current structure has 31 state nodes,
30 jerk stages and 31 general constraint rows per active stage. It keeps
the OCP state in the problem instead of forming a separate condensed dense
matrix.

The cost contains:

- state tracking weights for position, velocity and acceleration;
- `R` jerk effort weights;
- jerk-rate weights on `u[k] - u[k-1]`;
- terminal weights on the last prediction node.

### Active limits

- Six-sided XY polygons for jerk, velocity and acceleration geometry.
- Hard XY/Z jerk, jerk-rate and predicted-acceleration limits over all 30 stages.
- Conservative tilt and collective-force constraints on the ideal predicted
  force `a[k+1] + [0,0,g]`, followed by a separate check of the mapped attitude.
- Mission and planner limits bound generated trajectory curves. The MPC solver
  uses the fixed hard bounds in `config/mpc.yaml` and `config/uav.yaml`;
  per-reference limits are not currently forwarded into the QP.
- The current HPIPM path does not allocate velocity or acceleration slack
  variables; the command envelope is hard and has no runtime slack-weight
  compatibility parameters.

The first valid command is mapped as:

```math
a_{des}=a_1^*,\qquad C=\frac{g+a_{des,z}}{\max(R_{measured,zz},0.5)}
```

`geometry_mapper.hpp` uses measured tilt to compute collective specific force
$C=T/m$, then maps desired XY acceleration and yaw to roll/pitch and a quaternion.
`ros2/attitude_mode_node.cpp` converts the resulting FLU/ENU command to PX4 FRD/NED
and normalizes thrust. PX4 owns the lower attitude/rate control loops.

### Admission, failure and timeout behavior

- Before the first state/reference, or when receipt age exceeds 0.25 s for state
  or 1.5 s for reference, the MPC node publishes no new setpoint. Entering a
  stale interval resets solver warm-start and jerk memory.
- Nonfinite measured p/v/a and unsampleable references also stop publication.
  With `strict_validation: false`, the additional validity-flag and measured
  Z-acceleration magnitude checks are disabled; freshness/finite checks remain.
- After an admitted solve fails, `ControlRuntime` generates recovery acceleration:
  $a_{xy}=-k_v v_{xy}$ and $a_z=k_{p,z}(p_{ref,z}-p_z)-k_v v_z$.
  XY is norm-clipped to 2.5 m/s²; Z is clipped to ±1.5 m/s². Recovery uses measured
  yaw and zero yaw-rate. The MPC solver and input memory are reset.
- An invalid mapper result suppresses the new attitude/thrust setpoint. Solver
  diagnostics are published before mapping and can still report a valid solve.
- The PX4 adapter sends a level FRD/NED attitude and model-derived hover thrust
  when no setpoint exists or its receipt age exceeds 0.5 s.
- The 9 ms budget is checked around a synchronous HPIPM solve. It rejects late
  results after HPIPM returns; it does not interrupt HPIPM or bound the entire
  ROS callback, mapping and publication time.

> **Source:** [`mpc_node.cpp`](ros2/mpc_node.cpp),
> [`control_runtime.cpp`](src/safety/control_runtime.cpp),
> [`fallback.cpp`](src/safety/fallback.cpp),
> [`hpipm_solver.cpp`](src/mpc/hpipm_solver.cpp),
> [`attitude_mode_node.cpp`](ros2/attitude_mode_node.cpp).

## 3. Mathematical formulation

This section describes the implemented plant model, reference generation,
OCP-QP cost and constraints, and acceleration-to-attitude/thrust mapping.
Equations follow the source files linked under each subsection.

### 3.1 Continuous-time plant model

The translational dynamics are a third-order integrator **per axis**
$i \in \{x, y, z\}$:

```math
\dot{p}_i = v_i, \qquad \dot{v}_i = a_i, \qquad \dot{a}_i = u_i
```

Stacking all three axes into vectors gives the 9-dimensional physical state
$x = [p^T,\; v^T,\; a^T]^T \in \mathbb{R}^9$ and the 3-dimensional control
input $u = [u_x,\; u_y,\; u_z]^T \in \mathbb{R}^3$. The control input has
units of $\text{m/s}^3$ and represents jerk.

> **Source:** [`linear_model.hpp`](include/model/linear_model.hpp) and
> [`linear_model.cpp`](src/model/linear_model.cpp).

### 3.2 Discrete-time state-space (ZOH discretization)

For a sampling period $\Delta t$, exact ZOH discretization gives
$x_{k+1} = A_d\,x_k + B_d\,u_k$
where $A_d \in \mathbb{R}^{9 \times 9}$ and $B_d \in \mathbb{R}^{9 \times 3}$:

```math
A_d =
\begin{bmatrix}
I_3 & \Delta t I_3 & \tfrac{1}{2}\Delta t^2 I_3 \\
0 & I_3 & \Delta t I_3 \\
0 & 0 & I_3
\end{bmatrix}
```

```math
B_d =
\begin{bmatrix}
\tfrac{1}{6}\Delta t^3 I_3 \\
\tfrac{1}{2}\Delta t^2 I_3 \\
\Delta t I_3
\end{bmatrix}
```

> **Source:** [`linear_model.cpp`](src/model/linear_model.cpp).

### 3.3 Augmented state (12 dimensions)

To penalize and constrain the **jerk rate** $\Delta u_k = u_k - u_{k-1}$
within the QP, the previous control input $u_{k-1} \in \mathbb{R}^3$ is
appended to the physical state, forming the augmented OCP state
$\tilde{x}_k \in \mathbb{R}^{12}$:

```math
\tilde{x}_k =
\begin{bmatrix}
p_x \\ p_y \\ p_z \\ v_x \\ v_y \\ v_z \\ a_x \\ a_y \\ a_z \\ u_{x,\text{prev}} \\ u_{y,\text{prev}} \\ u_{z,\text{prev}}
\end{bmatrix}
```

The augmented transition matrices are:

```math
\tilde{A} =
\begin{bmatrix}
A_d & 0_{9 \times 3} \\
0_{3 \times 9} & 0_{3 \times 3}
\end{bmatrix}
\in \mathbb{R}^{12 \times 12}
```

```math
\tilde{B} =
\begin{bmatrix}
B_d \\
I_3
\end{bmatrix}
\in \mathbb{R}^{12 \times 3}
```

The bottom-right zero block in $\tilde{A}$ and the $I_3$ in $\tilde{B}$ ensure
that after each step, the "previous input" slot is overwritten with the current
control: $u_{\text{prev},k+1} = u_k$.

> **Source:** [`hpipm_solver.cpp`](src/mpc/hpipm_solver.cpp) — `buildDynamics()`.

### 3.4 OCP-QP cost function

Define the physical-state tracking matrix:

```math
W=\operatorname{diag}(q_{xy,p},q_{xy,p},q_{z,p},
q_{xy,v},q_{xy,v},q_{z,v},q_{xy,a},q_{xy,a},q_{z,a})
```

Build $W_N$ in the same order using terminal weights `s_xy`, `s_z`.
Let $e_k=x_k-x_{ref,k}$ for future states
$k=1,\ldots,N$, $R_u=\operatorname{diag}(1.5,1.5,4)$, and
$R_\Delta=\operatorname{diag}(40,40,10)$.

Ignoring reference-only constants, the implemented objective is:

```math
J=\sum_{k=1}^{N-1}\alpha_k e_k^T W e_k+e_N^T W_N e_N
+\sum_{k=0}^{N-1}\left[u_k^T R_u u_k+
(u_k-u_{k-1})^T R_\Delta(u_k-u_{k-1})\right]
```

Here $u_{-1}$ is the previous successful jerk command.
$\alpha_k=\Delta t_{k-1}/\Delta t_{later}$ scales only nonterminal state
tracking. Input effort and input-difference penalties are not scaled by this
factor. There is no tracking penalty on measured $x_0$ and no input at stage $N$.

The configured tracking weights are:

- `q_xy = [80,550,2]`, `q_z = [200,350,2]` for position/velocity/acceleration.
- `s_xy = [100,600,4]`, `s_z = [300,400,4]` at the terminal state.

#### HPIPM matrix form

For stages $k=0,\ldots,N-1$, HPIPM uses:

```math
\ell_k=\frac12
\begin{bmatrix}\tilde{x}_k\\u_k\end{bmatrix}^T
\begin{bmatrix}Q_k&S_k^T\\S_k&R_k\end{bmatrix}
\begin{bmatrix}\tilde{x}_k\\u_k\end{bmatrix}
+q_k^T\tilde{x}_k+r_k^T u_k
```

- The physical-state block of $Q_0$ is zero; for $1\le k<N$ it is
  $2\alpha_k W$, and at $k=N$ it is $2W_N$.
- The previous-input block is $2R_\Delta$ for $k<N$ and zero at $N$.
- $R_k=2(R_u+R_\Delta)$ and $S_k=[0_{3\times9},-2R_\Delta]$ for $k<N$.
- $q_{k,0:8}=-2\alpha_k W x_{ref,k}$ for future nonterminal states;
  $q_{N,0:8}=-2W_N x_{ref,N}$. Other linear terms are zero.

Reference sample `reference[k-1]` targets physical state $x_k$. The terminal
state is tracked exactly once, with terminal weights.

> **Source:** [`hpipm_solver.cpp`](src/mpc/hpipm_solver.cpp)
> — `buildCost()` and `Problem::update()`.

### 3.5 Hexagonal XY constraints

The XY constraints form a regular hexagon inscribed in the configured norm
limit. Its circumradius is the configured limit $r$; its apothem is
$r\cos(\pi/6)\approx0.866r$. Thus the feasible norm does not exceed $r$.
Directional radial limits vary between $0.866r$ and $r$.

The 6-sided regular polygon is defined by 3 opposing half-plane pairs
($j = 0, 1, 2$). Each pair uses a normal direction:

```math
\mathbf{n}_j = \begin{bmatrix} \cos\theta_j \\ \sin\theta_j \end{bmatrix}, \qquad
\theta_j = \frac{2\pi j}{6}, \quad j = 0, 1, 2
```

The constraint for each pair is:

```math
\mathbf{n}_j^T \begin{bmatrix} u_x \\ u_y \end{bmatrix} \leq u_{\max,xy} \cdot \cos\!\left(\frac{\pi}{6}\right)
```

```math
-u_{\max,xy} \cdot \cos\!\left(\frac{\pi}{6}\right) \leq \mathbf{n}_j^T \begin{bmatrix} u_x \\ u_y \end{bmatrix}
```

XY velocity uses 6 full half-planes with normals rotated by $\pi/6$:

```math
\mathbf{n}_{v,j} = \begin{bmatrix} \cos(2\pi j/6+\pi/6) \\ \sin(2\pi j/6+\pi/6) \end{bmatrix}, \qquad
\mathbf{n}_{v,j}^T \begin{bmatrix} v_{x,k+1} \\ v_{y,k+1} \end{bmatrix} \leq v_{\max,xy} \cdot \cos\!\left(\frac{\pi}{6}\right), \quad j=0,\ldots,5
```

This places vertices at $v_x=\pm v_{\max,xy}$ while keeping the velocity
polygon inside the configured XY speed circle.

The velocity constraint is applied to the **next-step predicted velocity**
$v_{k+1} = A_d^{(v,:)} \tilde{x}_k + B_d^{(v,:)} u_k$, so it appears in both
the $C$ (state) and $D$ (input) constraint matrices.

The same six-sided geometry applies to predicted XY acceleration and to
jerk increments. Input and rate polygons use three double-sided rows; velocity,
acceleration and tilt use six upper-bound rows each.

> **Source:** [`hpipm_solver.cpp`](src/mpc/hpipm_solver.cpp) — `buildConstraints()`;
> [`hpipm_solver.hpp`](include/mpc/hpipm_solver.hpp) — `kPolygonSides = 6`.

### 3.6 Jerk-rate constraints

The jerk increment $\Delta u_k=u_k-u_{k-1}$ is constrained at every stage.
The configured jerk-rate limit has units m/s$^4$ and bounds
$\Delta u_k/\Delta t_k$. The augmented state stores $u_{k-1}$ in
$\tilde{x}_k[9{:}11]$.

**XY control rate** (hexagonal, 3 opposing pairs):

```math
-\dot{u}_{\max,xy}\, \Delta t \cdot \cos\!\left(\frac{\pi}{6}\right)
\;\leq\;
\mathbf{n}_j^T
\begin{bmatrix} u_{k,x} - u_{k-1,x} \\ u_{k,y} - u_{k-1,y} \end{bmatrix}
\;\leq\;
\dot{u}_{\max,xy}\, \Delta t \cdot \cos\!\left(\frac{\pi}{6}\right)
```

In the general constraint form $C_k \tilde{x}_k + D_k u_k$, the rate rows have:

- $C_k[j, 9] = -n_{j,x}$, $C_k[j, 10] = -n_{j,y}$ (extracts $-u_{k-1,xy}$)
- $D_k[j, 0] = n_{j,x}$, $D_k[j, 1] = n_{j,y}$ (extracts $+u_{k,xy}$)

**Z control rate** (scalar box):

```math
|u_{k,z} - u_{k-1,z}| \leq \dot{u}_{\max,z} \cdot \Delta t
```

The configured limits are $\dot{u}_{\max,xy} = 8\;\text{m/s}^4$ and
$\dot{u}_{\max,z} = 4\;\text{m/s}^4$.
The constraint uses the prediction step, not the measured callback interval.
With `dt_first=0.20`, the first-step jerk-increment norm is bounded by
1.6 m/s³ in XY and 0.8 m/s³ in Z, even though the callback target period is
0.01 s. This is a rate bound on the prediction grid.

> **Source:** [`hpipm_solver.cpp`](src/mpc/hpipm_solver.cpp) — rate rows in
> `buildConstraints()` and rate
> bounds in `Problem::update()`.

### 3.7 Tilt and thrust envelope constraints

The QP constrains the ideal predicted force $f_k=a_{k+1}+[0,0,g]^T$.
These constraints apply to the triple-integrator prediction. They do not
include measured tilt, attitude-loop dynamics or PX4 thrust saturation.
The downstream mapper validates its separately computed attitude.

#### Total tilt constraint (hexagonal approximation)

The tilt angle of the multirotor is the angle between the body-Z axis
(thrust direction) and the world vertical. For a desired specific force
$\mathbf{f} = [a_{k+1,x},\; a_{k+1,y},\; a_{k+1,z} + g]^T$:

```math
\phi = \arctan\!\left(\frac{\sqrt{a_{k+1,x}^2 + a_{k+1,y}^2}}{a_{k+1,z} + g}\right) \leq \phi_{\max}
```

A conservative inscribed-hexagon approximation uses six half-planes.
For each normal direction $j = 0, \ldots, 5$:

```math
n_{j,x}\, a_{k+1,x} + n_{j,y}\, a_{k+1,y}
\leq \tan(\phi_{\max}) \cdot \cos\!\left(\frac{\pi}{6}\right)
\cdot (a_{k+1,z}+g)
```

Because $a_{k+1}=A_a x_k+B_a u_k$, the tilt rows contain terms in both
$C_k$ and $D_k$. The configured maximum tilt is $\phi_{\max} = 45°$.

#### Collective specific force (vertical thrust) constraint

The predicted vertical acceleration is bounded to keep the collective
specific force within the motor capability:

```math
f_{\min} - g \;\leq\; a_{k+1,z} \;\leq\;
\sqrt{f_{\max}^2 - a_{\max,xy}^2} - g
```

where:

- $f_{\min} = 4.142\;\text{m/s}^2$ (configured lower vertical-force bound)
- $f_{\max} = 15.736\;\text{m/s}^2$ (configured ideal-force magnitude ceiling)
- $g = 9.80665\;\text{m/s}^2$

The upper Z bound reserves force for the full configured XY acceleration
limit (6 m/s²), even when a particular stage requests less XY acceleration.
Together with the acceleration polygon, it bounds the ideal force norm.
After solving, the solver also checks predicted total tilt, ideal force norm
and constraint violation. With current tolerances, the additional limit
tolerance is `50 * (1e-5 + 1e-5) = 0.001`.

> **Source:** [`hpipm_solver.cpp`](src/mpc/hpipm_solver.cpp)
> — tilt rows, thrust bounds and result validation;
> [`uav.yaml`](config/uav.yaml), [`mpc.yaml`](config/mpc.yaml).

### 3.8 Complete OCP-QP summary

Combining all components, the MPC solves the following OCP-QP at each control
cycle:

```math
\min_{\tilde{x}_{0:N},u_{0:N-1}}
\sum_{k=0}^{N-1}\left[
\frac12\begin{bmatrix}\tilde{x}_k\\u_k\end{bmatrix}^T
\begin{bmatrix}Q_k&S_k^T\\S_k&R_k\end{bmatrix}
\begin{bmatrix}\tilde{x}_k\\u_k\end{bmatrix}
+q_k^T\tilde{x}_k\right]
+\frac12\tilde{x}_N^T Q_N\tilde{x}_N+q_N^T\tilde{x}_N
```

subject to:

| Constraint | Equation | Count per stage |
|---|---|---|
| Dynamics | $\tilde{x}_{k+1} = \tilde{A}_k \tilde{x}_k + \tilde{B}_k u_k$ | 12 equalities |
| Initial state | $\tilde{x}_0 = [\text{measured};\; u_{\text{prev}}]$ | 12 fixed values at stage 0 |
| XY jerk polygon | $-r_{jerk}\leq\mathbf{n}_j^T u_{xy}\leq r_{jerk}$ | 3 double-sided |
| XY jerk-rate polygon | $-r_{rate}\leq\mathbf{n}_j^T (u_{xy}-u_{prev,xy})\leq r_{rate}$ | 3 double-sided |
| Z jerk-rate box | $\|u_z - u_{prev,z}\| \leq r_{rate,z}$ | 1 double-sided |
| Z jerk box | $\|u_z\| \leq u_{\max,z}$ | 1 double-sided |
| XY velocity polygon | $\mathbf{n}_{v,j}^T v_{xy,k+1} \leq r_{vel}$ | 6 upper |
| Z velocity box | $\|v_{z,k+1}\| \leq v_{\max,z}$ | 2 upper |
| XY acceleration polygon | $\mathbf{n}_j^T a_{xy,k+1} \leq r_{acc}$ | 6 upper |
| Z acceleration box | $\|a_{z,k+1}\| \leq a_{\max,z}$ | 2 upper |
| XY tilt polygon | based on $a_{k+1}+[0,0,g]^T$ | 6 upper |
| Z thrust box | $f_{\min}-g \leq a_{z,k+1} \leq \sqrt{f_{\max}^2-a_{\max,xy}^2}-g$ | 1 double-sided |
| **General constraints** | $C_k\tilde{x}_k+D_k u_k$, stages $0..N-1$ | **31 rows** |

The problem has $N = 30$ stages, $\Delta t = 0.20\;\text{s}$, giving a
prediction horizon of $6.0\;\text{s}$. HPIPM solves this OCP-QP with a
primal-dual interior-point method, targeting $9\;\text{ms}$ wall-clock time
with a warm start made by shifting the previous jerk sequence and propagating
states from the new measured state. Terminal stage $N$ has no extra general
rows; its physical limits are already encoded through the next-state rows
at stage $N-1$. A cold start is used after reset or an invalid solve.

### 3.9 Measured-tilt thrust compensation and Euler attitude mapping

The mapper receives the first predicted acceleration $a_1^*$ and desired yaw
in ENU, plus the measured Hamilton quaternion (wxyz) from `VehicleState.attitude`,
which maps body FLU to world ENU. The measured quaternion is normalized before use.

**Step 1 — Collective specific force from vertical acceleration and measured tilt:**

```math
c_m=\max(R_{measured,zz},0.5)
=\max(\cos\phi_m\cos\theta_m,0.5),\qquad
C=\frac{g+a_z^*}{c_m}\quad [\text{m/s}^2]
```

Here $C=T/m$; vehicle mass cancels from the acceleration-to-angle calculation.
The cosine floor limits tilt compensation to a factor of two.

**Step 2 — Desired roll and pitch from horizontal acceleration, collective force and yaw:**

```math
\phi_d=\arcsin\left(\frac{a_x^*\sin\psi_d-a_y^*\cos\psi_d}{C}\right),\qquad
\theta_d=\arcsin\left(\frac{a_x^*\cos\psi_d+a_y^*\sin\psi_d}{C\cos\phi_d}\right)
```

Nonpositive collective force and horizontal demands $\|a_{xy}^*\|\ge C$ are
rejected. The asin arguments are clamped to $[-1,1]$ for numerical roundoff.

**Step 3 — Quaternion and commanded force:**

```math
q_d=q_z(\psi_d)\,q_y(\theta_d)\,q_x(\phi_d),\qquad
\mathbf{f}_{cmd}=C\,R(q_d)\begin{bmatrix}0\\0\\1\end{bmatrix}
```

The normalized quaternion maps FLU to ENU. The mapper rejects commands whose
total tilt exceeds the configured limit; roll and pitch are not clipped separately.
`desired_specific_force_world_m_s2` reports $\mathbf{f}_{cmd}$, while
`desired_acceleration_m_s2` retains the requested MPC acceleration.

Because collective force uses measured tilt and attitude uses desired tilt,
the commanded vertical force need not equal $g+a_z^*$ during attitude transients.
The QP still constrains its ideal force vector $a_k+[0,0,g]^T$; the mapper checks
the resulting attitude separately and can reject a QP-feasible acceleration.

> **Source:** [`geometry_mapper.hpp`](include/adapters/geometry_mapper.hpp)
> — `compensatedCollectiveSpecificForce()`, `eulerAttitude()`,
> `sanitizeDesiredSpecificForce()`, `compute()`;
> [`mpc_node.cpp`](ros2/mpc_node.cpp) — `publishSetpoint()`.

### 3.10 PX4 thrust normalization

The live PX4 adapter uses vehicle mass and a four-rotor thrust model to map
collective specific force $C=T/m$ to normalized body-Z thrust (FRD):

```math
T_{max}=4b\omega_{max}^2,\qquad
T_{body,z}=-\operatorname{clamp}\left(\frac{m C}{T_{max}},0.25,0.95\right)
```

[`config/uav.yaml`](config/uav.yaml) declares mass, rotor coefficient, maximum
rotor speed and normalized thrust limits for `px4_attitude_mode_node`.
The active YAML matches the local `gz_x500` SDF: total mass
$m=2.064307692$ kg (body plus four rotors),
$b=8.54858\times10^{-6}$ N/(rad/s)$^2$, and $\omega_{max}=1000$ rad/s.
They imply $T_{max}=34.19432$ N and a model-based level-hover command of
about $-0.5920$. The collective envelope is 4.142..15.736 m/s$^2$, rounded
inward from the normalized thrust limits. These are nominal model values;
the delivered force also depends on PX4 actuator mapping, rotor dynamics
and attitude tracking. The external PX4 airframe and its persisted parameters
must provide compatible motor-speed/thrust compensation.
Without the YAML, C++ defaults still use the supplied position-hold node values.
PX4 HTE messages no longer change this mapping. Missing or stale setpoints
use a level-hover command derived from the same model with $C=g$.

The angle mapper continues to use the collective force before normalized
thrust saturation, as in the supplied node. Saturation can therefore make
the delivered force differ from the force used to calculate roll/pitch.

> **Source:** [`attitude_mode_node.cpp`](ros2/attitude_mode_node.cpp)
> — `sendSetpoint()`;
> [`geometry_mapper.hpp`](include/adapters/geometry_mapper.hpp)
> — `specificForceToBodyFrdZ()`.

### 3.11 ENU↔NED / FLU↔FRD frame conversions

The internal project frame is **ENU/FLU**. PX4 uses **NED/FRD**. The
conversion between frames is:

```math
\mathbf{v}_{NED} = C_{NED/ENU}\, \mathbf{v}_{ENU}, \qquad
C_{NED/ENU} = \begin{bmatrix}0 & 1 & 0\\1 & 0 & 0\\0 & 0 & -1\end{bmatrix}
```

```math
\mathbf{v}_{FLU} = C_{FLU/FRD}\, \mathbf{v}_{FRD}, \qquad
C_{FLU/FRD} = \begin{bmatrix}1 & 0 & 0\\0 & -1 & 0\\0 & 0 & -1\end{bmatrix}
```

The rotation matrix transforms as:

```math
R_{NED/FRD} = C_{NED/ENU}\, R_{ENU/FLU}\, C_{FRD/FLU}
```

Yaw conversion: $\psi_{NED} = \frac{\pi}{2} - \psi_{ENU}$, hence
$\dot{\psi}_{NED} = -\dot{\psi}_{ENU}$.

> **Source:** [`geometry_mapper.hpp`](include/adapters/geometry_mapper.hpp)
> — `fluEnuToFrdNed()`;
> [`geometry_mapper.hpp`](include/adapters/geometry_mapper.hpp)
> — `nedToEnu()`.

### 3.12 Quintic polynomial trajectory generation

Navigation segments between waypoints use **quintic (5th-degree) polynomial
splines** per axis, ensuring $C^2$ continuity (shared position, velocity and
acceleration at knots). For a segment of duration $T$ between boundary states
$(p_0, v_0, a_0)$ and $(p_f, v_f, a_f)$:

```math
p_i(t) = c_0 + c_1\, t + c_2\, t^2 + c_3\, t^3 + c_4\, t^4 + c_5\, t^5
```

The coefficients are determined by the 6 boundary conditions:

```math
\begin{aligned}
c_0 &= p_0 \\
c_1 &= v_0 \\
c_2 &= \tfrac{1}{2}\, a_0 \\
c_3 &= \frac{10\,\Delta p - 4\,\Delta v\, T + \tfrac{1}{2}\,\Delta a\, T^2}{T^3} \\
c_4 &= \frac{-15\,\Delta p + 7\,\Delta v\, T - \Delta a\, T^2}{T^4} \\
c_5 &= \frac{6\,\Delta p - 3\,\Delta v\, T + \tfrac{1}{2}\,\Delta a\, T^2}{T^5}
\end{aligned}
```

where:

```math
\Delta p = p_f - p_0 - v_0 T - \tfrac{1}{2} a_0 T^2, \quad
\Delta v = v_f - v_0 - a_0 T, \quad
\Delta a = a_f - a_0
```

The derivatives are:

```math
\begin{aligned}
\dot{p}_i(t) &= c_1 + 2c_2\, t + 3c_3\, t^2 + 4c_4\, t^3 + 5c_5\, t^4 \\
\ddot{p}_i(t) &= 2c_2 + 6c_3\, t + 12c_4\, t^2 + 20c_5\, t^3 \\
\dddot{p}_i(t) &= 6c_3 + 24c_4\, t + 60c_5\, t^2
\end{aligned}
```

#### Kinematic limit enforcement

The curve computes per-axis derivative extrema from endpoints and roots of
the next derivative. Z limits use these bounds directly. For XY, it first
combines the two axis bounds with `hypot`; if this conservative bound exceeds
a limit, it falls back to checking 33 uniformly spaced curve samples.
That fallback is a sampled XY check, not a proof of the continuous XY norm bound.

If any limit is violated:

```math
T \leftarrow 1.15 \cdot T
```

The duration is increased by this factor for up to 160 attempts, with a
minimum initial duration of 0.05 s and a maximum of 3600 s. Failure returns
`std::nullopt`. The following YAML values are planner caps; mission settings
can request tighter bounds:

| Quantity | XY limit | Z limit |
|---|---|---|
| Speed | $18\;\text{m/s}$ | $2.5\;\text{m/s}$ |
| Acceleration | $8\;\text{m/s}^2$ | $8\;\text{m/s}^2$ |
| Jerk | $6\;\text{m/s}^3$ | $6\;\text{m/s}^3$ |

> **Source:** [`polynomial_curve.hpp`](include/trajectory/polynomial_curve.hpp)
> — `TrajectoryCurve::make()` and `TrajectoryCurve::create()`;
> [`trajectory_generator.cpp`](src/trajectory/trajectory_generator.cpp)
> — planner limits applied to each mission leg.

### 3.13 Reference resampling for MPC horizon

The reference generator updates its timed trajectory topic at 100 Hz. Its
trajectory points are spaced by 0.20 s. The MPC independently resamples the
trajectory into one current-time diagnostic point and $N = 30$ future
prediction points with linear interpolation:

```math
t_0^{\text{current}} = t_{\text{now}},\qquad r_0 = r(t_{\text{now}})
```

The solver's future targets retain their existing timing:

```math
t_k^{\text{ref}} = t_{\text{now}} + \sum_{i=0}^{k} \Delta t_i, \qquad k = 0, \ldots, N{-}1
```

where $\Delta t_0 = \Delta t_{\text{first}} = 0.20\;\text{s}$ and
$\Delta t_{i>0} = \Delta t_{\text{later}} = 0.20\;\text{s}$.

For each sample time $t_k^{\text{ref}}$, position, velocity, acceleration, yaw
and yaw-rate are linearly interpolated between the two nearest published
trajectory points. Yaw interpolation uses the shortest angular difference:

```math
\Delta\psi = \text{atan2}(\sin(\psi_2 - \psi_1),\; \cos(\psi_2 - \psi_1))
```

If the sample time exceeds the trajectory duration and `hold_after_end` is set,
the last position is held with zero velocity, acceleration and yaw-rate.

> **Source:** [`reference_provider.hpp`](include/reference/reference_provider.hpp)
> — `TrajectoryResampler::sampleValidatedHorizon()` and `sampleValidated()`;
> [`mpc_node.cpp`](ros2/mpc_node.cpp) — `elapsed` from the reference header stamp.

## 4. Mission and reference generation

Mission schema version 1 is parsed by
[`mission_loader.cpp`](src/trajectory/mission_loader.cpp). The reference
generator publishes a timed `ReferenceTrajectory` at 100 Hz. Its preview
settings (`horizon_seconds: 30`, `sample_period_seconds: 0.2`) are not the MPC
prediction horizon; the MPC independently samples 30 points at 0.20 s.

The generator supports `takeoff`, navigation waypoints, `hold`,
`changeSettings`, `rtl` and `land` items. Navigation segments use bounded
smooth curves with shared position/velocity/acceleration at fly-through knots.
Takeoff, explicit hold, terminal waypoints, landing and RTL are stop targets.
`takeoff`, `land` and `rtl` here describe trajectory targets rather than direct
PX4 navigation commands. Local mission coordinates/headings are transformed
from the captured start pose/yaw by `MissionTrajectory`.
Yaw is kept from an explicit heading when supplied; otherwise it follows the
horizontal course and is limited by `maxHeadingRate`.

At runtime:

1. `make sim` starts with no mission and holds the latest admitted measured
   position/yaw.
2. The operator arms/takes off and selects `MPC Controller` or `PX4 PID` in
   QGroundControl.
3. The reference generator captures the current measured pose when External
   Mode becomes active.
4. `make mission-start` checks that the requested profile is the active mode,
   validates the file and atomically replaces the current mission.
5. A request addressed to the active mode first aborts the old mission. If
   readiness/loading/parsing then fails, the generator captures a measured hold
   once fresh control-ready feedback exists. Unsupported controller names or
   requests for an inactive mode are rejected before replacing the old mission.
6. On completion the reference generator holds the final reference and emits
   `mission_completed`. The active MPC mode consumes this signal and calls
   `completed(Success)` to notify PX4. The PID adapter has no corresponding
   completion subscription. PX4 decides the resulting mode behavior; the
   generator itself sends no arm/disarm/land command.

```bash
make sim
# Manually arm, take off and select MPC Controller in QGroundControl.
make mission-start CONTROLLER=mpc \
  MISSION_PATH="$(pwd)/config/missions/test_polynomia.json"
```

`CONTROLLER=px4_pid` selects the comparison adapter. It is a guard for the
active External Mode, not a hot switch between controller implementations.

## 5. Repository layout

The core is split from the ROS 2 adapters and trajectory subsystem:

```text
include/
  types.hpp, params.hpp              shared types and MPC parameters
  model/linear_model.hpp             exact ZOH triple-integrator model
  mpc/                               controller, QP storage and HPIPM wrapper
  trajectory/                        mission loading, tracking and generation
  reference/                         horizon extraction and resampling
  estimation/                        measured-state admission
  safety/                            runtime fallback and orchestration
  adapters/                          force, frame and state boundary mapping
src/
  model/, mpc/, trajectory/, safety/ core implementations
ros2/
  *_node.cpp                         thin ROS/PX4 adapters
  launch/                            ROS launch files
msg/                                  ROS message contracts
srv/                                  runtime mission-load service
config/                               uav.yaml, trajectory.yaml, mpc.yaml and missions
test/                                 unit, integration and system-test specifications
tools/                                offline benchmark and solver probes
third_party/
  blasfeo/                            pinned BLASFEO submodule
  hpipm/                              pinned HPIPM submodule
  px4_msgs/                           PX4 v1.17.0 message definitions
  px4-ros2-interface-lib/             px4_ros2_cpp release/1.17
```

The old discrete `MpcMissionPlan`/`MpcMissionWaypoint` interfaces are no
longer generated by CMake. The controller path uses `ReferenceTrajectory`.

## 6. Build and run

Requirements are ROS 2 Jazzy, Eigen, nlohmann-json, Gazebo and a PX4 checkout
matching the Makefile guard. `px4_msgs` v1.17 and `px4_ros2_cpp` from
`release/1.17` are pinned submodules and built with the package. The default
simulator profile is `gz_x500`; the default DDS port is 8889.

```bash
source /opt/ros/jazzy/setup.bash
git submodule update --init --recursive
make build
source install/local_setup.bash

make sim
make status
make logs
make stop
```

Useful overrides:

```bash
DDS_PORT=8890 make sim
GZ_GUI_QT_PLATFORM=wayland make sim
PX4_DIR=/path/to/PX4-Autopilot make sim
```

`make sim` preflights the ROS/PX4/Gazebo versions, starts PX4 SITL, Gazebo GUI,
Micro XRCE-DDS and the ROS launch file. It does not preload a mission and does
not arm the vehicle. `make stop` only targets processes tracked by this
Makefile; inspect `make status` if an older DDS agent owns a port.

Startup waits for a fresh `VehicleStatus` and an actual message-format DDS
request/reply before launching the modes. It reports success only after both
MPC and PX4 PID have completed registration and their nodes remain alive.
`HEADLESS=1` skips only the Gazebo GUI. If startup fails, inspect
`/tmp/mpc_controller_sim/ros.log` for compatibility/registration errors and
`/tmp/mpc_controller_sim/px4.log` for the PX4 DDS connection.

Direct launch, without simulator orchestration:

```bash
ros2 launch mpc_controller mpc_external_mode.launch.py
```

## 7. Mission files

Executable mission examples are in [`config/missions`](config/missions):

- `benchmark_square.json`: square with altitude changes and final hold.
- `benchmark_obstacle_slalom.json`, `benchmark_urban_canyon.json`: bypasses,
  turns and return paths.
- `test_polynomia.json`: waypoint approximation of a polynomial-style path at 5 m.
- `test_circle.json`, `test_figure_eight.json`, `test_vertical_helix.json`:
  curved paths represented by waypoint missions.
- `test_hover_step.json`, `test_precision_hover_box.json`: hover/position cases.
- `test_lane_change_*.json`, `test_sharp_zigzag.json`, `test_sprint_brake.json`,
  `test_speed_sweep.json`: transition and requested-speed cases.

Mission names and requested speeds define the scenarios. Tracking performance
requires recorded runs with mission and runtime-config provenance.

## 8. Configuration snapshot

The authoritative runtime values are split across
[`config/uav.yaml`](config/uav.yaml),
[`config/trajectory.yaml`](config/trajectory.yaml), and
[`config/mpc.yaml`](config/mpc.yaml):

| Group | Current value |
| --- | --- |
| Loop | `update_rate_hz: 100` |
| MPC grid | `dt_first: 0.20`, `dt_later: 0.20`, `N=30`, `6.0 s` |
| Deadline | `solver_deadline_seconds: 0.009`, `max_iterations: 50` |
| Model | $x=[p,v,a]$, $u=\mathrm{jerk}$, exact ZOH |
| XY weights | `q_xy [80,550,2]`, `s_xy [100,600,4]` |
| Z weights | `q_z [200,350,2]`, `s_z [300,400,4]` |
| Jerk weights | `R_xy 1.5`, `R_delta_xy 40`, `R_z 4`, `R_delta_z 10` |
| Speed limits | XY `18`, Z `3` m/s |
| Jerk limits | XY `6`, Z `3` m/s³ |
| Jerk-rate limits | XY `8`, Z `4` m/s⁴ |
| Trajectory generator caps | speed XY/Z `18/2.5`, accel XY/Z `8/8`, jerk XY/Z `6/6` |
| MPC hard bounds | speed XY/Z `18/3`, accel XY/Z `6/5`, jerk XY/Z `6/3`, jerk-rate XY/Z `8/4` |
| Ideal force/tilt envelope | `4.142..15.736` m/s², total tilt about `45°` |
| Attitude mapping | measured tilt for collective, Euler XY mapping, wxyz FLU→ENU quaternion |
| gz_x500 thrust model | mass `2.064307692` kg, `b=8.54858e-6`, `omega_max=1000` rad/s |
| PX4 thrust clamp | body-Z `[-0.95,-0.25]`; nominal level hover `-0.5920` |
| Recovery | velocity gain `1.0`, Z position gain `0.5`, XY/Z acceleration caps `2.5/1.5` m/s² |
| Adapter setpoint timeout | `0.5 s`, then level/model-derived hover |
| State admission | bridge timeout `0.25 s`, max skew `0.10 s`; MPC `strict_validation: false` |
| Measured Z-acceleration gate | threshold `5.0 m/s²` configured; magnitude check disabled while strict validation is false |
| State bridge / reference publication | 50 Hz / 100 Hz; trajectory sample spacing `0.20 s`; visualization 20 Hz |

Trajectory generator caps bound the generated mission curve and travel with the
reference message. The current [`ControlRuntime`](src/safety/control_runtime.cpp)
does not forward those per-reference limits to the MPC; HPIPM uses the fixed
hard bounds from `config/mpc.yaml` and `config/uav.yaml`.

The runtime uses the HPIPM coupled OCP-QP backend directly. There is no
runtime solver selector or ADMM compatibility parameter; benchmark output
reports the generic problem-update, warm-start and solve timings.

### Offline solver replay

Run `make solver-replay QP_REPLAY_SAMPLES=8`. The exporter uses the exact
HPIPM problem builder and writes all stage matrices, bounds, and a reference
solution to `/tmp/mpc_controller_solver_qp.json`. The Python replay assembles
the equivalent sparse QP and checks objective, constraints, and the first
input for CasADi/QRQP, OSQP, and Gurobi when their Python packages are
available. Missing packages are reported as unavailable. This host uses a
repo-local `.solver-venv` for the Python benchmark dependencies; `make
solver-replay` selects that interpreter when present. To recreate it:

```bash
python3 -m venv --system-site-packages .solver-venv
.solver-venv/bin/python -m pip install osqp gurobipy
make solver-replay QP_REPLAY_SAMPLES=8
```

Gurobi's pip license is restricted to non-production use and has a 200-variable
limit for a quadratic objective. Its offline adapter eliminates predicted
states, reducing this MPC QP to 90 control variables while retaining the same
objective and constraints; the replay checks its full reconstructed solution
against the exported HPIPM QP. The adapter uses one-thread primal simplex;
Gurobi condensing time is included in its setup time. No Gurobi code runs in
the ROS control callback.

The Python replay currently creates a fresh solver for each sample. It reports
setup and solve time separately and does not represent a warm-started runtime
backend. Python matrix assembly and data conversion are outside the reported
setup and solve timings. Scenario names describe the exported HPIPM input sequence; only
HPIPM uses its warm start in the `warm_*` cases. `make solver-replay` writes a
machine-readable result to `reports/solver_replay_latest.json`; p50/p95/p99
solve times include failed timed attempts, while success and constraint checks
are reported separately. An existing flight CSV lacks the full reference
horizon, previous input and solver limits and cannot reproduce these QPs.
Passing offline replay is a prerequisite for trying a solver in SITL; `make
sim` still drives the vehicle with HPIPM only.

## 9. Verification and validation status

Run the current package checks:

```bash
make build
ctest --test-dir build/mpc_controller --output-on-failure
git diff --check
```

The CMake suite covers PID reference handling, geometry/state mapping, runtime
control, mission loading/parsing, tracker acceptance, trajectory continuity,
reference sampling, limits, constraint layout and acceleration input envelope.
Passing unit/integration tests does not prove 100 Hz hard-real-time behavior,
full-scenario SITL, HITL or flight safety.

The Euler mapper and rotor normalization need current-revision validation
with the selected PX4 checkout, mission/config checksums and recorded ROS/PX4
logs. The configured 100 Hz timer and 9 ms solver budget are targets, not
measured real-time guarantees. Use the repository SITL/HITL procedures below
for scenario evidence; a host-only benchmark does not establish flight performance.

## 10. Reference documents

- [`test/system/sitl/README.md`](test/system/sitl/README.md) — SITL evidence
  requirements.
- [`test/acceptance/README.md`](test/acceptance/README.md) — acceptance
  criteria across SITL/HITL/flight.
- [`test/system/hitl/README.md`](test/system/hitl/README.md) — HITL procedure
  and prerequisites.
- [`tools/mpc_solver_benchmark.cpp`](tools/mpc_solver_benchmark.cpp) — opt-in
  deterministic solver benchmark.
