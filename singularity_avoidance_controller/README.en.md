# singularity_avoidance_controller — singularity avoidance controller

[한국어](README.md) | **English**

Where `singularity_analysis` **shows** singularities, this package **makes the robot avoid them**: a ros2_control controller written in C++.
It takes an end-effector velocity command (Twist) and produces joint commands that, near a singularity, block only the dangerous direction of motion and keep moving in the others.

> ⚠️ **Not yet tested on a real M0609.** What has and has not been checked is listed under [verification status](#verification-status).
> On the real robot, start with the emulator (`mode:=virtual`) and a low speed (`velocity_limit_factor: 0.1`), with the emergency stop in your hand.

## What it does

1. **Damped least squares (DLS)** — $\dot{q} = J^T (JJ^T + \lambda^2 I)^{-1} \dot{x}$. Damping is switched on only when the smallest singular value σmin drops below ε: $\lambda^2 = (1 - (\sigma_{min}/\varepsilon)^2)\lambda_{max}^2$.
   This is the same formula as in [`velocity_demo`](../docs/theory.md#속도-명령-폭주와-감쇠-최소제곱-dls); it keeps joint velocities from blowing up at a singularity.
2. **Singularity index damping (velocity damper)** — with DLS alone the speeds stay small but the arm still **passes straight through** the singularity (q5 crosses 0 and axes 4 and 6 flip).
   So when one of the analysis package's three indices $s$ (wrist · elbow · shoulder, 0 at the singularity, [derivation](../docs/theory.md#특이점-종류-분류)) enters its zone of influence,
   the rate at which it may decrease is limited.

   $$\dot{s} = \nabla_q s \cdot \dot{q} \;\ge\; b(s), \qquad
   b(s) = \begin{cases} -k\,\dfrac{(s - s_{stop})(s_{infl} - s_{stop})}{s_{infl} - s} & s_{stop} < s < s_{infl} \\[2mm] k_{esc}\,(s_{stop} - s) & s \le s_{stop} \end{cases}$$

   - $s_{stop}$ is the dashboard's "near singularity" boundary (wrist 0.10 ≈ 5.7°, elbow 0.10, shoulder 0.05 ≈ 3.9 cm); $s_{infl} = 3 s_{stop}$ is where the dashboard proximity is 0%.
   - The allowed approach speed shrinks to 0 at the boundary, so in continuous time the index never crosses it.
   - The joints cannot slow down faster than the acceleration limit, though, so at high speed it is too late to start slowing inside the zone of influence. Outside the zone, too, the approach is therefore kept below **the speed that can still be stopped in the remaining distance**, $\sqrt{2 \cdot 0.8\,a \cdot \text{remaining angle}}$ (`braking_bound`; $a$ is `max_joint_acceleration`, 0.8 leaves some reserve).
   - When the condition is violated, $\dot{q}$ is corrected so that **the hand's motion deviates least from the command** ($\min \|J(\dot{q} - \dot{q}_{dls})\|^2 + 0.1^2\|\dot{q} - \dot{q}_{dls}\|^2$). In other words **only the approaching component is removed; the rest (the safe directions) is kept**.
   - The smallest change in joint speed is the wrong choice. The elbow index depends on J3 alone, so only J3 would stop while its partner J2 kept turning, and the hand would swing sideways, where nobody commanded it ([before and after](#how-the-hand-moves-at-the-boundary)).
   - $k_{esc}$ (`escape_gain`) defaults to 0: starting inside the boundary, the arm does not move on its own without a command, it just does not go further in.
   - The joints that move each index are J5 (wrist), J3 (elbow) and J2·J3 (shoulder). Elbow and shoulder overlap at J3, so the constraints are not corrected one after another but solved **together**, along with the joint limits, as a small QP (`solve_constraints_in_task`; `solve_constraints` then enforces whatever is left over).
3. **Joint position limits** — speed towards a limit (minus a 0.05 rad margin) is reduced in proportion to the remaining distance, and also kept low enough to stop within that distance.
4. **Joint velocity limits** — URDF maximum speed × `velocity_limit_factor` (default 0.25). If exceeded, the whole vector is scaled by one factor so the direction is kept.
5. **Joint acceleration limits** — the change in speed per cycle is limited (default 5 rad/s²). All joints are reduced by one factor so the hand does not jerk sideways when starting. When this limit is hit, 2–4 are solved again together with it. If not everything can be satisfied, the acceleration limit wins and index damping is kept as far as possible.

If no command arrives for `command_timeout` (0.2 s), the command is treated as zero and the arm stops. With the `position` interface, the controller integrates its last command rather than the measured position, so the command does not sag.

## Architecture

### 1. Nodes · topics · interfaces

The controller runs as a plugin inside controller_manager. It talks to the outside world through two topics, and to the hardware only through ros2_control interfaces.

```mermaid
flowchart LR
    USER["Command source<br/>twist_demo.py · joystick · planner"]
    subgraph CM["controller_manager (ros2_control_node)"]
        direction TB
        CTRL["SingularityAvoidanceController<br/>plugin"]
        JSB["joint_state_broadcaster"]
        HW["Hardware<br/>mock: mock_components/GenericSystem<br/>real: Doosan driver"]
    end
    RSP["robot_state_publisher"]
    AN["analyzer (analysis package, optional)"]
    MON["~/state consumer<br/>ros2 topic echo · twist_demo.py"]

    USER -- "~/reference (TwistStamped)" --> CTRL
    CTRL -- "joint_N/position or velocity (command)" --> HW
    HW -- "joint_N/position (state)" --> CTRL
    HW -- "state interfaces" --> JSB
    JSB -- "/joint_states" --> RSP
    JSB -- "/joint_states" --> AN
    CTRL -- "~/state (Float64MultiArray)" --> MON
```

### 2. Code flow: lifecycle

controller_manager loads the plugin and calls its lifecycle functions in turn. All heavy work (reading the URDF, building KDL chains, creating the subscription) is finished in `on_configure`; `update` only uses memory allocated beforehand.

```mermaid
sequenceDiagram
    participant CM as controller_manager
    participant C as SingularityAvoidanceController
    participant K as ArmKinematics (KDL)
    participant A as avoidance (step)
    participant HW as hardware interfaces
    participant T as ~/reference subscription (other thread)

    CM->>C: on_init()
    C->>C: declare parameters with auto_declare
    CM->>C: on_configure()
    C->>C: read_parameters()
    C->>C: load_robot_description()<br/>robot_description → urdf_file (xacro) → controller_manager
    C->>K: ArmKinematics(urdf) — build chains and solvers up front
    C->>C: read joint position · velocity limits with urdf::Model
    C->>T: create_subscription, prepare RealtimePublisher
    CM->>C: on_activate()
    C->>HW: look up interfaces by name, q_cmd = current position
    T-->>C: each command goes into a RealtimeBuffer
    loop every control cycle (e.g. 500 Hz)
        CM->>C: update(time, period)
        C->>C: read command from RealtimeBuffer (zero if stale)
        C->>HW: read joint positions
        C->>K: jacobians(q) → indices, gradients(q) if needed
        C->>A: step(J, ẋ, q, s, ∇s, ...)
        A-->>C: q̇ and diagnostics
        C->>HW: q_cmd += q̇·dt (position) or q̇ (velocity)
        C->>C: publish ~/state (at state_publish_rate)
    end
    CM->>C: on_deactivate() — writes 0 for velocity commands
```

### 3. Code flow: one cycle of computation (`step` in `avoidance.cpp`)

```mermaid
flowchart TB
    IN["Input: J (6x6), ẋ, q, indices s, gradients ∇s"] --> D
    D["1. damped_least_squares<br/>SVD → σmin<br/>λ on if σmin &lt; ε"] --> G{"Any index inside its zone<br/>of influence, or close enough<br/>that braking matters?<br/>needs_gradients"}
    G -- "yes" --> V["2. add_damper_constraints<br/>add ∇s·q̇ ≥ b(s)<br/>(no faster than can still be stopped)"]
    G -- "no" --> P
    V --> P["2+3. solve_constraints_in_task → solve_constraints<br/>satisfy the index constraints and position limits together,<br/>with the hand deviating least from the command"]
    P --> S["4. scale_to_velocity_limits<br/>scale everything by one factor if exceeded"]
    S --> AC["5. if the acceleration limit is hit, shrink the change by one factor<br/>and solve_constraints again together with 2–4"]
    AC --> OUT["Output: q̇, σmin, λ, speed scale,<br/>ṡ, active-feature bits"]
```

The gradient $\nabla_q s$ is a forward difference that needs 12 more Jacobians, so it is computed only when some index has entered its zone of influence, or is so close that an approach at maximum speed could not be stopped in time. With the velocity limit at 100% that is almost every cycle.

### 4. How the files connect

An arrow means "uses" (include · link · read · run). The math (`avoidance_core`) is kept independent of ROS so that the gtests and the simulation tool use it as is.

```mermaid
flowchart TB
    subgraph CORE["avoidance_core (shared library, ROS-independent)"]
        AVH["avoidance.hpp / .cpp<br/>DLS · damping · limits · step"]
        AKH["arm_kinematics.hpp / .cpp<br/>real-time KDL kinematics"]
        LSH["line_sim.hpp / .cpp<br/>closed-loop simulation"]
    end
    subgraph PLUGIN["singularity_avoidance_controller (plugin library)"]
        CTH["singularity_avoidance_controller.hpp / .cpp"]
        XML["singularity_avoidance_controller.xml<br/>pluginlib registration"]
    end
    subgraph RUN["Executables · configuration"]
        LAUNCH["launch/mock_demo.launch.py"]
        YAML["config/m0609_controllers.yaml"]
        MOCK["urdf/m0609_mock.urdf.xacro"]
        TWIST["scripts/twist_demo.py"]
        TOOL["tools/line_through_singularity.cpp"]
    end
    subgraph TEST["Tests"]
        TA["test/test_avoidance.cpp"]
        TL["test/test_load_controller.cpp"]
        SMOKE[".github/scripts/controller_smoke_test.sh"]
    end
    DESC["my_robot_description<br/>urdf/m0609.urdf.xacro"]
    SAC["singularity_analysis_cpp<br/>kinematics · singularity"]

    AKH --> AVH
    LSH --> AKH
    LSH --> AVH
    CTH --> AKH
    CTH --> AVH
    XML --> CTH
    LAUNCH --> MOCK
    LAUNCH --> YAML
    YAML -- "type, urdf_file" --> XML
    YAML --> MOCK
    MOCK --> DESC
    TOOL --> LSH
    TA --> LSH
    TA -. "compares values" .-> SAC
    TA --> DESC
    TL --> XML
    SMOKE --> LAUNCH
    TWIST -- "~/reference" --> CTH
```

## Results computed without the robot

The `velocity_demo` scenario (end-effector orientation fixed, 25 cm straight down at 5 cm/s, a path through the wrist singularity), integrated in closed loop with this controller's math.
CI recomputes it on every run and writes the table to the job summary (`ros2 run singularity_avoidance_controller line_through_singularity <URDF>`).

| Method | Max joint speed | Max path error | Max orientation error | Min wrist index | Final q5 |
|---|---|---|---|---|---|
| Inverse $J^{-1}$ | **5,558 rad/s** (blow-up) | 0.63 mm | 0.17° | 0.0000 | −0.336 rad (passes through) |
| DLS only | 0.21 rad/s | 0.49 mm | 0.01° | 0.0000 | −0.335 rad (**still passes through**) |
| DLS + index damping (this controller) | 0.21 rad/s | 122.3 mm | 3.41° | **0.1000** | **+0.100 rad (stops at the boundary)** |

The inverse and DLS values match the Python `velocity_demo` results. This controller stops moving in that direction as soon as the wrist index reaches the 0.10 boundary, and the path it can no longer follow shows up as error (122 mm).
In front of the wrist singularity the hand cannot keep both its position and its orientation. The position error used to be smaller (47.3 mm), but only because the hand tilted by 23.8° without being told to.
The CI run on mock hardware with the same command (5 cm/s down for 6 s) stopped at the same place: minimum wrist index 0.1000, final q5 = +0.100 rad.

### How the hand moves at the boundary

A constant straight-line velocity command (about 5 cm/s, hand orientation unchanged) held for several seconds, before and after the fix (velocity limit 25%, acceleration limit 5 rad/s², closed-loop simulation).
"Hand speed / command" is the maximum of $\|J\dot{q}\| / \|\dot{x}\|$; at 1 or below, the hand never moved faster than commanded.

| Command | | Distance along the command | Distance off to the side | Hand tilt | Hand speed / command |
|---|---|---|---|---|---|
| Stretch the arm straight (elbow, 4 s) | before | −43.6 mm | 255.0 mm | 51.2° | 10.36 |
| | **after** | 111.7 mm | 0.8 mm | 0.4° | 1.00 |
| Pull in towards the shoulder axis (shoulder, 4 s) | before | 134.1 mm | 30.4 mm | 8.0° | 1.98 |
| | **after** | 127.8 mm | 1.0 mm | 0.2° | 1.00 |
| Fold J3 up to its limit (4 s) | before | 144.0 mm | 9.7 mm | 14.0° | 2.77 |
| | **after** | 119.1 mm | 13.3 mm | 0.9° | 1.00 |
| Move down (wrist, 6 s) | before | 351.1 mm | 8.9 mm | 30.9° | 3.01 |
| | **after** | 165.0 mm | **77.4 mm** | 4.4° | 0.97 |

At the wrist the sideways distance actually grew. The blocked direction there is a mix of "down", "sideways" and "tilt", so removing just that component makes the hand slide diagonally along the boundary.
Before the fix it tilted by 30.9° and went down further than commanded (300 mm). If sliding along the boundary is not acceptable for a task, the program sending the commands has to watch the index in `~/state` and stop.

## Running

`setup.sh` builds this package too. To build and test only this package:

```bash
cd ~/colcon_ws
rosdep install -i -y --from-paths src/singularity_analysis/singularity_avoidance_controller src/singularity_analysis/singularity_analysis_cpp src/singularity_analysis/my_robot_description
colcon build --packages-up-to singularity_avoidance_controller
colcon test --packages-select singularity_avoidance_controller && colcon test-result --verbose
```

### Without the robot: mock hardware

This starts controller_manager and the controller for real, on ros2_control's `mock_components/GenericSystem` (which echoes position commands back as joint positions).
The initial pose is (0, −0.3, 1.2, 0, 0.3, 0), the same as in `velocity_demo`.

```bash
ros2 launch singularity_avoidance_controller mock_demo.launch.py          # with RViz (rviz:=false to disable)
# another terminal
ros2 run singularity_avoidance_controller twist_demo.py                   # 5 cm/s down for 5 s → stops before the wrist singularity
ros2 run singularity_avoidance_controller twist_demo.py --vz 0 --vx 0.05  # another direction
ros2 topic echo /singularity_avoidance_controller/state
```

To watch it on the analysis dashboard as well, run `ros2 launch singularity_analysis analysis.launch.py mode:=real joint_states_topic:=/joint_states` in another terminal.

### Sending commands

```bash
ros2 topic pub -r 50 /singularity_avoidance_controller/reference geometry_msgs/msg/TwistStamped \
  "{twist: {linear: {x: 0.0, y: 0.0, z: -0.03}, angular: {x: 0.0, y: 0.0, z: 0.0}}}"
```

Linear velocity in m/s, angular velocity in rad/s, expressed in the URDF root link (`base_link`), with the reference point at the origin of `end_link` (`link_6`). The header's frame_id is not used yet.

## Parameters

Defaults and comments are in [`config/m0609_controllers.yaml`](config/m0609_controllers.yaml).

| Name | Default | Meaning |
|---|---|---|
| `joints` | joint_1 .. joint_6 | must match the order of the URDF chain |
| `command_interface` | `position` | `position` (integrated into position commands) or `velocity` |
| `robot_description` / `urdf_file` | — | robot model. If both are empty, controller_manager's model is used (Jazzy and later). `urdf_file` takes a path or `package://`, `.xacro` allowed |
| `end_link`, `wrist_link` | `link_6`, `link_5` | end effector · wrist center |
| `command_timeout` | 0.2 s | time without a new command before stopping |
| `dls_epsilon`, `dls_lambda_max` | 0.05, 0.05 | DLS |
| `avoid` | wrist, elbow, shoulder | singularities to avoid |
| `stop_indices` | 0.10, 0.10, 0.05 | index boundaries not to enter [wrist, elbow, shoulder] |
| `influence_factor` | 3.0 | damping starts at boundary × this |
| `damper_gain` | 2.0 1/s | larger approaches the boundary faster |
| `escape_gain` | 0.0 1/s | speed of leaving when inside the boundary (0 = never moves on its own) |
| `max_joint_velocity` | (none) | six values given directly; otherwise URDF limit × `velocity_limit_factor` |
| `velocity_limit_factor` | 0.25 | |
| `position_margin`, `position_gain` | 0.05 rad, 10 1/s | joint position limits |
| `max_joint_acceleration` | 5.0 rad/s² | 0 disables. The braking distance in front of the boundaries is based on it, so it must be a value the robot can really deliver |
| `state_publish_rate` | 50 Hz | `~/state` |

### `~/state` (std_msgs/Float64MultiArray)

| Slot | Meaning |
|---|---|
| 0–2 | wrist · elbow · shoulder indices |
| 3–5 | index rates $\dot{s}$ (0 outside the zone of influence) |
| 6 | σmin |
| 7 | damping factor λ used |
| 8 | scale applied by the speed limit (1 = unchanged) |
| 9 | active-feature bits: 1 DLS, 2 wrist damping, 4 elbow damping, 8 shoulder damping, 16 position limit, 32 speed scaled, 64 acceleration clipped |
| 10 | time since the last command (s, −1 if none) |
| 11–16 | joint velocity command q̇ (rad/s) |

## Attaching to the real robot (not yet tested)

The Doosan driver ([doosan-robot2](https://github.com/DoosanRobotics/doosan-robot2)) also uses ros2_control. Attach the controller step by step, checking as you go.
**Names (namespace · controllers · interfaces) can differ between driver branches, so look at the real ones and adjust.**

1. Start the driver with the emulator: `ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=virtual model:=m0609`
2. Check the hardware interfaces: `ros2 control list_hardware_interfaces -c /dsr01/controller_manager`
   - See whether **command interfaces** such as `joint_1/position` exist and whether names carry a prefix, then set `joints` and `command_interface` to match.
3. If the driver's default controller holds the same command interfaces, deactivate it: `ros2 control list_controllers -c /dsr01/controller_manager` → `ros2 control set_controller_state <that controller> inactive -c /dsr01/controller_manager`
4. Load and activate this controller: add the `singularity_avoidance_controller` part of `config/m0609_controllers.yaml` to the driver's controller yaml, or use the spawner:
   `ros2 run controller_manager spawner singularity_avoidance_controller -c /dsr01/controller_manager --param-file <yaml>` (the Humble spawner has no `--param-file`, so use the yaml there).
   - On the real robot, leave out `urdf_file` on Jazzy to use the driver's model. On Humble, give `urdf_file: package://my_robot_description/urdf/m0609.urdf.xacro`.
   - Start with `velocity_limit_factor: 0.1`.
5. Send `twist_demo.py --controller singularity_avoidance_controller` at a very low speed first (`--vz -0.01`). Use `~/state` and the analysis dashboard to confirm the index stops in front of the boundary.
6. Repeat the same steps with `mode:=real`.

## Verification status

| Item | Status |
|---|---|
| Builds on Humble · Jazzy | CI (`cpp` job) |
| Indices · Jacobian · gradients equal the analysis package (C++) | gtest |
| DLS · damping · limits each behave as specified | gtest |
| Path through the wrist singularity: inverse blows up / DLS passes through / this controller stops at the boundary | gtest (closed-loop simulation) |
| Loads through pluginlib | gtest |
| On controller_manager + mock hardware: activates, follows commands, stops at the boundary, stops when commands cease | CI (`.github/scripts/controller_smoke_test.sh`) |
| Commands towards the elbow and shoulder singularities, poses where both overlap, 200 random commands: no boundary is crossed and the hand never moves faster than commanded | gtest (closed-loop simulation) |
| Stretching the arm straight, or reaching the J3 limit, does not swing or tilt the hand | gtest (closed-loop simulation) |
| Fast commands (0.25 and 0.5 m/s) with the velocity limit raised to 100%: stops in time, crossing neither a boundary nor a joint position limit | gtest (closed-loop simulation). In a separate set of 150 random commands per speed, 52 and 110 crossed before braking distance was taken into account, 0 and 0 after |
| Commands of 1 m/s + 2 rad/s with the velocity limit at 100% | **rarely cross a boundary** — 5 of 150 (130 before braking distance was taken into account). All were at the shoulder boundary with the arm folded and J2 turning fast: J2 and J3 turn together and the change of the gradient on the way is not predicted |
| Whether the hand follows the command with the velocity limit at 100% | **it can move faster than commanded** — up to 3.6 times in simulated 0.25 m/s commands, because the acceleration limit cannot keep up with the joint speed changes that are needed. At the default 25% it stays at 1.00 or below |
| Attaching to the Doosan driver (emulator · real robot) | **not done** — follow the steps above |
| Computation time at the real control rate (1 kHz) | **not measured** |

## Files

```
include/singularity_avoidance_controller/
  avoidance.hpp        avoidance math (ROS-independent; fixed-size Eigen, so no allocation in the real-time loop)
  arm_kinematics.hpp   URDF → KDL; real-time kinematics with solvers allocated up front
  line_sim.hpp         closed-loop simulation without the robot (velocity_demo scenario)
  singularity_avoidance_controller.hpp   ros2_control controller
src/                   implementations of the four above
tools/line_through_singularity.cpp       prints the simulation results as a table
config/m0609_controllers.yaml            controller_manager · controller configuration
urdf/m0609_mock.urdf.xacro               M0609 + mock hardware
launch/mock_demo.launch.py               run without the robot
scripts/twist_demo.py                    sends Twist commands and summarizes the state
test/test_avoidance.cpp                  gtest (math · comparison with the analysis package · closed loop)
test/test_load_controller.cpp            gtest (pluginlib)
```
