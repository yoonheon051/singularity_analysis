# 🐊 singularity_analysis
[![tests](https://github.com/yoonheon051/singularity_analysis/actions/workflows/test.yml/badge.svg)](https://github.com/yoonheon051/singularity_analysis/actions/workflows/test.yml)

[한국어](README.md) | **English**

Coursework for Dynamics 1 (Section 1), Department of Mechanical Engineering, Dong-A University, Spring 2026.

A ROS2 (Jazzy · Humble) package that computes the Jacobian of the Doosan M0609 6-axis arm in real time and analyzes and visualizes **how close the arm is to a singularity**.
It works both in simulation (joint sliders) and on the real robot.

- **Real-time analysis**: `/joint_states` → Jacobian, manipulability, condition number, singularity type (wrist · elbow · shoulder)
- **Web dashboard**: per-joint risk for J1–J6 (green → yellow → red), estimated time to the threshold, escape direction
- **RViz manipulability ellipsoids** and **CSV logging · plots**
- **C++ analyzer node**: the same analysis ported to rclcpp · KDL · Eigen, selected with `impl:=cpp`. It publishes the same topics and status JSON as the Python version, and its tests compare values against the Python results ([singularity_analysis_cpp/README.md](singularity_analysis_cpp/README.md))
- **Unity 3D viewer**: receives the same analysis through rosbridge and shows a 3D arm, ellipsoids and index panels in Unity ([unity/README.md](unity/README.md)) — ⚠️ not yet run in the Unity editor
- **Real M0609 support**: reads joint values from the Doosan driver only (never sends commands to the robot)
- **Theory experiments**: singularity type classification (det J factorization), joint velocity blow-up vs damped least squares (DLS)
- **Singularity avoidance controller**: one step beyond analysis — a ros2_control controller (C++) that turns end-effector velocity commands into joint commands with DLS and singularity index damping, blocking only the dangerous direction ([singularity_avoidance_controller/README.en.md](singularity_avoidance_controller/README.en.md)) — ⚠️ checked on mock hardware only, not yet on the real robot

| Document | Contents |
|---|---|
| [docs/theory.md](docs/theory.md) | Theory and experiments: Jacobian · manipulability ellipsoids, derivation of the singularity types, proximity, DLS experiment (Korean) |
| [docs/two-solutions.html](docs/two-solutions.html) | Interactive page: the two inverse kinematics solutions and the elbow singularity. Download and open it in a browser, no install (Korean) |
| [docs/usage.md](docs/usage.md) | Detailed usage: launch options, topics · parameters, CSV, individual scripts (Korean) |
| [docs/development.md](docs/development.md) | Developer notes: manual install, analysis flow, status JSON format, tests · CI (Korean) |
| [singularity_analysis_cpp/README.md](singularity_analysis_cpp/README.md) | C++ analyzer node: running, structure, keeping it in step with Python (Korean) |
| [unity/README.md](unity/README.md) | Unity 3D viewer: opening, screens, connection troubleshooting (Korean) |
| [singularity_avoidance_controller/README.en.md](singularity_avoidance_controller/README.en.md) | Singularity avoidance controller: principle, code flow, mock hardware demo, attaching to the real robot, verification status |

## Quick start

| OS | ROS2 | Python |
|---|---|---|
| **Ubuntu 24.04** | **Jazzy** | 3.12 |
| Ubuntu 22.04 | Humble | 3.10 |

With ROS2 installed:

```bash
# Once: clone → install · build (may ask for your sudo password)
mkdir -p ~/colcon_ws/src && cd ~/colcon_ws/src
git clone https://github.com/yoonheon051/singularity_analysis.git
./singularity_analysis/setup.sh

# Run (source env.sh in every new terminal first)
source ~/colcon_ws/env.sh
ros2 launch singularity_analysis analysis.launch.py
```

- `setup.sh` detects the ROS version, installs dependencies (rosdep) and the Robotics Toolbox (in the workspace virtualenv `~/colcon_ws/.venv`), builds, and writes `~/colcon_ws/env.sh`, which activates the runtime environment. Run it again after `git pull` or after changing the Ubuntu · ROS version.
- To avoid sourcing every time: `echo 'source ~/colcon_ws/env.sh' >> ~/.bashrc`.

A joint slider window and RViz open.
- Moving the sliders near a singularity flattens the manipulability ellipsoid in RViz, turns it red, and prints a warning in the terminal.
- Open **http://localhost:8080** in a browser to see the dashboard.
- Result CSVs accumulate in `~/singularity_results/`; plot them with `ros2 run singularity_analysis visualize_results`.

Launch options and the other scripts are described in [detailed usage](docs/usage.md).

## Architecture at a glance

### 1. Nodes and topics

`analysis.launch.py` starts all of the nodes below. With `mode:=sim` (default) the joint sliders publish `/joint_states`; with `mode:=real` the Doosan driver does.
The avoidance controller has its own launch file (`mock_demo.launch.py`) and can share the same `/joint_states` with the analyzer.

```mermaid
flowchart LR
    subgraph SRC["Joint state source (one of)"]
        GUI["joint_state_publisher_gui<br/>mode:=sim"]
        DSR["Doosan driver dsr_bringup2<br/>mode:=real"]
        MOCK["controller_manager + mock hardware<br/>mock_demo.launch.py"]
    end
    RSP["robot_state_publisher"]
    AN["analyzer<br/>impl:=python or cpp"]
    RB["rosbridge_websocket :9090"]
    DS["dashboard web server :8080"]
    RV["RViz"]
    WEB["Browser dashboard"]
    UNI["Unity 3D viewer (optional)"]
    CSV[("~/singularity_results/*.csv")]

    GUI -- "/joint_states" --> AN
    DSR -- "/joint_states" --> AN
    MOCK -- "/joint_states" --> AN
    RSP -- "/robot_description" --> AN
    AN -- "/manipulability_ellipsoid" --> RV
    AN -- "/singularity/* metric topics" --> RV
    AN -- "/singularity/status (JSON)" --> RB
    AN --> CSV
    DS -- "index.html (HTTP)" --> WEB
    RB -- "WebSocket" --> WEB
    RB -- "WebSocket" --> UNI
```

### 2. Code flow: handling one `/joint_states` message

The Python version (`m0609_ros_analyzer.py`) and the C++ version (`analyzer_node.cpp`) compute in the same order with the same formulas.

```mermaid
sequenceDiagram
    participant JS as /joint_states
    participant N as analyzer node (joint_callback)
    participant SG as singularity.py · status.py (C++ singularity.cpp)
    participant RT as Robotics Toolbox (C++ KDL)
    participant OUT as CSV · metric topics · RViz ellipsoids
    participant ST as /singularity/status

    JS->>N: name, position, velocity
    N->>N: pick joint_1..6 by name
    N->>N: _joint_velocity (finite difference + smoothing if velocity is empty)
    N->>SG: analyze(robot, q)
    SG->>RT: jacob0(q, link_6), jacob0(q, link_5)
    RT-->>SG: end-effector J (6x6), wrist-center J
    SG->>SG: SVD → manipulability · condition number · σmin, 4 ellipsoids
    SG->>SG: singularity_indices → wrist/elbow/shoulder indices, classify
    SG-->>N: analysis result a
    N->>OUT: save_to_csv, publish_metrics, publish_ellipsoids
    opt only every status_rate_hz period
        N->>SG: index_gradient (12 more Jacobians), arm_geometry
        N->>SG: build_status → proximity · time to threshold · escape direction
        N->>ST: publish JSON
    end
```

### 3. How the files connect

An arrow means "uses" (import · include · runs · reads). The singularity formulas live only in `singularity.py` and the dashboard status formulas only in `status.py`; the C++ versions port the same formulas and their tests check that the values match.

```mermaid
flowchart TB
    subgraph PY["singularity_analysis (Python)"]
        LA["launch/analysis.launch.py"]
        AN["m0609_ros_analyzer.py"]
        RM["robot_model.py<br/>URDF → Toolbox model"]
        SG["singularity.py<br/>singularity math (NumPy)"]
        ST["status.py<br/>dashboard status"]
        DSV["dashboard_server.py"]
        HTML["dashboard/index.html"]
        TOOLS["calculate_jacobian.py<br/>visualize_results.py<br/>plot_ellipsoid.py<br/>velocity_demo.py"]
    end
    subgraph CPP["singularity_analysis_cpp (C++)"]
        ANC["src/analyzer_node.cpp"]
        SGC["src/singularity.cpp"]
        KIN["src/kinematics.cpp<br/>URDF → KDL"]
        MKR["test/make_reference.py"]
        REF["test/reference.json"]
    end
    subgraph CTRL["singularity_avoidance_controller (C++)"]
        CT["src/singularity_avoidance_controller.cpp"]
        AV["src/avoidance.cpp"]
        AK["src/arm_kinematics.cpp"]
        TCT["test/test_avoidance.cpp"]
    end
    DESC["my_robot_description<br/>urdf/m0609*.xacro"]

    LA --> AN
    LA --> ANC
    LA --> DSV
    LA --> DESC
    AN --> SG
    AN --> ST
    AN --> RM
    ST --> SG
    ST --> RM
    RM --> SG
    TOOLS --> SG
    TOOLS --> RM
    DSV --> HTML
    ANC --> SGC
    ANC --> KIN
    SGC --> KIN
    MKR --> SG
    MKR --> ST
    MKR --> RM
    MKR --> REF
    CT --> AV
    CT --> AK
    AK --> AV
    CT --> DESC
    TCT -. "compares values" .-> SGC
    TCT -. "compares values" .-> KIN
    SGC -. "same formulas (checked with reference.json)" .-> SG
```

## Real-time dashboard

The launch file starts the analyzer, rosbridge and the web server, so just open **http://localhost:8080**. From a tablet or phone on the same network, open `http://<PC IP>:8080`.

- **Arm (top)**: the M0609 drawn at the current joint angles. Joint colors go **green (safe) → yellow → red (near a singularity)**. The joint to turn to escape is marked with a dashed circle and `+`/`−`. Drag to rotate the view, double-click to reset.
- **Overall risk**: safe / caution / danger + 0–100%, the most critical joint and why (e.g. "J4 and J6 axes almost aligned"), "threshold in N s at this speed", escape direction
- **Joint cards J1–J6**: angle, risk, estimated time to threshold
- **Joint risk over the last 30 s** and the physical value · threshold of the three **risk conditions**

A joint's risk is how close it is to the singularity condition it takes part in (proximity).

| On screen | Singularity type | Physical value | Threshold (100%) | Warning starts (0%) |
|---|---|---|---|---|
| J4·J5·J6 | wrist | angle between the J4 and J6 axes (J5 ≈ 0°) | 5.7° | 17.5° |
| J2·J3 | elbow | angle left before the arm is fully stretched or folded | 5.7° | 17.5° |
| J1 | shoulder | distance from the wrist center to the J1 axis | 3.9 cm | 11.7 cm |

The calculation is explained in the [theory document](docs/theory.md#대시보드의-근접도도달-예상-시간벗어나는-방향).

## Running on the real robot

The analyzer only **reads** joint values and never sends commands to the robot.

```bash
# 1. Doosan driver (doosan-robot2) — practice with mode:=virtual (emulator) first
#    Build the branch for your ROS version: git clone -b jazzy https://github.com/DoosanRobotics/doosan-robot2.git
#    (-b humble on 22.04). If the command differs, follow that branch's README
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=real host:=<controller IP> model:=m0609

# 2. Check the joint topic name (usually /dsr01/joint_states, joints joint_1 .. joint_6)
ros2 topic echo --once /dsr01/joint_states

# 3. Analyzer + dashboard (another terminal; if the driver is in another workspace, source its install/setup.bash too)
source ~/colcon_ws/env.sh
ros2 launch singularity_analysis analysis.launch.py mode:=real
#    Different topic: ... mode:=real joint_states_topic:=/joint_states
```

- With `mode:=real` the joint sliders and this package's RViz are not started (the driver handles them). Add the ellipsoids in the driver's RViz with **Add → By topic → `/manipulability_ellipsoid`**.
- Record with `ros2 bag record /dsr01/joint_states` and replay later with `ros2 bag play` + `mode:=real` to see the dashboard without the robot.

> To check: the driver's topic and joint names can differ between versions, so confirm them in step 2. It is also worth comparing the driver's M0609 model with the dimensions in `my_robot_description` once.

## Theory in brief

Full derivations and experiments are in the [theory document](docs/theory.md).

**Indices**: from $\dot{x} = J(q)\dot{q}$, the arm is closer to a singularity the closer the manipulability $w = \sqrt{\det(JJ^T)}$ is to 0 and the larger the condition number $\sigma_{max}/\sigma_{min}$.

**Singularity types**: the M0609 has a spherical wrist (the three wrist axes meet at one point), so $\det J = \det J_{11} \cdot \det J_{22}$, and the determinant vanishes in three cases.

| Type | Condition | Physical meaning |
|---|---|---|
| wrist (J4·J5·J6) | $\det[z_4\ z_5\ z_6] = 0$ | axes 4 and 6 align ($q_5 \approx 0$) → one hand rotation axis is lost |
| elbow (J2·J3) | $c_2 \parallel c_3$ | arm fully stretched or folded → cannot extend further along the arm |
| shoulder (J1) | $c_1 \cdot n = 0$ | wrist center moves onto axis 1 → cannot move sideways |

**Manipulability ellipsoids**: drawn separately for the ARM and the WRIST, only the ellipsoid that belongs to each singularity type flattens.

![Manipulability ellipsoids](docs/manipulability_ellipsoids.png)

**Velocity blow-up and DLS**: three ways of computing joint velocities along a 25 cm straight path through the wrist singularity.

| Method | Max joint speed | Max path error |
|---|---|---|
| Inverse $J^{-1}$ | **5,558 rad/s** | 0.63 mm |
| Inverse + joint speed limit | 2.62 rad/s | **54.7 mm** |
| Damped least squares (DLS) | **0.21 rad/s** | 0.49 mm |

DLS keeps the speeds small but still passes straight through the singularity. Stopping that is the job of the [avoidance controller](singularity_avoidance_controller/README.en.md).

## Repository layout

The repository holds four ROS2 packages.

```
singularity_analysis/                  # repository (clone into ~/colcon_ws/src)
├── README.md, README.en.md, docs/     # documentation and figures
├── setup.sh, requirements.txt         # install · build script, pip dependencies
├── my_robot_description/              # [package] M0609 · RG2 robot model (URDF/xacro, meshes, RViz)
└── singularity_analysis/              # [package] singularity analysis
    ├── launch/analysis.launch.py      #   simulation/real robot + analyzer + dashboard in one go
    ├── dashboard/index.html           #   web dashboard (no external libraries)
    ├── singularity_analysis/          #   Python modules
    │   ├── singularity.py             #     singularity math: Jacobian indices, classification, ellipsoids (NumPy only)
    │   ├── status.py                  #     dashboard status: proximity, time to limit, per-joint risk
    │   ├── robot_model.py             #     URDF clean-up, Toolbox model, default paths
    │   ├── m0609_ros_analyzer.py      #     real-time analyzer node
    │   ├── dashboard_server.py        #     dashboard web server
    │   ├── visualize_results.py       #     CSV plots
    │   ├── calculate_jacobian.py      #     single-pose analysis
    │   ├── plot_ellipsoid.py          #     ellipsoid figures per pose
    │   └── velocity_demo.py           #     velocity blow-up vs DLS
    └── test/                          #   tests (run without ROS)
singularity_analysis_cpp/             # [package] C++ version of the analyzer (rclcpp · KDL · Eigen, impl:=cpp in the launch)
├── src/singularity.cpp               #   shared math (same formulas as singularity.py · status.py)
├── src/analyzer_node.cpp             #   real-time analyzer node (same topics · CSV as m0609_ros_analyzer.py)
└── test/                             #   gtest: compares with reference values from Python (reference.json)
singularity_avoidance_controller/     # [package] singularity avoidance ros2_control controller (C++)
├── src/avoidance.cpp                 #   DLS · index damping · joint limits (ROS-independent math)
├── src/singularity_avoidance_controller.cpp  # controller plugin
├── launch/mock_demo.launch.py        #   run on mock hardware without the robot
└── test/                             #   gtest: same values as the analysis package, closed-loop path through a singularity
unity/                                 # Unity 3D viewer (not a ROS package, COLCON_IGNORE)
```

Tests and CI are described in the [developer notes](docs/development.md#테스트).

### Model file sources
The 3D models in `my_robot_description/meshes/` are model files of the Doosan Robotics M0609, OnRobot RG2 and Robotiq grippers. The rights belong to each manufacturer or distributor; check the original license and credit the source before redistributing. (The license fields in `package.xml` are still `TODO`.) The robot model was moved here from the former separate repository [my_robot_description](https://github.com/yoonheon051/my_robot_description).
