# singularity_avoidance_controller — 특이점 회피 컨트롤러

**한국어** | [English](README.en.md)

`singularity_analysis` 가 특이점을 **보여 주는** 패키지라면, 이 패키지는 로봇이 특이점을 **피하게 만드는** ros2_control 컨트롤러(C++)다.
말단 속도 명령(Twist)을 받아, 특이점 근처에서는 위험한 방향의 움직임만 막고 나머지 방향으로는 그대로 움직이는 관절 명령을 낸다.

> ⚠️ **아직 실제 M0609 에서 확인하지 않았다.** 확인한 것과 남은 것은 [확인 상태](#확인-상태)에 정리했다.
> 실제 로봇에서는 처음에 에뮬레이터(`mode:=virtual`)와 낮은 속도(`velocity_limit_factor: 0.1`)로, 비상정지 버튼을 손에 들고 시작한다.

## 무엇을 하나

1. **감쇠 최소제곱 (DLS)** — $\dot{q} = J^T (JJ^T + \lambda^2 I)^{-1} \dot{x}$. 최소 특이값 σmin 이 ε 보다 작을 때만 $\lambda^2 = (1 - (\sigma_{min}/\varepsilon)^2)\lambda_{max}^2$ 로 감쇠를 켠다.
   [`velocity_demo`](../docs/theory.md#속도-명령-폭주와-감쇠-최소제곱-dls) 와 같은 식이며, 특이점에서 관절 속도가 폭주하지 않게 한다.
2. **특이점 지표 감속 (velocity damper)** — DLS 만으로는 속도는 작아도 특이점을 **그대로 지나간다**(q5 가 0 을 넘어 4·6번 축이 뒤집힌다).
   그래서 분석 패키지의 세 지표 $s$ (손목·팔꿈치·어깨, 0 이면 특이점, [유도](../docs/theory.md#특이점-종류-분류))가 영향 구간에 들어오면
   지표가 줄어드는 속도를 제한한다.

   $$\dot{s} = \nabla_q s \cdot \dot{q} \;\ge\; b(s), \qquad
   b(s) = \begin{cases} -k\,\dfrac{(s - s_{stop})(s_{infl} - s_{stop})}{s_{infl} - s} & s_{stop} < s < s_{infl} \\[2mm] k_{esc}\,(s_{stop} - s) & s \le s_{stop} \end{cases}$$

   - $s_{stop}$ 은 대시보드의 '특이점 근처' 경계(손목 0.10 ≈ 5.7°, 팔꿈치 0.10, 어깨 0.05 ≈ 3.9 cm)이고, $s_{infl} = 3 s_{stop}$ 은 대시보드 근접도 0% 지점이다.
   - 경계에 가까울수록 다가가는 속도가 0 으로 줄어, 연속 시간에서는 경계를 넘지 않는다.
   - 다만 관절은 가속도 한계보다 빨리 줄지 못하므로, 빠를 때는 영향 구간에 들어온 뒤에 줄이면 늦다. 그래서 영향 구간 밖에서도 **남은 거리 안에 멈출 수 있는 속도** $\sqrt{2 \cdot 0.8\,a \cdot \text{남은 각}}$ 을 넘지 않게 한다 (`braking_bound`. $a$ 는 `max_joint_acceleration`, 0.8 은 여유).
   - 조건을 지키지 못하면 **손의 움직임이 명령에서 가장 덜 벗어나도록** 고친다 ($\min \|J(\dot{q} - \dot{q}_{dls})\|^2 + 0.1^2\|\dot{q} - \dot{q}_{dls}\|^2$). 즉 **다가가는 성분만 지우고 나머지(안전한 방향)는 그대로 둔다**.
   - 관절 속도를 기준으로 가장 조금 고치면 안 된다. 팔꿈치 지표는 J3 만 건드려서 J3 만 멈추고, 짝을 이루던 J2 는 계속 돌아 손이 명령에 없는 옆 방향으로 휘둘린다 ([고치기 전후](#경계-앞에서-손이-움직이는-모습)).
   - $k_{esc}$ (`escape_gain`) 는 기본 0 이다. 경계 안쪽에서 시작해도 명령 없이 스스로 움직이지 않고, 더 들어가지만 않는다.
   - 지표가 걸리는 관절은 손목 J5, 팔꿈치 J3, 어깨 J2·J3 이다. 팔꿈치와 어깨가 J3 에서 겹치므로 하나씩 차례로 고치지 않고, 관절 한계까지 넣은 작은 QP 로 **한꺼번에** 푼다 (`solve_constraints_in_task`, 덜 풀린 만큼은 `solve_constraints` 가 마저 지킨다).
3. **관절 위치 한계** — 한계 + 여유(0.05 rad) 쪽으로 가는 속도를 남은 거리에 비례해 줄이고, 그 거리 안에 멈출 수 있는 속도도 넘지 않게 한다.
4. **관절 속도 한계** — URDF 최고 속도 × `velocity_limit_factor`(기본 0.25). 넘으면 전체를 같은 비율로 줄여 방향을 유지한다.
5. **관절 가속도 한계** — 주기마다 속도 변화를 제한한다 (기본 5 rad/s²). 모든 관절의 변화를 같은 비율로 줄여 출발할 때 손이 옆으로 튀지 않게 하고, 걸리면 2~4 까지 함께 다시 푼다. 모두 지킬 수 없으면 가속도 한계가 우선이고, 지표 감속은 가능한 만큼만 지킨다.

명령이 `command_timeout`(0.2 s) 동안 오지 않으면 0 으로 보고 멈춘다. `position` 명령이면 측정값이 아니라 마지막 명령을 적분해 명령이 처지지 않게 한다.

## 구조

### 1. 노드·토픽·인터페이스

컨트롤러는 controller_manager 안에서 플러그인으로 돈다. 바깥과는 토픽 두 개, 하드웨어와는 ros2_control 인터페이스로만 주고받는다.

```mermaid
flowchart LR
    USER["명령을 내는 쪽<br/>twist_demo.py · 조이스틱 · 상위 계획기"]
    subgraph CM["controller_manager (ros2_control_node)"]
        direction TB
        CTRL["SingularityAvoidanceController<br/>플러그인"]
        JSB["joint_state_broadcaster"]
        HW["하드웨어<br/>모의: mock_components/GenericSystem<br/>실제: 두산 드라이버"]
    end
    RSP["robot_state_publisher"]
    AN["analyzer (분석 패키지, 선택)"]
    MON["~/state 를 보는 쪽<br/>ros2 topic echo · twist_demo.py"]

    USER -- "~/reference (TwistStamped)" --> CTRL
    CTRL -- "joint_N/position 또는 velocity (명령)" --> HW
    HW -- "joint_N/position (상태)" --> CTRL
    HW -- "상태 인터페이스" --> JSB
    JSB -- "/joint_states" --> RSP
    JSB -- "/joint_states" --> AN
    CTRL -- "~/state (Float64MultiArray)" --> MON
```

### 2. 코드 흐름: 생명주기

controller_manager 가 플러그인을 불러와 생명주기 함수를 차례로 부른다. 무거운 일(URDF 읽기, KDL 사슬 만들기, 구독 만들기)은 모두 `on_configure` 에서 끝내고, `update` 는 미리 잡아 둔 메모리만 쓴다.

```mermaid
sequenceDiagram
    participant CM as controller_manager
    participant C as SingularityAvoidanceController
    participant K as ArmKinematics (KDL)
    participant A as avoidance (step)
    participant HW as 하드웨어 인터페이스
    participant T as ~/reference 구독 (다른 스레드)

    CM->>C: on_init()
    C->>C: auto_declare 로 매개변수 선언
    CM->>C: on_configure()
    C->>C: read_parameters()
    C->>C: load_robot_description()<br/>robot_description → urdf_file(xacro) → controller_manager
    C->>K: ArmKinematics(urdf) — 사슬·풀이기 미리 만들기
    C->>C: urdf::Model 로 관절 위치·속도 한계 읽기
    C->>T: create_subscription, RealtimePublisher 준비
    CM->>C: on_activate()
    C->>HW: 이름으로 인터페이스 찾기, q_cmd = 현재 위치
    T-->>C: 명령이 올 때마다 RealtimeBuffer 에 넣기
    loop 제어 주기마다 (예: 500 Hz)
        CM->>C: update(time, period)
        C->>C: RealtimeBuffer 에서 명령 읽기 (오래되면 0)
        C->>HW: 관절 위치 읽기
        C->>K: jacobians(q) → 지표, 필요하면 gradients(q)
        C->>A: step(J, ẋ, q, s, ∇s, ...)
        A-->>C: q̇ 와 진단값
        C->>HW: q_cmd += q̇·dt (position) 또는 q̇ (velocity)
        C->>C: ~/state 발행 (state_publish_rate 로)
    end
    CM->>C: on_deactivate() — velocity 명령이면 0 을 씀
```

### 3. 코드 흐름: 한 주기의 계산 (`avoidance.cpp` 의 `step`)

```mermaid
flowchart TB
    IN["입력: J (6x6), ẋ, q, 지표 s, 기울기 ∇s"] --> D
    D["1. damped_least_squares<br/>SVD → σmin<br/>σmin &lt; ε 이면 λ 켬"] --> G{"영향 구간 안이거나<br/>제동해야 할 만큼 가까운<br/>지표가 있나<br/>needs_gradients"}
    G -- "예" --> V["2. add_damper_constraints<br/>제약 ∇s·q̇ ≥ b(s) 추가<br/>(제때 멈출 수 있는 속도까지만)"]
    G -- "아니오" --> P
    V --> P["2+3. solve_constraints_in_task → solve_constraints<br/>지표 제약과 관절 위치 한계를 모두 지키면서<br/>손이 명령에서 가장 덜 벗어나는 q̇ 를 한꺼번에 구함"]
    P --> S["4. scale_to_velocity_limits<br/>넘으면 전체를 같은 비율로 줄임"]
    S --> AC["5. 가속도 한계에 걸리면 변화를 같은 비율로 줄이고<br/>2~4 와 함께 solve_constraints 로 다시 품"]
    AC --> OUT["출력: q̇, σmin, λ, 속도 비율,<br/>ṡ, 켜진 기능 비트"]
```

기울기 $\nabla_q s$ 는 전진 차분으로 구하며 Jacobian 이 12번 더 필요하다. 그래서 어떤 지표가 영향 구간에 들어왔거나, 최고 속도로 다가가면 제때 멈추지 못할 만큼 가까울 때만 계산한다. 속도 한계를 100% 로 올리면 거의 매 주기 계산한다.

### 4. 파일 연결

화살표는 '가져다 쓴다(include·링크·읽기·실행)'는 뜻이다. 계산(`avoidance_core`)은 ROS 와 무관하게 분리해 두어 gtest 와 시뮬레이션 도구가 그대로 쓴다.

```mermaid
flowchart TB
    subgraph CORE["avoidance_core (공유 라이브러리, ROS 와 무관)"]
        AVH["avoidance.hpp / .cpp<br/>DLS · 감속 · 한계 · step"]
        AKH["arm_kinematics.hpp / .cpp<br/>KDL 실시간 기구학"]
        LSH["line_sim.hpp / .cpp<br/>닫힌 루프 시뮬레이션"]
    end
    subgraph PLUGIN["singularity_avoidance_controller (플러그인 라이브러리)"]
        CTH["singularity_avoidance_controller.hpp / .cpp"]
        XML["singularity_avoidance_controller.xml<br/>pluginlib 등록"]
    end
    subgraph RUN["실행 파일 · 설정"]
        LAUNCH["launch/mock_demo.launch.py"]
        YAML["config/m0609_controllers.yaml"]
        MOCK["urdf/m0609_mock.urdf.xacro"]
        TWIST["scripts/twist_demo.py"]
        TOOL["tools/line_through_singularity.cpp"]
    end
    subgraph TEST["시험"]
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
    TA -. "값 비교" .-> SAC
    TA --> DESC
    TL --> XML
    SMOKE --> LAUNCH
    TWIST -- "~/reference" --> CTH
```

## 로봇 없이 계산해 본 결과

`velocity_demo` 와 같은 상황(말단 방향을 고정하고 아래로 25 cm 를 5 cm/s 로, 손목 특이점을 지나가는 경로)을 이 컨트롤러의 계산으로 닫힌 루프 적분한 결과다.
CI 가 매번 계산해 작업 요약에 표로 남긴다(`ros2 run singularity_avoidance_controller line_through_singularity <URDF>`).

| 방법 | 최대 관절 속도 | 최대 경로 오차 | 최대 자세 오차 | 최소 손목 지표 | 끝 q5 |
|---|---|---|---|---|---|
| 역행렬 $J^{-1}$ | **5,558 rad/s** (폭주) | 0.63 mm | 0.17° | 0.0000 | −0.336 rad (지나감) |
| DLS 만 | 0.21 rad/s | 0.49 mm | 0.01° | 0.0000 | −0.335 rad (**그래도 지나감**) |
| DLS + 지표 감속 (이 컨트롤러) | 0.21 rad/s | 122.3 mm | 3.41° | **0.1000** | **+0.100 rad (경계 앞에서 멈춤)** |

역행렬·DLS 의 값은 Python `velocity_demo` 결과와 같다. 이 컨트롤러는 손목 지표가 경계 0.10 에 닿는 순간 그 방향으로는 더 가지 않고, 대신 경로를 따라가지 못한 만큼(122 mm) 오차가 남는다.
손목 특이점 앞에서는 손의 위치와 방향을 둘 다 지킬 수 없다. 예전에는 위치 오차가 47.3 mm 로 더 작았지만, 손을 명령에 없이 23.8° 기울여서 얻은 값이었다.
모의 하드웨어에서 같은 명령(아래로 5 cm/s, 6초)을 보낸 CI 확인에서도 최소 손목 지표 0.1000, 끝 q5 = +0.100 rad 로 같은 곳에서 멈췄다.

### 경계 앞에서 손이 움직이는 모습

일정한 직선 속도 명령(5 cm/s 안팎, 손 방향은 그대로)을 계속 주었을 때를 고치기 전후로 비교한 것이다 (속도 한계 25%, 가속도 한계 5 rad/s², 닫힌 루프 시뮬레이션).
'손 속도 / 명령' 은 $\|J\dot{q}\| / \|\dot{x}\|$ 의 최댓값으로, 1 이하면 손이 명령보다 크게 움직인 적이 없다는 뜻이다.

| 명령 | | 명령 방향으로 간 거리 | 옆으로 벗어난 거리 | 손이 기운 각 | 손 속도 / 명령 |
|---|---|---|---|---|---|
| 팔을 곧게 뻗기 (팔꿈치, 4초) | 전 | −43.6 mm | 255.0 mm | 51.2° | 10.36 |
| | **후** | 111.7 mm | 0.8 mm | 0.4° | 1.00 |
| 어깨 축 쪽으로 당기기 (어깨, 4초) | 전 | 134.1 mm | 30.4 mm | 8.0° | 1.98 |
| | **후** | 127.8 mm | 1.0 mm | 0.2° | 1.00 |
| J3 가 접히는 한계까지 (4초) | 전 | 144.0 mm | 9.7 mm | 14.0° | 2.77 |
| | **후** | 119.1 mm | 13.3 mm | 0.9° | 1.00 |
| 아래로 내리기 (손목, 6초) | 전 | 351.1 mm | 8.9 mm | 30.9° | 3.01 |
| | **후** | 165.0 mm | **77.4 mm** | 4.4° | 0.97 |

손목에서는 옆으로 벗어난 거리가 오히려 늘었다. 막힌 방향이 '아래로' 와 '옆으로' 와 '기울기' 가 섞인 방향이라, 그 성분만 지우면 손이 경계를 따라 비스듬히 미끄러진다.
예전에는 손을 30.9° 기울이면서 명령한 거리(300 mm)보다 더 내려갔다. 경계 앞에서 옆으로 미끄러지는 것도 안 되는 작업이면, 상위 프로그램이 `~/state` 의 지표를 보고 명령을 멈춰야 한다.

## 실행

`setup.sh` 가 이 패키지도 같이 빌드한다. 이 패키지만 빌드·시험하려면 아래처럼 한다.

```bash
cd ~/colcon_ws
rosdep install -i -y --from-paths src/singularity_analysis/singularity_avoidance_controller src/singularity_analysis/singularity_analysis_cpp src/singularity_analysis/my_robot_description
colcon build --packages-up-to singularity_avoidance_controller
colcon test --packages-select singularity_avoidance_controller && colcon test-result --verbose
```

### 로봇 없이: 모의 하드웨어

ros2_control 의 `mock_components/GenericSystem`(위치 명령을 그대로 관절 위치로 돌려준다)으로 controller_manager 와 이 컨트롤러를 실제로 띄운다.
시작 자세는 `velocity_demo` 와 같은 (0, −0.3, 1.2, 0, 0.3, 0) 이다.

```bash
ros2 launch singularity_avoidance_controller mock_demo.launch.py          # RViz 함께 (rviz:=false 로 끈다)
# 다른 터미널
ros2 run singularity_avoidance_controller twist_demo.py                   # 아래로 5 cm/s, 5초 → 손목 특이점 앞에서 멈춘다
ros2 run singularity_avoidance_controller twist_demo.py --vz 0 --vx 0.05  # 다른 방향
ros2 topic echo /singularity_avoidance_controller/state
```

분석 대시보드와 같이 보려면 다른 터미널에서 `ros2 launch singularity_analysis analysis.launch.py mode:=real joint_states_topic:=/joint_states` 를 띄운다.

### 명령 보내기

```bash
ros2 topic pub -r 50 /singularity_avoidance_controller/reference geometry_msgs/msg/TwistStamped \
  "{twist: {linear: {x: 0.0, y: 0.0, z: -0.03}, angular: {x: 0.0, y: 0.0, z: 0.0}}}"
```

선속도는 m/s, 각속도는 rad/s 이고, 좌표계는 URDF 루트 링크(`base_link`), 기준점은 `end_link`(`link_6`) 원점이다. 헤더의 frame_id 는 아직 보지 않는다.

## 매개변수

[`config/m0609_controllers.yaml`](config/m0609_controllers.yaml) 에 기본값과 설명이 있다.

| 이름 | 기본값 | 뜻 |
|---|---|---|
| `joints` | joint_1 ~ joint_6 | URDF 사슬 순서와 같아야 한다 |
| `command_interface` | `position` | `position`(적분해서 위치 명령) 또는 `velocity` |
| `robot_description` / `urdf_file` | — | 로봇 모델. 둘 다 비우면 controller_manager 의 모델을 쓴다 (Jazzy 부터). `urdf_file` 은 경로 또는 `package://`, `.xacro` 도 된다 |
| `end_link`, `wrist_link` | `link_6`, `link_5` | 말단·손목 중심 |
| `command_timeout` | 0.2 s | 새 명령이 없으면 멈추기까지 |
| `dls_epsilon`, `dls_lambda_max` | 0.05, 0.05 | DLS |
| `avoid` | wrist, elbow, shoulder | 피할 특이점 |
| `stop_indices` | 0.10, 0.10, 0.05 | 들어가지 않을 지표 경계 [손목, 팔꿈치, 어깨] |
| `influence_factor` | 3.0 | 경계 × 이 값부터 감속한다 |
| `damper_gain` | 2.0 1/s | 클수록 경계 가까이까지 빨리 다가간다 |
| `escape_gain` | 0.0 1/s | 경계 안쪽에서 벗어나는 속도 (0 = 스스로 움직이지 않는다) |
| `max_joint_velocity` | (없음) | 6개를 직접 준다. 없으면 URDF 한계 × `velocity_limit_factor` |
| `velocity_limit_factor` | 0.25 | |
| `position_margin`, `position_gain` | 0.05 rad, 10 1/s | 관절 위치 한계 |
| `max_joint_acceleration` | 5.0 rad/s² | 0 이면 끈다. 경계 앞 제동 거리도 이 값으로 잡으므로 로봇이 실제로 낼 수 있는 값이어야 한다 |
| `state_publish_rate` | 50 Hz | `~/state` |

### `~/state` (std_msgs/Float64MultiArray)

| 칸 | 뜻 |
|---|---|
| 0~2 | 지표 손목·팔꿈치·어깨 |
| 3~5 | 지표 변화 속도 $\dot{s}$ (영향 구간 밖이면 0) |
| 6 | σmin |
| 7 | 쓴 감쇠 계수 λ |
| 8 | 속도 한계로 곱한 비율 (1 = 그대로) |
| 9 | 켜진 기능 비트: 1 DLS, 2 손목 감속, 4 팔꿈치 감속, 8 어깨 감속, 16 위치 한계, 32 속도 축소, 64 가속 제한 |
| 10 | 마지막 명령을 받은 뒤 지난 시간 (s, 없으면 −1) |
| 11~16 | 관절 속도 명령 q̇ (rad/s) |

## 실제 로봇에 붙이기 (아직 확인하지 않음)

두산 드라이버([doosan-robot2](https://github.com/DoosanRobotics/doosan-robot2))도 ros2_control 을 쓴다. 아래 순서로 확인하면서 붙인다.
**이름(네임스페이스·컨트롤러·인터페이스)은 드라이버 브랜치마다 다를 수 있으므로 실제로 보고 맞춰야 한다.**

1. 에뮬레이터로 드라이버를 띄운다: `ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=virtual model:=m0609`
2. 하드웨어 인터페이스를 확인한다: `ros2 control list_hardware_interfaces -c /dsr01/controller_manager`
   - `joint_1/position` 같은 **명령 인터페이스가 있는지**, 이름에 접두사가 붙는지 보고 `joints`, `command_interface` 를 맞춘다.
3. 드라이버 기본 컨트롤러가 같은 명령 인터페이스를 쥐고 있으면 끈다: `ros2 control list_controllers -c /dsr01/controller_manager` → `ros2 control set_controller_state <그 컨트롤러> inactive -c /dsr01/controller_manager`
4. 이 컨트롤러를 불러와 켠다. 드라이버의 컨트롤러 yaml 에 `config/m0609_controllers.yaml` 의 `singularity_avoidance_controller` 부분을 넣거나, spawner 로
   `ros2 run controller_manager spawner singularity_avoidance_controller -c /dsr01/controller_manager --param-file <yaml>` 를 쓴다 (Humble spawner 는 `--param-file` 이 없으므로 yaml 에 넣는 쪽을 쓴다).
   - 실제 로봇에서는 `urdf_file` 을 빼면 Jazzy 는 드라이버의 모델을 쓴다. Humble 은 `urdf_file: package://my_robot_description/urdf/m0609.urdf.xacro` 를 준다.
   - `velocity_limit_factor: 0.1` 부터 시작한다.
5. `twist_demo.py --controller singularity_avoidance_controller` 를 아주 작은 속도(`--vz -0.01`)부터 보낸다. `~/state` 와 분석 대시보드로 지표가 경계 앞에서 멈추는지 확인한다.
6. 같은 순서를 `mode:=real` 에서 반복한다.

## 확인 상태

| 항목 | 상태 |
|---|---|
| Humble · Jazzy 에서 빌드 | CI (`cpp` 작업) |
| 지표·Jacobian·기울기가 분석 패키지(C++ 판)와 같음 | gtest |
| DLS·감속·한계 각각의 동작 | gtest |
| 손목 특이점을 지나는 경로: 역행렬 폭주 / DLS 는 지나감 / 이 컨트롤러는 경계 앞에서 멈춤 | gtest (닫힌 루프 시뮬레이션) |
| pluginlib 으로 불러오기 | gtest |
| controller_manager + 모의 하드웨어에서 켜지고, 명령대로 움직이고, 경계 앞에서 멈추고, 명령을 끊으면 멈춤 | CI (`.github/scripts/controller_smoke_test.sh`) |
| 팔꿈치·어깨 특이점 쪽 명령, 둘이 겹치는 자세, 무작위 명령 200개: 어느 경계도 넘지 않고, 손이 명령보다 크게 움직이지 않음 | gtest (닫힌 루프 시뮬레이션) |
| 팔을 곧게 뻗거나 J3 한계에 닿을 때 손이 옆으로 휘둘리거나 기울지 않음 | gtest (닫힌 루프 시뮬레이션) |
| 속도 한계를 100% 로 올린 빠른 명령(0.25, 0.5 m/s): 제때 멈춰 경계도 관절 위치 한계도 넘지 않음 | gtest (닫힌 루프 시뮬레이션). 따로 돌린 무작위 명령 150번씩에서 넘은 횟수는 제동 거리를 넣기 전 52·110번, 넣은 뒤 0·0번 |
| 속도 한계 100% 에서 1 m/s + 2 rad/s 명령 | **드물게 경계를 넘는다** — 150번 중 5번 (제동 거리를 넣기 전 130번). 모두 팔을 접은 채 J2 가 빠르게 돌 때의 어깨 경계다. J2·J3 가 함께 돌아 기울기가 도중에 바뀌는 만큼을 미리 알지 못한다 |
| 속도 한계 100% 에서 손이 명령대로 움직이는지 | **명령보다 빨리 움직일 수 있다** — 시뮬레이션의 0.25 m/s 명령에서 최대 3.6배. 관절 속도가 바뀌어야 하는 만큼을 가속도 한계가 따라가지 못해서다. 기본 25% 에서는 1.00배 이하 |
| 두산 드라이버(에뮬레이터·실제 로봇)에 붙이기 | **안 함** — 위 순서대로 확인해야 한다 |
| 실제 제어 주기(1 kHz)에서 계산 시간 | **안 쟀다** |

## 파일 구성

```
include/singularity_avoidance_controller/
  avoidance.hpp        회피 계산 (ROS 와 무관, Eigen 고정 크기라 실시간 루프에서 메모리를 새로 잡지 않는다)
  arm_kinematics.hpp   URDF → KDL. 풀이기를 미리 잡아 두는 실시간용 기구학
  line_sim.hpp         로봇 없이 닫힌 루프로 돌려 보는 시뮬레이션 (velocity_demo 상황)
  singularity_avoidance_controller.hpp   ros2_control 컨트롤러
src/                   위 네 개의 구현
tools/line_through_singularity.cpp       시뮬레이션 결과를 표로 출력
config/m0609_controllers.yaml            controller_manager · 컨트롤러 설정
urdf/m0609_mock.urdf.xacro               M0609 + 모의 하드웨어
launch/mock_demo.launch.py               로봇 없이 띄우기
scripts/twist_demo.py                    Twist 명령을 보내고 상태를 요약
test/test_avoidance.cpp                  gtest (계산 · 분석 패키지와 비교 · 닫힌 루프)
test/test_load_controller.cpp            gtest (pluginlib)
```
