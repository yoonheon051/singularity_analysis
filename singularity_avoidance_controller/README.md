# singularity_avoidance_controller — 특이점 회피 컨트롤러

`singularity_analysis` 가 특이점을 **보여 주는** 패키지라면, 이 패키지는 로봇이 특이점을 **피하게 만드는** ros2_control 컨트롤러(C++)입니다.
말단 속도 명령(Twist)을 받아, 특이점 근처에서는 위험한 방향의 움직임만 막고 나머지 방향으로는 그대로 움직이는 관절 명령을 냅니다.

> ⚠️ **아직 실제 M0609 에서 확인하지 않았습니다.** 확인한 것과 남은 것은 [확인 상태](#확인-상태)를 보세요.
> 실제 로봇에서는 처음에 에뮬레이터(`mode:=virtual`)와 낮은 속도(`velocity_limit_factor: 0.1`)로, 비상정지 버튼을 손에 들고 시작하세요.

## 무엇을 하나

```mermaid
flowchart LR
    T["~/reference<br/>TwistStamped<br/>(base_link 좌표계, link_6 원점)"] --> U
    S["joint_1..6/position<br/>(상태)"] --> U
    subgraph U["update() — 제어 주기마다 (기본 500 Hz)"]
        direction TB
        K["Jacobian · 세 지표<br/>(KDL, 미리 잡아 둔 풀이기)"] --> D["1. DLS"] --> V["2. 지표 감속"] --> L["3~5. 위치·속도·가속도 한계"]
    end
    U --> C["joint_1..6/position 또는 velocity<br/>(명령)"]
    U --> P["~/state<br/>Float64MultiArray"]
```

1. **감쇠 최소제곱 (DLS)** — $\dot{q} = J^T (JJ^T + \lambda^2 I)^{-1} \dot{x}$. 최소 특이값 σmin 이 ε 보다 작을 때만 $\lambda^2 = (1 - (\sigma_{min}/\varepsilon)^2)\lambda_{max}^2$ 로 켭니다.
   [`velocity_demo`](../docs/theory.md#속도-명령-폭주와-감쇠-최소제곱-dls) 와 같은 식이고, 특이점에서 관절 속도가 폭주하지 않게 합니다.
2. **특이점 지표 감속 (velocity damper)** — DLS 만으로는 속도는 작아도 특이점을 **그대로 지나갑니다**(q5 가 0 을 넘어 4·6번 축이 뒤집힘).
   그래서 분석 패키지의 세 지표 $s$ (손목·팔꿈치·어깨, 0 이면 특이점, [유도](../docs/theory.md#특이점-종류-분류))가 영향 구간에 들어오면
   지표가 줄어드는 속도를 제한합니다.

   $$\dot{s} = \nabla_q s \cdot \dot{q} \;\ge\; b(s), \qquad
   b(s) = \begin{cases} -k\,\dfrac{(s - s_{stop})(s_{infl} - s_{stop})}{s_{infl} - s} & s_{stop} < s < s_{infl} \\[2mm] k_{esc}\,(s_{stop} - s) & s \le s_{stop} \end{cases}$$

   - $s_{stop}$ = 대시보드의 '특이점 근처' 경계 (손목 0.10 ≈ 5.7°, 팔꿈치 0.10, 어깨 0.05 ≈ 3.9 cm), $s_{infl} = 3 s_{stop}$ = 대시보드 근접도 0% 지점
   - 경계에 가까울수록 다가가는 속도가 0 으로 줄어, 연속 시간에서는 경계를 넘지 않습니다.
   - 지키지 못하면 $\dot{q}$ 를 $\nabla_q s$ 방향으로만 가장 조금 고칩니다 → **다가가는 성분만 지우고 나머지(안전한 방향)는 그대로**.
   - $k_{esc}$ (`escape_gain`) 는 기본 0: 경계 안쪽에서 시작해도 명령 없이 스스로 움직이지 않고, 더 들어가지만 않습니다.
3. **관절 위치 한계** — 한계 + 여유(0.05 rad) 쪽으로 가는 속도를 남은 거리에 비례해 줄임
4. **관절 속도 한계** — URDF 최고 속도 × `velocity_limit_factor`(기본 0.25). 넘으면 전체를 같은 비율로 줄여 방향 유지
5. **관절 가속도 한계** — 주기마다 속도 변화를 자름 (기본 5 rad/s²)

명령이 `command_timeout`(0.2 s) 동안 오지 않으면 0 으로 보고 멈춥니다. `position` 명령이면 측정값이 아니라 마지막 명령을 적분해 처지지 않게 합니다.

### 로봇 없이 계산해 본 결과

`velocity_demo` 와 같은 상황(말단 방향을 고정하고 아래로 25 cm 를 5 cm/s 로, 손목 특이점을 지나가는 경로)을 이 컨트롤러의 계산으로 닫힌 루프 적분한 결과입니다.
CI 가 매번 계산해 작업 요약에 표로 남깁니다(`ros2 run singularity_avoidance_controller line_through_singularity <URDF>`).

| 방법 | 관절 속도 | 손목 특이점 |
|---|---|---|
| 역행렬 $J^{-1}$ | 수천 rad/s 로 폭주 | 지나감 |
| DLS 만 | 1 rad/s 미만 | **그래도 지나감** (q5 가 0 을 넘어 뒤집힘) |
| DLS + 지표 감속 (이 컨트롤러) | 속도 한계 안 | **경계(지표 0.10) 앞에서 멈춤** — 그 방향 경로는 포기 |

## 실행

`setup.sh` 가 이 패키지도 같이 빌드합니다. 이 패키지만:

```bash
cd ~/colcon_ws
rosdep install -i -y --from-paths src/singularity_analysis/singularity_avoidance_controller src/singularity_analysis/singularity_analysis_cpp src/singularity_analysis/my_robot_description
colcon build --packages-up-to singularity_avoidance_controller
colcon test --packages-select singularity_avoidance_controller && colcon test-result --verbose
```

### 로봇 없이: 모의 하드웨어

ros2_control 의 `mock_components/GenericSystem` (위치 명령을 그대로 관절 위치로 돌려줌) 으로 controller_manager 와 이 컨트롤러를 실제로 띄웁니다.
시작 자세는 `velocity_demo` 와 같은 (0, −0.3, 1.2, 0, 0.3, 0) 입니다.

```bash
ros2 launch singularity_avoidance_controller mock_demo.launch.py          # RViz 함께 (rviz:=false 로 끔)
# 다른 터미널
ros2 run singularity_avoidance_controller twist_demo.py                   # 아래로 5 cm/s, 5초 → 손목 특이점 앞에서 멈춤
ros2 run singularity_avoidance_controller twist_demo.py --vz 0 --vx 0.05  # 다른 방향
ros2 topic echo /singularity_avoidance_controller/state
```

분석 대시보드와 같이 보려면 다른 터미널에서 `ros2 launch singularity_analysis analysis.launch.py mode:=real joint_states_topic:=/joint_states`.

### 명령 보내기

```bash
ros2 topic pub -r 50 /singularity_avoidance_controller/reference geometry_msgs/msg/TwistStamped \
  "{twist: {linear: {x: 0.0, y: 0.0, z: -0.03}, angular: {x: 0.0, y: 0.0, z: 0.0}}}"
```

선속도 m/s, 각속도 rad/s, 좌표계는 URDF 루트 링크(`base_link`), 기준점은 `end_link`(`link_6`) 원점입니다. 헤더의 frame_id 는 아직 보지 않습니다.

## 매개변수

[`config/m0609_controllers.yaml`](config/m0609_controllers.yaml) 에 기본값과 설명이 있습니다.

| 이름 | 기본값 | 뜻 |
|---|---|---|
| `joints` | joint_1 ~ joint_6 | URDF 사슬 순서와 같아야 함 |
| `command_interface` | `position` | `position`(적분해서 위치 명령) 또는 `velocity` |
| `robot_description` / `urdf_file` | — | 로봇 모델. 둘 다 비우면 controller_manager 의 모델 (Jazzy 부터). `urdf_file` 은 경로 또는 `package://`, `.xacro` 가능 |
| `end_link`, `wrist_link` | `link_6`, `link_5` | 말단·손목 중심 |
| `command_timeout` | 0.2 s | 새 명령이 없으면 멈추기까지 |
| `dls_epsilon`, `dls_lambda_max` | 0.05, 0.05 | DLS |
| `avoid` | wrist, elbow, shoulder | 피할 특이점 |
| `stop_indices` | 0.10, 0.10, 0.05 | 들어가지 않을 지표 경계 [손목, 팔꿈치, 어깨] |
| `influence_factor` | 3.0 | 경계 × 이 값부터 감속 |
| `damper_gain` | 2.0 1/s | 클수록 경계 가까이까지 빨리 다가감 |
| `escape_gain` | 0.0 1/s | 경계 안쪽에서 벗어나는 속도 (0 = 스스로 움직이지 않음) |
| `max_joint_velocity` | (없음) | 6개 직접 지정. 없으면 URDF 한계 × `velocity_limit_factor` |
| `velocity_limit_factor` | 0.25 | |
| `position_margin`, `position_gain` | 0.05 rad, 10 1/s | 관절 위치 한계 |
| `max_joint_acceleration` | 5.0 rad/s² | 0 이면 끔 |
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

두산 드라이버([doosan-robot2](https://github.com/DoosanRobotics/doosan-robot2))도 ros2_control 을 씁니다. 아래 순서로 확인하면서 붙이면 됩니다.
**이름(네임스페이스·컨트롤러·인터페이스)은 드라이버 브랜치마다 다를 수 있어 실제로 보고 맞춰야 합니다.**

1. 에뮬레이터로 드라이버를 띄움: `ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=virtual model:=m0609`
2. 하드웨어 인터페이스 확인: `ros2 control list_hardware_interfaces -c /dsr01/controller_manager`
   - `joint_1/position` 같은 **명령 인터페이스가 있는지**, 이름에 접두사가 붙는지 → `joints`, `command_interface` 를 맞춤
3. 드라이버 기본 컨트롤러가 같은 명령 인터페이스를 쥐고 있으면 끔: `ros2 control list_controllers -c /dsr01/controller_manager` → `ros2 control set_controller_state <그 컨트롤러> inactive -c /dsr01/controller_manager`
4. 이 컨트롤러를 불러와 켬: 드라이버의 컨트롤러 yaml 에 `config/m0609_controllers.yaml` 의 `singularity_avoidance_controller` 부분을 넣거나, spawner 로
   `ros2 run controller_manager spawner singularity_avoidance_controller -c /dsr01/controller_manager --param-file <yaml>` (Humble spawner 는 `--param-file` 이 없어 yaml 에 넣는 쪽)
   - 실제 로봇에서는 `urdf_file` 을 빼면 Jazzy 는 드라이버의 모델을 씀. Humble 은 `urdf_file: package://my_robot_description/urdf/m0609.urdf.xacro`
   - `velocity_limit_factor: 0.1` 부터
5. `twist_demo.py --controller singularity_avoidance_controller` 를 아주 작은 속도(`--vz -0.01`)부터. `~/state` 와 분석 대시보드로 지표가 경계 앞에서 멈추는지 확인
6. 같은 순서를 `mode:=real` 에서 반복

## 확인 상태

| 항목 | 상태 |
|---|---|
| Humble · Jazzy 에서 빌드 | CI (`cpp` 작업) |
| 지표·Jacobian·기울기가 분석 패키지(C++ 판)와 같음 | gtest |
| DLS·감속·한계 각각의 동작 | gtest |
| 손목 특이점을 지나는 경로: 역행렬 폭주 / DLS 는 지나감 / 이 컨트롤러는 경계 앞에서 멈춤 | gtest (닫힌 루프 시뮬레이션) |
| pluginlib 으로 불러오기 | gtest |
| controller_manager + 모의 하드웨어에서 켜지고, 명령대로 움직이고, 경계 앞에서 멈추고, 명령을 끊으면 멈춤 | CI (`.github/scripts/controller_smoke_test.sh`) |
| 팔꿈치·어깨 특이점 쪽 경로 | **안 함** (같은 식이지만 닫힌 루프로는 손목만 확인) |
| 두산 드라이버(에뮬레이터·실제 로봇)에 붙이기 | **안 함** — 위 순서대로 확인 필요 |
| 실제 제어 주기(1 kHz)에서 계산 시간 | **안 잼** |

## 구조

```
include/singularity_avoidance_controller/
  avoidance.hpp        회피 계산 (ROS 와 무관, Eigen 고정 크기라 실시간 루프에서 메모리를 새로 잡지 않음)
  arm_kinematics.hpp   URDF → KDL. 풀이기를 미리 잡아 두는 실시간용 기구학
  line_sim.hpp         로봇 없이 닫힌 루프로 돌려 보는 시뮬레이션 (velocity_demo 상황)
  singularity_avoidance_controller.hpp   ros2_control 컨트롤러
src/                   위 네 개의 구현
tools/line_through_singularity.cpp       시뮬레이션 결과를 표로
config/m0609_controllers.yaml            controller_manager · 컨트롤러 설정
urdf/m0609_mock.urdf.xacro               M0609 + 모의 하드웨어
launch/mock_demo.launch.py               로봇 없이 띄우기
scripts/twist_demo.py                    Twist 명령 보내고 상태 요약
test/test_avoidance.cpp                  gtest (계산 · 분석 패키지와 비교 · 닫힌 루프)
test/test_load_controller.cpp            gtest (pluginlib)
```
