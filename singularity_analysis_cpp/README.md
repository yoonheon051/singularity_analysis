# singularity_analysis_cpp — C++ 분석 노드

`singularity_analysis` 의 실시간 분석 노드(`m0609_ros_analyzer.py`)를 C++ 로 옮긴 ROS2 패키지입니다.
**같은 토픽, 같은 `/singularity/status` JSON, 같은 CSV** 를 내므로 대시보드·RViz·Unity 뷰어를 그대로 씁니다.

| | Python 판 | C++ 판 |
|---|---|---|
| ROS | rclpy | rclcpp |
| 기구학 (Jacobian · 순기구학) | Robotics Toolbox | KDL (`kdl_parser`) |
| 선형대수 (SVD · 행렬식) | NumPy | Eigen |
| 계산 식 | `singularity.py` · `status.py` | `src/singularity.cpp` (같은 식, 같은 상수) |

## 실행

`setup.sh` 가 이 패키지도 같이 빌드합니다.

```bash
source ~/colcon_ws/env.sh
ros2 launch singularity_analysis analysis.launch.py impl:=cpp                 # 시뮬레이션
ros2 launch singularity_analysis analysis.launch.py mode:=real impl:=cpp      # 실제 로봇
ros2 run singularity_analysis_cpp analyzer --ros-args -p urdf_file:=<URDF 또는 xacro>   # 노드만
```

이 패키지만 빌드·시험하려면:

```bash
cd ~/colcon_ws
rosdep install -i -y --from-paths src/singularity_analysis/singularity_analysis_cpp src/singularity_analysis/my_robot_description
colcon build --packages-up-to singularity_analysis_cpp
colcon test --packages-select singularity_analysis_cpp && colcon test-result --verbose
```

파라미터(`results_dir`, `joint_states_topic`, `robot_description_topic`, `urdf_file`, `status_rate_hz`, `warn_factor`)와 토픽은
Python 판과 같습니다 → [docs/usage.md](../docs/usage.md#분석-노드-analyzer).

## 구조

```
include/singularity_analysis_cpp/
  json.hpp           작은 JSON (만들기·쓰기·읽기). 외부 라이브러리 없음, 숫자는 Python json 과 같은 모양
  joint_velocity.hpp 관절 속도: velocity 를 그대로 쓰거나 차분으로 추정 (Python 판 _joint_velocity 와 같은 규칙)
  kinematics.hpp     URDF → KDL 사슬. 루트 → link_6 사슬만 쓰므로 그리퍼가 붙은 URDF 여도 팔 6축
  singularity.hpp    지표 · 특이점 분류 · 타원체 · 근접도 · 기울기 · 상태 JSON (singularity.py · status.py 와 1:1)
src/
  analyzer_node.cpp  ROS2 노드: 구독 · CSV · 지표 토픽 · 타원체 마커 · /singularity/status
test/
  test_joint_velocity.cpp  gtest (관절 속도 추정, NaN 처리)
  test_singularity.cpp  gtest
  make_reference.py     Python 판으로 기준값(reference.json)을 만드는 스크립트
  reference.json        12개 자세의 Python 판 결과
```

계산 라이브러리(`singularity_core`)는 ROS 메시지를 쓰지 않습니다. 다른 C++ 코드에서도 링크해 쓸 수 있습니다.

## Python 판과 같은 값을 내는지

`test/test_singularity.cpp` 가 `reference.json` 의 12개 자세(보통 자세, 손목·팔꿈치·어깨 특이점 근처, 모두 0, 무작위 6개)마다
Python 판과 비교합니다.

- 말단·손목 중심 Jacobian, 가동성, 조건수, σmin, 세 지표, 특이점 종류
- 네 타원체. 특이벡터 부호는 라이브러리마다 다를 수 있으므로 `U diag(σ²) Uᵀ` 로 비교합니다.
- 지표 기울기. 전진 차분이라 허용 오차를 1e-5 로 둡니다.
- `/singularity/status` 전체: 열쇠, 순서, 정수·실수 모양, 값

Python 쪽 식을 바꾸면 기준값을 다시 만들고, C++ 도 같이 고칩니다.

```bash
python3 singularity_analysis_cpp/test/make_reference.py            # 저장소 최상위에서 (numpy, pytest 필요)
python3 singularity_analysis_cpp/test/make_reference.py --check    # CI 가 하는 확인
```

`make_reference.py` 는 Robotics Toolbox 대신 시험용 NumPy 기구학(`singularity_analysis/test/conftest.py` 의 `ReferenceRobot`)을 씁니다.
이 기구학이 Toolbox 와 같은 값을 내는지는 `test_toolbox.py` 가 따로 확인합니다.

## 다른 점

- 관절 속도를 `/joint_states` 의 velocity 없이 추정할 때, 시각은 `std::chrono::steady_clock` 을 씁니다 (Python 판: `time.monotonic`). 결과는 같습니다.
- `urdf_file` 에 `.xacro` 를 주면 `xacro` 명령으로 처리합니다. 명령이 없거나 실패하면 파일을 그대로 읽습니다 (Python 판과 같음).
