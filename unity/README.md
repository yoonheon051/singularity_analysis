# Unity 3D 뷰어

[← README](../README.md)

분석 노드가 계산한 결과를 **Unity 로 3D 로 보여 주는 뷰어**입니다. 웹 대시보드와 같은 데이터를 같은 길(rosbridge)로 받습니다.

> ⚠️ **검증 필요 (2026-12 기준)**: 아직 **실제 Unity 에디터에서 열어 보거나 Play·빌드해 보지 않았습니다.**
> 확인한 것은 Unity 없이 돌릴 수 있는 부분뿐입니다.
> - `Core/` 순수 C# 코드의 단위 시험 (`dotnet test`, CI 에서도 돎)
> - 분석 노드 JSON 과의 모양 일치 (`test_unity_contract.py`)
> - `Runtime/` 스크립트를 UnityEngine 흉내 라이브러리로 컴파일 (문법·타입 확인만)
>
> 처음 열 때 남은 확인 항목:
> - [ ] Unity 6 LTS 에서 프로젝트가 오류 없이 열리고 컴파일되는지 (Console 에 빨간 오류 없음)
> - [ ] **Singularity → Build Viewer Scene** 으로 장면·재질이 만들어지는지
> - [ ] Play 했을 때 rosbridge 에 붙어 로봇팔·타원체·정보 패널이 제대로 보이는지 (sim 모드 슬라이더로 움직여 보기)
> - [ ] 좌표 방향이 RViz 와 같은지 (로봇 앞 = Unity 앞, 위 = 위), 타원체 모양·색이 RViz 와 같은지
> - [ ] Windows 빌드 exe 가 `--ws=` 주소로 붙는지
> - [ ] 처음 열 때 생기는 `.meta` 파일과 `ProjectSettings/` 커밋

```mermaid
flowchart LR
    R["M0609<br/>(DRL·티치 펜던트·두산 드라이버가 움직임)"] -- "/joint_states" --> AN["analyzer (Python, ROS2)<br/>Jacobian·특이점 계산"]
    AN -- "/singularity/status<br/>/manipulability_ellipsoid" --> RB["rosbridge :9090"]
    RB -- WebSocket --> WEB["웹 대시보드"]
    RB -- WebSocket --> U["Unity 뷰어 (Windows 등)"]
```

- **역할 나누기**: 로봇을 움직이는 건 두산 쪽(DRL 프로그램, 티치 펜던트, ROS2 드라이버), 특이점 계산은 Python 분석 노드, Unity 는 **보여 주기만** 합니다. Unity 는 아무 토픽도 발행하지 않아서 로봇에 영향을 주지 않습니다.
- **ROS 쪽은 바꿀 것 없음**: `analysis.launch.py` 가 기본(`dashboard:=true`)으로 rosbridge 를 띄우므로 그대로 쓰면 됩니다.
- Unity 를 ROS 와 다른 PC(예: Windows 노트북)에서 켜도 됩니다. 같은 네트워크에서 `ws://<ROS PC IP>:9090` 으로 붙습니다.

## 화면

- **로봇팔**: `/singularity/status` 의 관절 원점·회전축으로 그린 막대 모형. 관절 구 색이 관절별 위험도(초록 → 노랑 → 빨강), 파란 막대는 회전축
- **가동성 타원체**: `/manipulability_ellipsoid` (RViz 와 같은 모양·색). 손목 중심에 팔(arm)·손목(wrist) 두 개
- **정보 패널(왼쪽 위)**: 연결 상태, 안전/주의/특이점 근처 + 근접도, 특이점 종류, 가동성·조건수, 손목·팔꿈치·어깨별 물리량·근접도·도달 예상 시간·벗어나는 방향, 관절각
- **관절 이름표**: J1~J6 옆에 위험도와 도달 예상 시간
- **카메라**: 오른쪽 버튼 끌기 = 회전, 가운데 버튼 끌기 = 이동, 휠 = 확대·축소, `F` = 처음 시점

로봇 3D 메시(STL)는 쓰지 않습니다. 웹 대시보드의 로봇팔 그림과 같은 정보(관절 위치·축)만으로 그려서 URDF·메시 없이 바로 돕니다.

## 처음 열기

1. [Unity Hub](https://unity.com/download) 를 설치하고 로그인한 뒤, **Unity 6 LTS** 에디터를 설치합니다 (개인 학습용은 Unity Personal 무료).
2. Unity Hub → **Add → Add project from disk** → 이 저장소의 `unity` 폴더를 고릅니다. 버전을 물으면 설치한 Unity 6 을 고릅니다.
3. 처음 열 때 패키지(Newtonsoft Json)를 받고 스크립트를 컴파일합니다 (몇 분).
4. 메뉴 **Singularity → Build Viewer Scene** 을 누르면 `Assets/Scenes/SingularityViewer.unity` 장면과 재질이 만들어지고 열립니다.
5. ROS 쪽에서 분석을 켭니다.
   ```bash
   source ~/colcon_ws/env.sh
   ros2 launch singularity_analysis analysis.launch.py            # 시뮬레이션 (슬라이더)
   # 또는 실제 로봇: ... mode:=real   (README 의 '실제 로봇에서 실행')
   ```
6. Unity 에서 **Play**. 정보 패널의 주소칸에 `ws://<ROS PC IP>:9090` 을 넣고 **다시 연결** (ROS 와 같은 PC 면 `ws://localhost:9090` 그대로).
   - 기본 주소를 바꾸려면 Hierarchy 의 `Rosbridge` 오브젝트 → `Rosbridge Client` → `Url`.
   - 빌드한 실행 파일은 `--ws=ws://192.168.0.10:9090` 처럼 주소를 넘길 수 있습니다.

연결이 안 되면:
- ROS PC 에서 `ss -ltnp | grep 9090` 으로 rosbridge 가 떠 있는지, 같은 주소로 웹 대시보드(`http://<ROS PC IP>:8080`)가 열리는지 먼저 확인하세요. 대시보드가 되면 Unity 도 됩니다.
- 방화벽(Ubuntu `ufw`)이 9090 을 막고 있지 않은지 확인하세요.

## 실행 파일로 만들기

**File → Build Profiles → Windows** (Unity 6) 에서 장면이 `Assets/Scenes/SingularityViewer.unity` 인지 확인하고 Build. 만든 폴더의 exe 를 실행합니다.

## 파일 구성

```
unity/
├── Assets/SingularityViewer/
│   ├── Core/            # Unity 없이 도는 순수 C#: rosbridge 프로토콜, 상태 JSON, ROS↔Unity 좌표 변환, 색·글자
│   ├── Runtime/         # 화면: RosbridgeClient(WebSocket), ViewerController, ArmView, EllipsoidView, HudView, OrbitCamera
│   └── Editor/          # SceneBuilder: 메뉴로 장면·재질 만들기 (장면 파일을 저장소에 두지 않음)
├── Packages/manifest.json
├── CoreTests/           # Core/*.cs 를 dotnet 으로 빌드·시험 (Unity 없이, CI 에서 돎)
│   └── fixtures/        # 상태 JSON 예시. Python 시험(test_unity_contract.py)이 같은 모양인지 확인
└── COLCON_IGNORE        # colcon 이 이 폴더를 ROS 패키지로 찾지 않게
```

좌표: ROS 는 오른손(x 앞·y 왼쪽·z 위), Unity 는 왼손(x 오른쪽·y 위·z 앞)이라 `Unity(x, y, z) = (−ROS.y, ROS.z, ROS.x)` 로 바꿉니다 (`Core/RosFrame.cs`, Unity Robotics ROS-TCP-Connector 와 같은 규칙).

## 시험

```bash
dotnet test unity/CoreTests/SingularityViewer.Core.Tests     # .NET 8 SDK
python -m pytest singularity_analysis/test/test_unity_contract.py
```

- C# 시험: rosbridge 메시지, 상태 JSON 읽기(예시 + 분석 노드가 실제로 만든 JSON), 좌표·회전 변환, 타원체 마커, 색·글자.
- Python 시험: `build_status()` 가 만드는 JSON 이 C# 시험의 예시와 같은 모양인지. 상태 JSON 필드를 바꾸면 이 시험이 먼저 깨지니, 그때는 `Core/SingularityStatus.cs` 와 `CoreTests/fixtures/` 도 같이 고칩니다.
- `Runtime/`·`Editor/` 스크립트는 Unity 에디터에서만 컴파일됩니다 (CI 에서는 확인하지 않음).
