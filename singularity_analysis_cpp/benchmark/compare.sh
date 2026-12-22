#!/usr/bin/env bash
# Python 판과 C++ 판의 분석 계산 시간을 같은 자세·같은 단계로 재서 표로 출력 (마크다운)
#   GitHub Actions 에서는 작업 요약(GITHUB_STEP_SUMMARY)에도 붙인다
#
#   singularity_analysis_cpp/benchmark/compare.sh <워크스페이스> [Python 반복 수] [C++ 반복 수]
#   (setup.sh 로 빌드한 워크스페이스. env.sh 를 불러 Robotics Toolbox 와 두 패키지를 쓴다)
set -eo pipefail
WS="$1"
PY_ITERS="${2:-200}"
CPP_ITERS="${3:-2000}"
HERE="$(cd "$(dirname "$0")" && pwd)"
URDF="$HERE/../../my_robot_description/urdf/m0609.urdf.xacro"

# shellcheck source=/dev/null
source "$WS/env.sh"
set -u

PY_JSON="$(python3 "$HERE/bench_python.py" "$URDF" "$PY_ITERS")"
CPP_JSON="$(ros2 run singularity_analysis_cpp bench_analysis "$URDF" "$CPP_ITERS")"

TABLE="$(PY_JSON="$PY_JSON" CPP_JSON="$CPP_JSON" python3 - <<'PY'
import json, os, platform
py, cpp = json.loads(os.environ['PY_JSON']), json.loads(os.environ['CPP_JSON'])
rows = [('analyze', 'Jacobian·SVD·지표·타원체 (관절 메시지마다)'),
        ('gradient', '지표 기울기 (status 마다)'),
        ('geometry', '로봇팔 그림용 순기구학 (status 마다)'),
        ('status', '상태 JSON 만들기 (status 마다)'),
        ('total', '합계: status 한 번 내는 데 드는 계산')]
print(f"### 분석 계산 시간: Python vs C++ ({os.environ.get('ROS_DISTRO', '?')}, {platform.processor() or platform.machine()})\n")
print('| 단계 | Python (µs) | C++ (µs) | 배수 |')
print('|---|---:|---:|---:|')
for key, desc in rows:
    p, c = py[f'{key}_us'], cpp[f'{key}_us']
    print(f'| {key} — {desc} | {p:,.1f} | {c:,.1f} | **{p / c:,.0f}×** |')
p, c = py['total_us'], cpp['total_us']
print(f"\n한 코어로 낼 수 있는 최대 status 빈도: Python 약 {1e6 / p:,.0f} Hz, C++ 약 {1e6 / c:,.0f} Hz")
print(f"(반복: Python {py['iterations']}회, C++ {cpp['iterations']}회, 자세 4개 평균)")
PY
)"
echo "$TABLE"
if [[ -n "${GITHUB_STEP_SUMMARY:-}" ]]; then echo "$TABLE" >> "$GITHUB_STEP_SUMMARY"; fi
