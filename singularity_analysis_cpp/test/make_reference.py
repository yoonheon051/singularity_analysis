"""
C++ 판 시험용 기준값 만들기: Python 판(singularity.py · status.py)으로 여러 자세를 분석해 test/reference.json 에 쓴다.
C++ 시험(test_singularity.cpp)이 같은 URDF·같은 자세로 계산해서 이 값과 비교한다.

    python3 singularity_analysis_cpp/test/make_reference.py            # 다시 만들기
    python3 singularity_analysis_cpp/test/make_reference.py --check    # 지금 Python 판 결과와 파일이 같은지만 확인

기구학은 Robotics Toolbox 대신 시험용 NumPy 기구학(singularity_analysis/test/conftest.py 의 ReferenceRobot)을 쓴다.
ReferenceRobot 이 Toolbox 와 같은 값을 내는지는 test_toolbox.py 가 확인한다. 필요한 것: numpy, pytest (ROS 없어도 됨)
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..'))
PY_TEST = os.path.join(REPO, 'singularity_analysis', 'test')
sys.path.insert(0, PY_TEST)
sys.path.insert(0, os.path.join(REPO, 'singularity_analysis'))

from conftest import ELBOW_NEAR, NORMAL, URDF, WRIST_NEAR, ReferenceRobot  # noqa: E402
from singularity_analysis import robot_model as rm  # noqa: E402
from singularity_analysis import singularity as sg  # noqa: E402
from singularity_analysis import status as st  # noqa: E402

OUT = os.path.join(HERE, 'reference.json')

SHOULDER_NEAR = [0, 0.4, -0.85, 0, 1.0, 0]   # 손목 중심이 1번 축 가까이 (어깨 특이점)
SHOULDER_MID = [0, 0.4, -0.65, 0, 1.0, 0]    # 어깨 특이점 '주의' 구간
ZERO = [0, 0, 0, 0, 0, 0]                    # 팔이 곧게 선 자세 (손목·팔꿈치가 동시에 특이)


def poses():
    rng = np.random.default_rng(20261211)
    named = [('normal', NORMAL), ('wrist_near', WRIST_NEAR), ('elbow_near', ELBOW_NEAR),
             ('shoulder_near', SHOULDER_NEAR), ('shoulder_mid', SHOULDER_MID), ('zero', ZERO)]
    for i in range(6):
        named.append((f'random_{i}', rng.uniform(-np.pi, np.pi, 6).round(6).tolist()))
    return named


def ellipsoid_matrix(e):
    """타원체를 축 부호와 상관없는 행렬 U diag(σ²) Uᵀ 로 (SVD 의 특이벡터 부호는 라이브러리마다 다를 수 있음)"""
    U, s = e
    return (U @ np.diag(s ** 2) @ U.T).tolist()


def finite_or_none(v):
    v = float(v)
    return v if np.isfinite(v) else None


def case(robot, name, q, qdot):
    q = np.asarray(q, dtype=float)
    a = sg.analyze(robot, q)
    grad = st.index_gradient(robot, q, base=a['indices'])
    geometry = st.arm_geometry(robot, q, J=a['J'])
    status = st.build_status(a, q, qdot=np.asarray(qdot), grad=grad, stamp=1.0, geometry=geometry)
    return {
        'name': name,
        'q': q.tolist(),
        'qdot': list(qdot),
        'J': a['J'].tolist(),
        'J_wrist': robot.jacob0(q, end=sg.WRIST_LINK).tolist(),
        'manipulability': a['manipulability'],
        'condition_number': finite_or_none(a['condition_number']),
        'sigma_min': a['sigma_min'],
        'indices': a['indices'],
        'type': sg.label(a['types']),
        'ellipsoids': {k: ellipsoid_matrix(a[f'ellipsoid_{k}']) for k in ('linear', 'angular', 'arm', 'wrist')},
        'radii': {k: a[f'ellipsoid_{k}'][1].tolist() for k in ('linear', 'angular', 'arm', 'wrist')},
        'gradient': {k: v.tolist() for k, v in grad.items()},
        'status': json.loads(json.dumps(status, allow_nan=False)),
    }


def build():
    robot = ReferenceRobot(rm.arm_only_urdf(rm.read_urdf(URDF)))
    qdot = [0.02, -0.03, 0.05, 0.01, -0.04, 0.02]   # 도달 예상 시간·변화 속도가 나오도록 0 이 아닌 속도
    return {
        'urdf': os.path.relpath(URDF, REPO).replace(os.sep, '/'),
        'note': 'make_reference.py 로 만든 파일. 손으로 고치지 마세요',
        'cases': [case(robot, name, q, qdot) for name, q in poses()],
    }


def differences(a, b, path='', tol=1e-9):
    """a 와 b 가 다른 곳의 경로 목록. 숫자는 절대·상대 오차 tol 안이면 같다고 본다
    (NumPy·BLAS 버전에 따라 끝자리가 다를 수 있음). 완전히 특이한 자세의 조건수(> 1e12)는 반올림 오차라 값을 보지 않는다."""
    if isinstance(a, dict):
        if not isinstance(b, dict) or list(a) != list(b):
            return [f'{path}: 열쇠 {list(a)} / {list(b) if isinstance(b, dict) else b}']
        return [d for k in a for d in differences(a[k], b[k], f'{path}.{k}', tol)]
    if isinstance(a, list):
        if not isinstance(b, list) or len(a) != len(b):
            return [f'{path}: 길이']
        return [d for i, (x, y) in enumerate(zip(a, b)) for d in differences(x, y, f'{path}[{i}]', tol)]
    if isinstance(a, float) and isinstance(b, (int, float)) and not isinstance(b, bool):
        if path.endswith('condition_number') and a > 1e12 and b > 1e12:
            return []
        return [] if abs(a - b) <= tol * max(1.0, abs(a)) else [f'{path}: {a!r} / {b!r}']
    return [] if a == b else [f'{path}: {a!r} / {b!r}']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true', help='파일을 쓰지 않고, 지금 결과와 같은지만 확인')
    args = ap.parse_args()
    data = build()
    text = json.dumps(data, indent=1, ensure_ascii=False) + '\n'
    if args.check:
        with open(OUT, encoding='utf-8') as f:
            old = json.load(f)
        diff = differences(old, json.loads(text))
        if diff:
            print('\n'.join(diff[:20]))
            sys.exit(f'{OUT} 가 Python 판 결과와 다릅니다 ({len(diff)}곳). make_reference.py 로 다시 만드세요.')
        print('reference.json 이 Python 판 결과와 같습니다')
        return
    with open(OUT, 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)
    print(f'{OUT}: {len(data["cases"])} 자세')


if __name__ == '__main__':
    main()
