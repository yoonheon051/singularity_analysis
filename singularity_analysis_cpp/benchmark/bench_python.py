"""
분석 계산 시간 재기 (Python 판, 실제 분석 노드와 같은 Robotics Toolbox 모델). bench_cpp.cpp 와 같은 자세·같은 단계.

    python3 bench_python.py <URDF 파일> [반복 수]      → 결과를 JSON 한 줄로 출력

단계: analyze, gradient, geometry, status(상태 dict + json.dumps), total — 뜻은 bench_cpp.cpp 머리말 참고
"""
import json
import sys
import time

import numpy as np

from singularity_analysis import singularity as sg
from singularity_analysis import status as st
from singularity_analysis.robot_model import load_robot

POSES = [
    [0, -0.3, 1.2, 0, 1.0, 0],
    [0, -0.3, 1.2, 0, 0.05, 0],
    [0, 0.5, 0.05, 0, 1.0, 0],
    [0, 0.4, -0.85, 0, 1.0, 0],
]
QDOT = np.array([0.02, -0.03, 0.05, 0.01, -0.04, 0.02])


def time_us(iters, fn, poses):
    """fn 을 poses × iters 번 돌려 한 번 평균 시간(µs). 처음 몇 번은 데우기로 버린다"""
    for w in range(20):
        fn(w % len(poses))
    t0 = time.perf_counter()
    for _ in range(iters):
        for i in range(len(poses)):
            fn(i)
    return (time.perf_counter() - t0) * 1e6 / (iters * len(poses))


def main():
    if len(sys.argv) < 2:
        sys.exit('사용법: bench_python.py <URDF 파일> [반복 수]')
    iters = int(sys.argv[2]) if len(sys.argv) > 2 else 200
    robot = load_robot(sys.argv[1])
    poses = [np.array(p, dtype=float) for p in POSES]
    pre = [sg.analyze(robot, q) for q in poses]
    pre_grad = [st.index_gradient(robot, q, base=a['indices']) for q, a in zip(poses, pre)]
    pre_geom = [st.arm_geometry(robot, q, J=a['J']) for q, a in zip(poses, pre)]

    def total(i):
        q = poses[i]
        a = sg.analyze(robot, q)
        grad = st.index_gradient(robot, q, base=a['indices'])
        geom = st.arm_geometry(robot, q, J=a['J'])
        return json.dumps(st.build_status(a, q, qdot=QDOT, grad=grad, stamp=1.0, geometry=geom), allow_nan=False)

    result = {
        'impl': 'python',
        'iterations': iters * len(poses),
        'analyze_us': time_us(iters, lambda i: sg.analyze(robot, poses[i]), poses),
        'gradient_us': time_us(iters, lambda i: st.index_gradient(robot, poses[i], base=pre[i]['indices']), poses),
        'geometry_us': time_us(iters, lambda i: st.arm_geometry(robot, poses[i], J=pre[i]['J']), poses),
        'status_us': time_us(iters, lambda i: json.dumps(
            st.build_status(pre[i], poses[i], qdot=QDOT, grad=pre_grad[i], stamp=1.0, geometry=pre_geom[i]),
            allow_nan=False), poses),
        'total_us': time_us(iters, total, poses),
    }
    print(json.dumps(result))


if __name__ == '__main__':
    main()
