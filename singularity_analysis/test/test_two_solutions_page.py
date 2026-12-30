"""
설명 페이지 docs/two-solutions.html 이 저장소의 모델과 같은지 확인

- 페이지에 적은 치수·한계가 URDF·singularity.py·회피 컨트롤러와 같은지
- 페이지의 두 답이 실제로 같은 손목 위치에 닿고, J3 속도·팔꿈치 지표가 URDF 로 계산한 Jacobian 과 같은지
  (페이지의 JavaScript 를 node 로 실행. node 가 없으면 건너뜀)
- '답은 8개' 표의 여덟 자세가 모두 같은 손 위치·방향인지
"""
import json
import math
import os
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from conftest import PKG_DIR, URDF, needs_urdf

from singularity_analysis import singularity as sg

PAGE = os.path.normpath(os.path.join(PKG_DIR, '..', 'docs', 'two-solutions.html'))
AVOIDANCE = os.path.normpath(os.path.join(PKG_DIR, '..', 'singularity_avoidance_controller', 'include',
                                          'singularity_avoidance_controller', 'avoidance.hpp'))
pytestmark = [needs_urdf, pytest.mark.skipif(not os.path.isfile(PAGE), reason='docs/two-solutions.html 이 없음')]
NODE = shutil.which('node')


def page():
    with open(PAGE, encoding='utf-8') as f:
        return f.read()


def kinematics_js():
    return re.search(r'<script id="kinematics">(.*?)</script>', page(), re.S).group(1)


def constant(name):
    return float(re.search(rf'\b{name} = ([\d.]+)', kinematics_js()).group(1))


def run_js(expression):
    """페이지의 계산 스크립트 뒤에 식 하나를 붙여 node 로 실행"""
    if NODE is None:
        pytest.skip('node 가 없음')
    code = kinematics_js() + f'\nconsole.log(JSON.stringify({expression}));'
    out = subprocess.run([NODE, '-'], input=code, capture_output=True, text=True, encoding='utf-8', timeout=60)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout)


def urdf_joint(name):
    return ET.parse(URDF).getroot().find(f"joint[@name='{name}']")


def origin(name):
    return [float(v) for v in urdf_joint(name).find('origin').get('xyz').split()]


def test_constants_match_urdf_and_limits():
    assert constant('SHOULDER_Z') == origin('joint_1')[2]
    assert constant('A') == abs(origin('joint_3')[0])
    assert constant('B') == abs(origin('joint_4')[1])
    limit = urdf_joint('joint_3').find('limit')
    assert constant('J3_MAX') == float(limit.get('upper')) == -float(limit.get('lower'))
    assert constant('J3_SPEED') == float(limit.get('velocity'))

    assert constant('STOP') == sg.ELBOW_LIMIT
    with open(AVOIDANCE, encoding='utf-8') as f:
        hpp = f.read()
    stop = [float(v) for v in re.search(r'kDefaultStop = \{([^}]*)\}', hpp).group(1).split(',')]
    factor = float(re.search(r'influence_factor = ([\d.]+)', hpp).group(1))
    assert constant('STOP') == stop[1]   # wrist, elbow, shoulder 순서
    assert constant('INFLUENCE') == pytest.approx(stop[1] * factor)


@pytest.mark.parametrize('x, z', [(0.46, 0.24), (0.3, 0.5), (-0.35, 0.2), (0.6, -0.08), (0.75, 0.2), (0.1, 0.2)])
def test_two_answers_match_urdf(robot, x, z):
    v = 0.25
    got = run_js(f'answers({x}, {z}).map((p) => ({{...p, speed: elbowSpeed(Math.abs(p.q3), {v}), index: elbowIndex(p.q3)}}))')
    assert got[0]['q3'] > 0 > got[1]['q3']
    out = np.array([x, 0, z]) / math.hypot(x, z)   # 어깨에서 손목 쪽
    for p in got:
        q = [0, p['q2'], p['q3'], 0, 1.0, 0]
        wrist = robot.fkine(q, end=sg.WRIST_LINK)[:3, 3]
        assert wrist[[0, 2]] == pytest.approx([x, z + constant('SHOULDER_Z')], abs=1e-3)   # URDF 의 1.571 근사만큼만 다름

        J = robot.jacob0(q, end=sg.WRIST_LINK)[:3, 1:3]
        dq = np.linalg.lstsq(J, v * out, rcond=None)[0]
        assert abs(dq[1]) == pytest.approx(p['speed'], rel=5e-3)
        index = sg.singularity_indices(robot.jacob0(q), robot.jacob0(q, end=sg.WRIST_LINK))['elbow']
        assert index == pytest.approx(p['index'], abs=1e-3)


def test_boundaries(robot):
    got = run_js('{stop: bendAtIndex(STOP), limit: bendAtLimit(0.25), full: answers(0, REACH_MAX), speed: J3_SPEED}')
    q = [0, 0.4, got['stop'], 0, 1.0, 0]
    index = sg.singularity_indices(robot.jacob0(q), robot.jacob0(q, end=sg.WRIST_LINK))['elbow']
    assert index == pytest.approx(sg.ELBOW_LIMIT, abs=1e-3)
    assert run_js(f"elbowSpeed({got['limit']}, 0.25)") == pytest.approx(got['speed'])
    assert [p['q3'] for p in got['full']] == pytest.approx([0, 0], abs=1e-6)   # 다 뻗으면 두 답이 같다


def test_eight_poses_reach_the_same_hand_pose(robot):
    body = re.search(r'<table class="poses" id="poses">.*?<tbody>(.*?)</tbody>', page(), re.S).group(1)
    rows = [re.findall(r'<td>(.*?)</td>', row) for row in re.findall(r'<tr>(.*?)</tr>', body)]
    q = np.radians([[float(v.replace('−', '-')) for v in row[1:]] for row in rows])
    assert q.shape == (8, 6)
    wrapped = np.round((np.degrees(q) + 180) % 360, 1)
    assert len({tuple(row) for row in wrapped}) == 8

    lower, upper = np.array([[float(urdf_joint(f'joint_{i}').find('limit').get(k)) for i in range(1, 7)]
                             for k in ('lower', 'upper')])
    assert ((q >= lower) & (q <= upper)).all()

    first = robot.fkine(q[0])
    for row, pose in zip(rows, q):
        T = robot.fkine(pose)
        assert T[:3, 3] == pytest.approx(first[:3, 3], abs=3e-3), row[0]            # 0.1° 반올림만큼만 다름
        assert np.trace(T[:3, :3].T @ first[:3, :3]) == pytest.approx(3, abs=1e-4), row[0]
