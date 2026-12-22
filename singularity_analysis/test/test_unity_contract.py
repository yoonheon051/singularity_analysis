"""
Unity 뷰어(unity/)와 분석 노드 사이의 약속 확인

Unity 뷰어는 /singularity/status JSON 을 C# 클래스(unity/Assets/SingularityViewer/Core/SingularityStatus.cs)로 읽는다.
C# 쪽 시험은 unity/CoreTests/fixtures/*.json 으로 돈다. 여기서는 build_status() 가 실제로 만드는 JSON 이
그 예시 파일과 같은 모양(열쇠·배열 길이)인지 본다 → 파이썬에서 필드 이름을 바꾸면 이 시험이 먼저 깨진다.
"""
import json
import os

import numpy as np
import pytest

from conftest import NORMAL, WRIST_NEAR
from singularity_analysis import singularity as sg
from singularity_analysis import status as st

FIXTURE_DIR = os.path.normpath(os.path.join(os.path.dirname(__file__), '..', '..', 'unity', 'CoreTests', 'fixtures'))
# status_sample.json: 손으로 고른 값(C# 시험이 값까지 확인), status_wrist_near_real.json: build_status() 가 실제로 만든 값
FIXTURES = ['status_sample.json', 'status_wrist_near_real.json']


def shape(v):
    """비교용 모양: dict 는 열쇠별 모양, list 는 원소별 모양, 값(숫자·글자·null)은 구분하지 않음"""
    if isinstance(v, dict):
        return {k: shape(x) for k, x in v.items()}
    if isinstance(v, list):
        return [shape(x) for x in v]
    return 'value'


def same_shape(a, b, path='status'):
    """a(실제) 와 b(예시) 의 모양이 같은지. 한쪽이 null(=값)이면 그 아래는 비교하지 않음 (예: escape 가 없을 때)"""
    if a == 'value' or b == 'value':
        return
    assert type(a) is type(b), f'{path}: 형태가 다름 ({type(a).__name__} / {type(b).__name__})'
    if isinstance(a, dict):
        assert set(a) == set(b), f'{path}: 열쇠가 다름 (실제만: {set(a) - set(b)}, 예시만: {set(b) - set(a)})'
        for k in a:
            same_shape(a[k], b[k], f'{path}.{k}')
    else:
        assert len(a) == len(b), f'{path}: 길이가 다름 ({len(a)} / {len(b)})'
        for i, (x, y) in enumerate(zip(a, b)):
            same_shape(x, y, f'{path}[{i}]')


def real_status(robot, q, qdot):
    q = np.asarray(q, dtype=float)
    a = sg.analyze(robot, q)
    grad = st.index_gradient(robot, q, base=a['indices'])
    status = st.build_status(a, q, qdot=qdot, grad=grad, stamp=1.0,
                             geometry=st.arm_geometry(robot, q, J=a['J']))
    return json.loads(json.dumps(status, allow_nan=False))   # 노드와 같이 JSON 을 한 번 거침


@pytest.mark.parametrize('name', FIXTURES)
@pytest.mark.parametrize('q', [NORMAL, WRIST_NEAR], ids=['normal', 'wrist_near'])
def test_status_json_matches_unity_fixture(robot, q, name):
    with open(os.path.join(FIXTURE_DIR, name), encoding='utf-8') as f:
        fixture = json.load(f)
    status = real_status(robot, q, qdot=np.full(6, -0.02))
    same_shape(shape(status), shape(fixture))


def test_fields_unity_needs_are_filled(robot):
    s = real_status(robot, WRIST_NEAR, qdot=np.full(6, -0.02))
    assert s['level'] in ('safe', 'caution', 'danger')
    assert set(s['kinds']) == {'wrist', 'elbow', 'shoulder'}
    assert len(s['joint_risk']) == 6 and len(s['joint_eta']) == 6
    g = s['geometry']
    assert len(g['base']) == 3
    assert len(g['joints']) == 6 and all(len(p) == 3 for p in g['joints'])
    assert len(g['axes']) == 6 and all(abs(np.linalg.norm(a) - 1) < 1e-6 for a in g['axes'])
