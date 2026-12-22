#!/usr/bin/env bash
# CI: 특이점 회피 컨트롤러를 ros2_control 모의 하드웨어(mock_components/GenericSystem)로 띄워 실제로 동작하는지 확인
#   - controller_manager 가 컨트롤러를 불러와 켜는지 (~/state 가 나오는지)
#   - 아래로 5 cm/s 명령 → 관절이 움직이고, 손목 지표가 경계(0.10) 아래로 내려가지 않고 q5 가 0 을 넘지 않는지
#   - 명령을 끊으면 command_timeout 뒤에 멈추는지
#
#   .github/scripts/controller_smoke_test.sh <colcon 워크스페이스 (install/ 이 있는 곳)>
set -eo pipefail
WS="$1"
LOG=/tmp/sac_launch.log

# shellcheck source=/dev/null
source "/opt/ros/$ROS_DISTRO/setup.bash"
# shellcheck source=/dev/null
source "$WS/install/setup.bash"
set -u

echo "== 1. launch (모의 하드웨어 + controller_manager + 회피 컨트롤러, 화면 없이)"
setsid ros2 launch singularity_avoidance_controller mock_demo.launch.py rviz:=false >"$LOG" 2>&1 &
LAUNCH=$!
# 비대화형 bash 의 백그라운드 프로세스는 SIGINT 를 무시하므로 INT 로는 launch 가 끝나지 않는다 (CI 가 6시간 멈췄던 원인).
# setsid 로 따로 띄운 프로세스 그룹 전체에 TERM 을 보내고, 20초 안에 안 끝나면 KILL 한다
stop_group() {
  local pid="$1"
  kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  for _ in $(seq 20); do
    kill -0 "$pid" 2>/dev/null || break
    sleep 1
  done
  kill -KILL -- "-$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}
cleanup() {
  stop_group "$LAUNCH"
  echo "---- launch 로그 (끝부분) ----"
  tail -n 60 "$LOG" || true
}
trap cleanup EXIT

echo "== 2. 켜지기를 기다리고, 명령을 보내 확인"
timeout 180 python3 - <<'PY'
import time
import rclpy
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

C = '/singularity_avoidance_controller'
rclpy.init()
node = rclpy.create_node('controller_smoke_test')
states, joints = [], {}
node.create_subscription(Float64MultiArray, C + '/state', lambda m: states.append(list(m.data)), 100)
node.create_subscription(JointState, '/joint_states', lambda m: joints.update(zip(m.name, m.position)), 100)
pub = node.create_publisher(TwistStamped, C + '/reference', 10)


def spin_for(seconds, send=None):
    end = time.time() + seconds
    while time.time() < end:
        if send is not None:
            msg = TwistStamped()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.twist.linear.z = send
            pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.01)


deadline = time.time() + 120
while (not states or 'joint_5' not in joints) and time.time() < deadline:
    rclpy.spin_once(node, timeout_sec=0.5)
assert states, '컨트롤러 상태(~/state)를 120초 안에 받지 못함 — 켜지지 않았음'
assert 'joint_5' in joints, '/joint_states 를 받지 못함'
spin_for(0.5)
q0 = dict(joints)
print('시작 자세', {k: round(v, 3) for k, v in sorted(q0.items())})
print('시작 지표', [round(x, 4) for x in states[-1][0:3]])

states.clear()
spin_for(6.0, send=-0.05)   # 아래로 5 cm/s, 6초 (막지 않으면 손목 특이점을 지나감)
q1 = dict(joints)
wrist_min = min(s[0] for s in states)
speed_max = max(max(abs(x) for x in s[11:17]) for s in states)
print('6초 뒤 자세', {k: round(v, 3) for k, v in sorted(q1.items())})
print(f'최소 손목 지표 {wrist_min:.4f}, 최대 관절 속도 {speed_max:.3f} rad/s, 상태 {len(states)}개')
moved = sum(abs(q1[j] - q0[j]) for j in q0)
assert moved > 0.02, f'관절이 거의 움직이지 않음 ({moved:.4f} rad)'
assert wrist_min >= 0.098, f'손목 지표가 경계 아래로 내려감 ({wrist_min:.4f})'
assert q1['joint_5'] > 0.0, f"q5 가 0 을 넘어감 ({q1['joint_5']:.4f})"

spin_for(0.6)   # 명령을 끊음 → command_timeout(0.2 s) 뒤 멈춤
qa = dict(joints)
spin_for(0.5)
qb = dict(joints)
drift = max(abs(qb[j] - qa[j]) for j in qa)
assert drift < 1e-4, f'명령을 끊었는데 계속 움직임 ({drift:.6f} rad)'
print('명령을 끊으면 멈춤: 확인')
node.destroy_node()
rclpy.shutdown()
PY
echo "== 모의 하드웨어 확인 끝"
