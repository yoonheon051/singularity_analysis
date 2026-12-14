#!/usr/bin/env python3
"""특이점 회피 컨트롤러에 말단 속도(Twist) 명령을 일정 시간 보내고, 컨트롤러 상태(~/state)를 요약해서 보여 줌

    ros2 run singularity_avoidance_controller twist_demo.py                    # 아래로 5 cm/s, 5초 (손목 특이점 쪽)
    ros2 run singularity_avoidance_controller twist_demo.py --vz 0 --vx 0.05   # 앞으로
    ros2 run singularity_avoidance_controller twist_demo.py --duration 3 --wz 0.2

선속도 m/s, 각속도 rad/s, 루트 링크(base_link) 좌표계, 기준점은 link_6 원점.
끝나면 0 을 보내 멈춤 (컨트롤러도 command_timeout 뒤에 스스로 멈춤).
"""
import argparse
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64MultiArray

KINDS = ('wrist', 'elbow', 'shoulder')
FLAGS = ('DLS', '손목감속', '팔꿈치감속', '어깨감속', '위치한계', '속도축소', '가속제한')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name, default in (('vx', 0.0), ('vy', 0.0), ('vz', -0.05), ('wx', 0.0), ('wy', 0.0), ('wz', 0.0)):
        ap.add_argument(f'--{name}', type=float, default=default)
    ap.add_argument('--duration', type=float, default=5.0, help='보내는 시간 (s)')
    ap.add_argument('--rate', type=float, default=100.0, help='보내는 주기 (Hz)')
    ap.add_argument('--controller', default='singularity_avoidance_controller')
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('twist_demo')
    pub = node.create_publisher(TwistStamped, f'/{args.controller}/reference', 10)
    last = {}
    node.create_subscription(Float64MultiArray, f'/{args.controller}/state',
                             lambda m: last.update(state=list(m.data)), 10)

    def send(v):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        t = msg.twist
        t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z = v
        pub.publish(msg)

    v = (args.vx, args.vy, args.vz, args.wx, args.wy, args.wz)
    print(f'명령 {v} 를 {args.duration:.1f}초 보냄')
    start = time.monotonic()
    next_print = start
    min_index = [float('inf')] * 3
    while rclpy.ok() and time.monotonic() - start < args.duration:
        send(v)
        rclpy.spin_once(node, timeout_sec=1.0 / args.rate)
        s = last.get('state')
        if s:
            min_index = [min(a, b) for a, b in zip(min_index, s[0:3])]
            if time.monotonic() >= next_print:
                flags = int(s[9])
                on = [f for i, f in enumerate(FLAGS) if flags & (1 << i)]
                print(f'  t={time.monotonic() - start:4.1f}s  지표 ' +
                      ' '.join(f'{k} {x:.3f}' for k, x in zip(KINDS, s[0:3])) +
                      f'  σmin {s[6]:.3f}  최대|q̇| {max(abs(x) for x in s[11:17]):.3f}  {",".join(on) or "-"}')
                next_print += 0.5
    for _ in range(5):
        send((0.0,) * 6)
        time.sleep(0.02)
    if min_index[0] != float('inf'):
        print('최소 지표: ' + ', '.join(f'{k} {x:.3f}' for k, x in zip(KINDS, min_index)))
    else:
        print(f'/{args.controller}/state 를 받지 못함 — 컨트롤러가 켜져 있는지: ros2 control list_controllers')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
