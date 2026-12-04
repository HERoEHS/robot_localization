#!/usr/bin/env python3
"""IMU 자이로 z 바이어스 추적기 — EKF imu0 앞에 끼우는 선택 노드 (기본 꺼짐).

켜는 곳: params/<세대>/wio_ekf.yaml 의 imu_bias_tracker.enabled (wio_ekf.launch.py 가 읽는다).
입력: IMU(in_imu) + 바퀴 오도메트리(wheel_odom, twist 만 쓴다). 출력: 같은 IMU, angular_velocity.z 만 고친다.

  정지(ZUPT) : 바퀴 |v| < still_v, |wz| < still_wz 가 still_s 이어지면 그 구간 자이로 평균을 바이어스로
               바꿔 넣는다. 정지 중 출력 요레이트는 0.
  직진       : 바퀴 |wz| < straight_wz 가 straight_s 이어지면
               bias += alpha * (mean(자이로 - 바퀴 wz) - bias).
  안전       : 바퀴가 wheel_timeout 넘게 끊기면 정지·직진 판정을 하지 않는다(자이로 - bias 만).
               바퀴가 멈췄다고 하면 자이로가 얼마든 정지로 본다 — 켤 때 움직여 드라이버 영점이 틀어진
               경우(TF 가 제자리에서 도는 버그)도 첫 정지에서 다시 잡는다. 바퀴를 세운 채 들어 돌리면
               그 회전은 지워지지만 다음 정지에서 바로잡힌다.

근거: 2026-12-03 Isaac M1 공장 시뮬 A/B 만 — 오도메트리 요 드리프트 2~24배 감소, 지도 노드 오차
0.28~0.44 m -> 0.15~0.22 m. 실기 미검증이라 기본 꺼짐.
자체 점검: python3 imu_bias_tracker.py --self-check
"""
import sys
from collections import deque


class BiasTracker:
    def __init__(self, zupt=True, straight=True, still_v=0.002, still_wz=0.002, still_s=1.0,
                 straight_wz=0.03, straight_s=2.0, alpha=0.05,
                 wheel_timeout=0.5, bias0=0.0):
        self.zupt, self.straight = zupt, straight
        self.still_v, self.still_wz, self.still_s = still_v, still_wz, still_s
        self.straight_wz, self.straight_s, self.alpha = straight_wz, straight_s, alpha
        self.wheel_timeout = wheel_timeout
        self.bias = bias0
        self.wheel_t = None
        self.v = self.wz = 0.0
        self.win = deque()          # (gyro, wheel_wz) of the current straight window (<= straight_s)
        self.ssum, self.sn = 0.0, 0  # running gyro sum / count of the current standstill
        self.state = None           # 'still' | 'straight' | None
        self.t0 = None

    def wheel(self, t, v, wz):
        self.wheel_t, self.v, self.wz = t, v, wz

    def _classify(self, t, g):
        if self.wheel_t is None or t - self.wheel_t > self.wheel_timeout:
            return None
        if abs(self.v) < self.still_v and abs(self.wz) < self.still_wz:
            return 'still' if self.zupt else None
        if self.straight and abs(self.wz) < self.straight_wz:
            return 'straight'
        return None

    def gyro(self, t, g):
        """returns corrected yaw rate."""
        st = self._classify(t, g)
        if st != self.state:
            self.state, self.t0 = st, t
            self.win.clear()
            self.ssum, self.sn = 0.0, 0
        if st == 'still':           # running sum: a long standstill stays O(1) per sample
            self.ssum += g
            self.sn += 1
            if t - self.t0 >= self.still_s:
                self.bias = self.ssum / self.sn
        elif st == 'straight':
            self.win.append((g, self.wz))
            if t - self.t0 >= self.straight_s:
                m = sum(x[0] - x[1] for x in self.win) / len(self.win)
                self.bias += self.alpha * (m - self.bias)
                self.win.clear()
                self.t0 = t
        return 0.0 if st == 'still' else g - self.bias


def self_check():
    dt = 0.01
    # constant bias 0.01: still 2 s -> bias learned, output 0; then turn 0.5 rad/s for 2 s -> 1 rad exactly
    bt, yaw = BiasTracker(), 0.0
    for i in range(200):
        bt.wheel(i * dt, 0.0, 0.0)
        yaw += bt.gyro(i * dt, 0.01) * dt
    assert abs(bt.bias - 0.01) < 1e-9 and yaw == 0.0
    for i in range(200, 400):
        bt.wheel(i * dt, 0.0, 0.5)
        yaw += bt.gyro(i * dt, 0.51) * dt
    assert abs(yaw - 1.0) < 1e-6, yaw
    # straight driving pulls bias to gyro - wheel wz
    bt = BiasTracker(zupt=False, alpha=1.0)
    for i in range(300):
        bt.wheel(i * dt, 0.3, 0.0)
        bt.gyro(i * dt, 0.02)
    assert abs(bt.bias - 0.02) < 1e-9
    # driver boot zero off by 0.3 rad/s (moved at power-on): first 1 s standstill relearns it
    bt = BiasTracker()
    for i in range(110):
        bt.wheel(i * dt, 0.0, 0.0)
        out = bt.gyro(i * dt, 0.3)
    assert abs(bt.bias - 0.3) < 1e-9 and out == 0.0
    # wheel odometry stale: no still/straight decision, gyro passes through
    bt = BiasTracker()
    bt.wheel(0.0, 0.0, 0.0)
    assert bt.gyro(1.0, 0.001) == 0.001 and bt.state is None
    print('ok')


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Float64

    stamp = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9

    class ImuBiasTrackerNode(Node):
        def __init__(self):
            super().__init__('imu_bias_tracker')
            p = lambda n, v: self.declare_parameter(n, v).value
            in_imu = p('in_imu', '/imu/data_raw')
            wheel = p('wheel_odom', '/aeirobot/alice_mobile/odom')
            out = p('out_imu', '/imu/data_raw_bias_corrected')
            d = BiasTracker()
            self.bt = BiasTracker(**{k: p(k, getattr(d, k)) for k in (
                'zupt', 'straight', 'still_v', 'still_wz', 'still_s', 'straight_wz', 'straight_s', 'alpha', 'wheel_timeout')})
            self.pub = self.create_publisher(Imu, out, 10)
            bias_pub = self.create_publisher(Float64, '~/bias', 10)
            self.create_timer(1.0, lambda: bias_pub.publish(Float64(data=self.bt.bias)))
            self.create_subscription(Odometry, wheel, self.on_wheel, qos_profile_sensor_data)
            self.create_subscription(Imu, in_imu, self.on_imu, qos_profile_sensor_data)
            self.get_logger().info(f'{in_imu} -> {out} (wheel {wheel})')

        def on_wheel(self, m):
            t = m.twist.twist
            self.bt.wheel(stamp(m.header), (t.linear.x ** 2 + t.linear.y ** 2) ** 0.5, t.angular.z)

        def on_imu(self, m):
            m.angular_velocity.z = self.bt.gyro(stamp(m.header), m.angular_velocity.z)
            self.pub.publish(m)

    rclpy.init()
    try:
        rclpy.spin(ImuBiasTrackerNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    self_check() if '--self-check' in sys.argv else main()
