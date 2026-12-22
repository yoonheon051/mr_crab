#!/usr/bin/env python3
"""손 따라 움직이기 (참참참): 고정된 카메라로 손의 위치를 보고, 손이 좌우/상하로 움직이는 대로 로봇팔이 좌우/상하로 움직인다.

hand_follow.py(카메라가 팔에 달려 손을 화면 중앙에 맞추는 방식)와 달리 카메라는 고정이고, 손의 화면 위치를 팔 자세에 직접 대응시킨다.
카메라 지연이 제어 루프 안에 들어가지 않아 진동 위험이 작다.

- 손이 화면 가운데(--neutral-x/y) 에 있으면 팔은 기준 자세(--pose-file, 기본 teleop_pose.json: 위아래 ±13cm 범위가 대칭이 되도록 고른 자세).
- 손이 화면 좌우로 움직이면 joint1(좌우 회전), 위아래로 움직이면 끝점 높이가 바뀐다. 높이는 평면 역기구학으로 joint2·3을 풀고
  joint4가 기울기(그리퍼 방향)를 그대로 유지한다. 손 위치는 필터링하고, 팔 속도/관절 한계/최소 높이를 제한한다.
- --depth: 깊이 카메라(RealSense)로 손까지의 거리를 재서, 손이 멀어지거나 가까워지면 끝점도 앞뒤로 움직인다. 처음 잰 거리가 기준이다.
  높이를 먼저 정하고, 그 높이에서 갈 수 있는 만큼만 앞뒤로 간다. 거리를 못 잰 프레임에는 마지막 거리를 그대로 쓴다.
- 제스처는 hand_follow와 같다: 주먹=그리퍼 닫기, 폄=열기, 중지·약지 접고 새끼 폄=그 자리 정지(풀면 다시 따라감), 검지만 폄=기준 자세로 이동.
- --cpp: 팔 제어(필터·매핑·역기구학·전송)를 C++ 노드 hand_teleop_controller(cpp/mr_crab_control)에 맡긴다. C++ 노드는 팔이
  완전히 펴지는 팔꿈치 특이점 앞의 높이까지만 쓴다. ./hand_teleop_cpp.sh 로 실행.
사용: ./hand_teleop.sh [--dry-run] [--depth] [--topic /camera/camera/color/image_raw] [--pan-sign 1] [--z-sign -1] ...
"""
import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np

from hand_depth import DepthBuffer, hand_distance, to_array
from hand_follow import (ARM, HERE, HOME_SPEED, JLIM, HandFollow, Image, OneEuro, fk, qos_profile_sensor_data, run,
                         stamp_sec)

NEUTRAL_FRAMES = 15   # --depth: 처음 이만큼 잰 거리의 중앙값을 기준 거리로 삼는다


def solve_ik(p_target, q2, q3, iters=40):
    """joint4 위치(p4)를 p_target(x, z)에 놓는 (q2, q3). 감쇠 최소제곱 반복. 반환: (q2, q3, 수렴 여부)."""
    e, lam = 1e-6, 0.01
    for _ in range(iters):
        p = np.array(fk(q2, q3, 0.0)[0])
        err = np.asarray(p_target) - p
        if np.linalg.norm(err) < 1e-4:
            return q2, q3, True
        c2 = (np.array(fk(q2 + e, q3, 0.0)[0]) - p) / e
        c3 = (np.array(fk(q2, q3 + e, 0.0)[0]) - p) / e
        J = np.array([[c2[0], c3[0]], [c2[1], c3[1]]])
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(2), err)
        q2, q3 = q2 + float(dq[0]), q3 + float(dq[1])
    return q2, q3, bool(np.linalg.norm(np.asarray(p_target) - np.array(fk(q2, q3, 0.0)[0])) < 1e-3)


class HandTeleop(HandFollow):
    CPP_NS = "hand_teleop"
    LOG_EXTRA = ",dist,reach"

    def __init__(self, a):
        super().__init__(a)
        # 앞뒤 이동 (--depth)
        self.fd = OneEuro(a.smooth, a.smooth_beta)                    # 손까지의 거리(m) 필터
        self.dist_f = None                                            # 필터된 거리. 못 잰 프레임에는 마지막 값
        self.neutral_dist = a.neutral_dist if a.neutral_dist > 0 else None   # 이 거리면 기준 자세
        self._dist_buf = []
        self.reach = 0.0                                              # 지금 쓰는 앞(+)/뒤(-) 이동량 (m)
        self._depth_warn = 0.0
        if a.depth:
            self.depths = DepthBuffer()
            self.create_subscription(Image, a.depth_topic, self.on_depth, qos_profile_sensor_data)
        if self.home is None:
            sys.exit(f"기준 자세 파일을 읽을 수 없습니다: {a.pose_file}")
        h = self.home
        self.q0 = {j: float(h[j]) for j in ARM}                       # 손이 가운데일 때의 팔 자세
        self.phi0 = self.q0["joint2"] + self.q0["joint3"] + self.q0["joint4"]   # 유지할 그리퍼 피치
        self.p4_0 = np.array(fk(self.q0["joint2"], self.q0["joint3"], self.q0["joint4"])[0])

    @staticmethod
    def _dz(v, dead):                      # 데드존 밖 초과분만 사용하고 ±1로 제한
        v = 0.0 if abs(v) < dead else v - math.copysign(dead, v)
        return max(-1.0, min(1.0, v / (1.0 - dead)))

    def on_depth(self, m):
        try:   # 예외가 spin 스레드를 죽이지 않게 (on_image 와 같음)
            self.depths.add(stamp_sec(m), *to_array(m.height, m.width, m.step, m.encoding, m.data, bool(m.is_bigendian)))
        except Exception as e:
            self.get_logger().warn(f"깊이 영상 처리 실패: {e}", throttle_duration_sec=5.0)

    def measure_distance(self, lms):
        if not self.a.depth:
            return None
        frame = self.depths.nearest(self.stamp)
        if frame is None:
            if time.monotonic() - self._depth_warn > 5.0:
                self._depth_warn = time.monotonic()
                print(f"[hand] 컬러와 같은 때 찍힌 깊이 영상이 없습니다: {self.a.depth_topic} "
                      "(카메라를 align_depth.enable:=true 로 켰나요?)", file=sys.stderr, flush=True)
            return None
        return hand_distance(*frame, [(p.x, p.y) for p in lms])

    def want_reach(self):
        """손까지의 거리 → 가고 싶은 앞(+)/뒤(-) 이동량 (m). 기준 거리가 아직 없으면 먼저 정한다."""
        a = self.a
        if self.neutral_dist is None:
            if self.dist is not None:
                self._dist_buf.append(self.dist)
            if len(self._dist_buf) < NEUTRAL_FRAMES:
                return 0.0
            self.neutral_dist = sorted(self._dist_buf)[NEUTRAL_FRAMES // 2]
            print(f"[hand] 기준 거리 {self.neutral_dist:.2f} m 로 고정. 손이 이보다 멀어지거나 가까워지면 앞뒤로 움직입니다.", flush=True)
        if self.dist_f is None:
            return 0.0
        return a.x_sign * self._dz((self.dist_f - self.neutral_dist) / a.dist_range, a.deadzone) * a.x_range

    def reach_note(self, limited):
        if self.neutral_dist is None:
            note = " x calibrating"
        else:
            note = f" x {self.reach * 100:+.1f}cm{' (한계)' if limited else ''}"
        if self.dist_f is not None:
            note += f" dist {self.dist_f:.2f}m"
        return note + (" (no depth)" if self.dist is None else "")

    def map_step(self, center, dt):
        """손 위치(정규화 화면 좌표, --depth 면 거리도) → 팔 관절 목표를 vmax로 따라가게 갱신."""
        a = self.a
        ex = self._dz((center[0] - a.neutral_x) / 0.5, a.deadzone)        # +: 손이 화면 오른쪽
        ey = self._dz((a.neutral_y - center[1]) / 0.5, a.deadzone)        # +: 손이 위쪽
        t = self.target
        # 좌우: joint1 (절대 대응)
        j1 = self.q0["joint1"] + a.pan_sign * ex * a.yaw_range
        j1 = min(max(j1, self.q0["joint1"] - a.pan_range), self.q0["joint1"] + a.pan_range)
        # 상하: 끝점(joint4 위치) 높이 + 피치 유지. 한계/최소 높이를 넘으면 그 범위 안에서 가장 큰 값을 쓴다
        dz = a.z_sign * ey * a.z_range
        # 역기구학 반복의 시작점. --depth 는 늘 기준 자세에서: 많이 뻗은 자세에서 시작하면 다른 해로 빠져 목표가 튈 수 있다
        seed = self.q0 if a.depth else t

        def solve(dx, d):   # 앞으로 dx, 위로 d만큼 옮겼을 때의 관절 해. 한계/최소 높이를 넘거나 못 풀면 None
            q2, q3, ok = solve_ik(self.p4_0 + np.array([dx, d]), seed["joint2"], seed["joint3"])
            cand = {"joint2": q2, "joint3": q3, "joint4": self.phi0 - q2 - q3}
            p4, tip = fk(cand["joint2"], cand["joint3"], cand["joint4"])
            if not ok or any(not (JLIM[j][0] <= v <= JLIM[j][1]) for j, v in cand.items()) or min(p4[1], tip[1]) < a.min_height:
                return None
            return cand

        def largest(f, want):   # f(want). 범위를 넘으면 가능한 가장 큰 값까지 이분 탐색 (한계에서 값이 계단식으로 튀지 않게)
            sol = f(want)
            if sol is not None:
                return sol, want
            lo, hi, sol = 0.0, 1.0, f(0.0)
            for _ in range(8):
                mid = (lo + hi) / 2
                c = f(want * mid)
                if c is not None:
                    lo, sol = mid, c
                else:
                    hi = mid
            return sol, want * lo
        sol, used = largest(lambda d: solve(0.0, d), dz)
        # 앞뒤 (--depth): 위에서 정한 높이는 그대로 두고, 그 높이에서 갈 수 있는 만큼만
        reach_limited = False
        if a.depth:
            dx = self.want_reach()
            self.reach = 0.0
            if dx != 0.0 and sol is not None:
                sol, self.reach = largest(lambda d: solve(d, used), dx)
            reach_limited = abs(self.reach - dx) >= 1e-6
        if sol is None:
            sol = {j: t[j] for j in ("joint2", "joint3", "joint4")}   # 풀 수 없으면 그대로
        sol["joint1"] = j1
        vmax, lead = a.max_speed, a.max_speed * 0.6
        # 속도 제한: 모든 관절을 같은 비율로 줄여서 동시에 도착하게 한다 (관절별로 따로 제한하면 j2+j3+j4(피치)가 이동 중 틀어짐)
        steps = {j: sol[j] - t[j] for j in ARM}
        big = max(abs(v) for v in steps.values())
        k = 1.0 if big <= vmax * dt else vmax * dt / big
        for j in ARM:   # + 안티 와인드업(실제 자세에서 너무 앞서가지 않게)
            t[j] = min(max(t[j] + k * steps[j], self.cur[j] - lead), self.cur[j] + lead)
        limited = "" if abs(used - dz) < 1e-6 else " (한계)"
        self.depth_note = f"yaw {math.degrees(j1 - self.q0['joint1']):+.0f}° z {used * 100:+.1f}cm{limited}"
        if a.depth:
            self.depth_note += self.reach_note(reach_limited)

    def obs_extra(self):
        extra = [self.q0[j] for j in ARM]   # C++ 노드가 쓰는 기준 자세 (검지 제스처의 목표와 같은 --pose-file)
        if self.a.depth:
            extra.append(self.dist or 0.0)  # 손까지의 거리 (m). 못 쟀으면 0
        return extra

    def control(self, raw_center, raw_size, now, dt, absent, hold=False):
        if self.cpp:
            return self.send_observation(raw_center, raw_size, now, dt, absent, hold)
        if absent:
            for f in (self.fx, self.fy, self.fd):   # 손 크기 필터(fs)는 여기서 쓰지 않음
                f.reset()
        if self.a.smooth > 0:
            center = (self.fx(raw_center[0], now), self.fy(raw_center[1], now))
        else:
            center = raw_center
        if self.dist is not None:
            self.dist_f = self.fd(self.dist, now) if self.a.smooth > 0 else self.dist
        size = raw_size
        if self.homing:   # 기준 자세로 이동 중에는 목표/명령을 건드리지 않는다
            return center, size, True
        if self.target is None or absent:   # 처음/다시 보일 때 현재 자세에서 시작해 매핑된 자세로 부드럽게 이동
            if not all(j in self.cur for j in ARM):
                return center, size, False
            self.target = {j: self.cur[j] for j in ARM}
        if not hold:
            self.map_step(center, dt)
        published = self.maybe_publish(now)
        if self.log:
            self.log.write(",".join(f"{v:.5f}" for v in (now, *raw_center, raw_size, *center, size, 0.0, 0.0, 0.0,
                           *[self.target[j] for j in ARM], *[self.cur[j] for j in ARM])) + f",{int(published)},{self.dist or 0.0:.5f},{self.reach:.5f}\n")
        return center, size, True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--topic", default="/camera/camera/color/image_raw", help="컬러 영상 토픽 (RealSense 기본값). C270이면 /camera1/image_raw")
    ap.add_argument("--model", type=Path, default=HERE / "models" / "hand_landmarker.task")
    ap.add_argument("--dry-run", action="store_true", help="로봇에는 명령을 보내지 않고 인식/계산 결과만 보여 준다")
    ap.add_argument("--no-gripper", action="store_true")
    ap.add_argument("--pose-file", type=Path, default=HERE / "teleop_pose.json", help="손이 가운데일 때의 팔 자세(위아래 범위가 대칭인 자세). 검지 제스처의 목표 자세이기도 함")
    ap.add_argument("--neutral-x", type=float, default=0.5, help="이 화면 위치(0~1)에 손이 있을 때 기준 자세")
    ap.add_argument("--neutral-y", type=float, default=0.5)
    ap.add_argument("--deadzone", type=float, default=0.05, help="가운데 허용 오차 (±1 범위 대비 비율)")
    ap.add_argument("--yaw-range", type=float, default=0.8, help="손이 화면 끝에 있을 때의 좌우 회전각 (rad)")
    ap.add_argument("--pan-range", type=float, default=1.2, help="기준 자세에서 좌우로 갈 수 있는 최대각 (rad)")
    ap.add_argument("--pan-sign", type=float, default=-1.0, help="손이 화면 오른쪽일 때 joint1 방향. 반대면 1 (카메라가 로봇과 같은 방향을 볼 때 -1)")
    ap.add_argument("--z-range", type=float, default=0.08, help="손이 화면 위/아래 끝일 때 끝점 높이 변화 (m)")
    ap.add_argument("--z-sign", type=float, default=1.0, help="손을 올렸을 때 팔이 올라가면 1. 반대면 -1")
    ap.add_argument("--depth", action="store_true", help="깊이 카메라로 손까지의 거리를 재서 앞뒤로도 움직인다 (RealSense 를 align_depth.enable:=true 로 켜야 함)")
    ap.add_argument("--depth-topic", default="/camera/camera/aligned_depth_to_color/image_raw", help="컬러에 맞춘(aligned) 깊이 영상 토픽")
    ap.add_argument("--neutral-dist", type=float, default=0.0, help="손이 이 거리(m)에 있을 때 앞뒤 기준 위치. 0이면 시작할 때 잰 거리")
    ap.add_argument("--dist-range", type=float, default=0.15, help="기준 거리에서 손이 이만큼(m) 멀어지거나 가까워지면 --x-range 만큼 움직인다")
    ap.add_argument("--x-range", type=float, default=0.06, help="끝점이 앞뒤로 움직이는 최대 거리 (m)")
    ap.add_argument("--x-sign", type=float, default=1.0, help="손이 카메라에서 멀어질 때 팔이 앞으로 가면 1 (카메라가 로봇과 같은 방향을 볼 때). 반대면 -1")
    ap.add_argument("--min-height", type=float, default=0.05, help="joint4/끝점 최소 높이 (m, 베이스 기준)")
    ap.add_argument("--max-speed", type=float, default=0.5, help="관절 최대 속도 (rad/s)")
    ap.add_argument("--smooth", type=float, default=1.5, help="손 위치 필터 최소 차단주파수(Hz). 클수록 빠르게 반응, 작을수록 부드러움")
    ap.add_argument("--smooth-beta", type=float, default=8.0, help="빠르게 움직일 때 필터를 풀어 주는 정도")
    ap.add_argument("--pub-rate", type=float, default=30.0)
    ap.add_argument("--pub-eps", type=float, default=0.001)
    ap.add_argument("--horizon", type=float, default=0.05)
    ap.add_argument("--home-confirm", type=int, default=10, help="검지 제스처 인정 연속 프레임 수")
    ap.add_argument("--home-speed", type=float, default=HOME_SPEED)
    ap.add_argument("--confirm", type=int, default=4, help="주먹/펴기/정지 인정 연속 프레임 수")
    ap.add_argument("--log", default=None)
    ap.add_argument("--cpp", action="store_true",
                    help="팔 제어를 C++ 노드 hand_teleop_controller 에 맡긴다 (팔꿈치 특이점 한계 포함). 보통 ./hand_teleop_cpp.sh 로 실행. "
                         "이때 제어 옵션(--yaw-range, --z-range, --pan-sign, --max-speed, --log …)은 여기서 쓰지 않고 노드 매개변수로 준다")
    a = ap.parse_args()
    if a.dist_range <= 0:
        ap.error("--dist-range 는 0보다 커야 합니다")
    a.no_depth, a.ref_size = True, None   # HandFollow가 요구하는 값 (여기서는 크기 추적을 쓰지 않음)
    if a.cpp:
        control_opts = ("neutral_x", "neutral_y", "deadzone", "yaw_range", "pan_range", "pan_sign", "z_range", "z_sign",
                        "neutral_dist", "dist_range", "x_range", "x_sign", "min_height", "max_speed", "smooth", "smooth_beta", "pub_rate", "pub_eps", "horizon", "log")
        changed = [o for o in control_opts if getattr(a, o) != ap.get_default(o)]
        if changed:
            print(f"[hand] --cpp 에서는 {', '.join('--' + o.replace('_', '-') for o in changed)} 를 쓰지 않습니다. "
                  f"C++ 노드 매개변수로 주세요 (예: OMX_CTRL_ARGS='-p z_range:=0.1' ./hand_teleop_cpp.sh).", file=sys.stderr, flush=True)
        a.log = None
    run(a, HandTeleop, ("C++ 제어 (hand_teleop_controller)" if a.cpp else
                        f"카메라 고정 텔레오퍼레이션 yaw*{a.pan_sign:+.0f} z*{a.z_sign:+.0f}{f' x*{a.x_sign:+.0f}' if a.depth else ''} (손이 {a.neutral_x:.1f},{a.neutral_y:.1f}이면 기준 자세)"))


if __name__ == "__main__":
    main()
