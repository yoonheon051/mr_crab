#!/usr/bin/env python3
"""C++ 제어(replay_follow)가 원본 hand_follow.py / hand_teleop.py 의 control() 과 같은 결과를 내는지 비교한다.
로봇·ROS·카메라 불필요.

1. 관측 시퀀스를 만든다 (손이 움직이고, 놓치는 구간·정지·자세 이동이 섞임).
2. 원본 hand_follow.py / hand_teleop.py 를 그대로 불러(ROS·OpenCV·MediaPipe 는 가짜 모듈, numpy 는 2x2 대역)
   control() 을 돌린다.
3. 같은 시퀀스를 replay_follow 로 돌린다.
   - 특이점 처리 끔: 매 프레임 전송 여부·관절 목표·속도·상태 문구가 같아야 한다.
   - 특이점 처리 켬: 팔꿈치 지표가 경계(0.10) 아래로 내려가지 않아야 한다. 원본이 얼마나 내려가는지도 보여 준다.

사용 (저장소 루트에서):
    ./build_cpp.sh
    python3 cpp/mr_crab_control/test/compare_with_python.py
    python3 cpp/mr_crab_control/test/compare_with_python.py --replay path/to/replay_follow
"""
import argparse
import builtins
import json
import math
import random
import subprocess
import sys
import tempfile
import types
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
ELBOW_STOP = 0.10
READY = [0.0, -1.0, 1.0, 0.0]


# ── 관측 시퀀스 ──
def make_follow_sequence(path, secs, far_only, seed=7):
    """손이 흔들리고 멀어졌다 가까워짐(mix) 또는 보정 후 계속 멀리 있음(far)."""
    rnd = random.Random(seed)
    t, last_t, last_seen = 100.0, None, -1e9
    with open(path, "w") as f:
        f.write("t,dt,x,y,size,flags,c1,c2,c3,c4\n")
        while t < 100.0 + secs:
            t += 1 / 30 + rnd.uniform(-0.004, 0.004)
            s = t - 100.0
            gap = (not far_only) and (14.0 < s < 15.0 or 27.0 < s < 27.4)   # 손을 놓친 구간
            if not gap:
                dt = min(t - last_t, 0.2) if last_t else 0.0
                absent = t - last_seen > 0.5
                last_seen = t
                if s < 1.0 or far_only:
                    x, y = 0.5 + rnd.gauss(0, 0.003), 0.5 + rnd.gauss(0, 0.003)
                else:
                    x = 0.5 + 0.25 * math.sin(0.7 * s) + rnd.gauss(0, 0.004)
                    y = 0.5 + 0.18 * math.sin(0.45 * s + 1.0) + rnd.gauss(0, 0.004)
                size = 0.20 if s < 1.0 else 0.10 if far_only else 0.20 * (1.0 + 0.55 * math.sin(0.35 * s))
                size *= 1 + rnd.gauss(0, 0.01)
                flags = 1 if absent else 0
                if not far_only and 20.0 < s < 22.0:
                    flags |= 2   # 정지
                if not far_only and 32.0 < s < 33.0:
                    flags |= 4   # 자세 이동 중
                f.write(f"{t:.6f},{dt:.6f},{x:.6f},{y:.6f},{size:.6f},{flags},{','.join(map(str, READY))}\n")
            last_t = t


def make_teleop_sequence(path, secs, pose, seed=11):
    """손이 화면 끝까지 좌우·위아래로 움직임 (높이 한계·이분 탐색까지 쓰이게). 놓침·정지·자세 이동 포함."""
    rnd = random.Random(seed)
    t, last_t, last_seen = 100.0, None, -1e9
    with open(path, "w") as f:
        f.write("t,dt,x,y,size,flags,c1,c2,c3,c4,p1,p2,p3,p4\n")
        while t < 100.0 + secs:
            t += 1 / 30 + rnd.uniform(-0.004, 0.004)
            s = t - 100.0
            if not (12.0 < s < 13.0 or 25.0 < s < 25.3):
                dt = min(t - last_t, 0.2) if last_t else 0.0
                absent = t - last_seen > 0.5
                last_seen = t
                x = min(max(0.5 + 0.48 * math.sin(0.5 * s) + rnd.gauss(0, 0.004), 0.0), 1.0)
                y = min(max(0.5 + 0.48 * math.sin(0.31 * s + 0.7) + rnd.gauss(0, 0.004), 0.0), 1.0)
                flags = 1 if absent else 0
                if 18.0 < s < 20.0:
                    flags |= 2
                if 30.0 < s < 31.0:
                    flags |= 4
                f.write(f"{t:.6f},{dt:.6f},{x:.6f},{y:.6f},0.2,{flags},{','.join(map(str, READY))},"
                        f"{','.join(map(str, pose))}\n")
            last_t = t


# ── 원본 불러오기 ──
class _Arr:   # numpy 대역: hand_follow / hand_teleop 이 쓰는 만큼만 (2x2 행렬, 2차원 벡터)
    def __init__(self, v):
        self.v = [list(r) for r in v] if isinstance(v[0], (list, tuple)) else [float(x) for x in v]

    def _mat(self):
        return isinstance(self.v[0], list)

    @property
    def T(self):
        return _Arr([list(c) for c in zip(*self.v)])

    def __matmul__(self, o):
        if o._mat():
            return _Arr([[sum(a * b for a, b in zip(r, c)) for c in zip(*o.v)] for r in self.v])
        return _Arr([sum(a * b for a, b in zip(r, o.v)) for r in self.v])

    def __add__(self, o):
        if self._mat():
            return _Arr([[a + b for a, b in zip(r, s)] for r, s in zip(self.v, o.v)])
        return _Arr([a + b for a, b in zip(self.v, o.v)])

    def __sub__(self, o):
        return _Arr([a - b for a, b in zip(self.v, o.v)])

    def __rsub__(self, o):
        return _asarray(o) - self

    def __truediv__(self, k):
        return _Arr([a / k for a in self.v])

    def __rmul__(self, k):
        return _Arr([[k * a for a in r] for r in self.v]) if self._mat() else _Arr([k * a for a in self.v])

    def __getitem__(self, i):
        return self.v[i]


def _asarray(v):
    return v if isinstance(v, _Arr) else _Arr(v)


def _solve(M, b):
    (a, c), (d, e) = M.v
    det = a * e - c * d
    return _Arr([(e * b.v[0] - c * b.v[1]) / det, (-d * b.v[0] + a * b.v[1]) / det])


class _Any:
    def __init__(self, *a, **k): pass
    def __getattr__(self, n): return _Any()
    def __call__(self, *a, **k): return _Any()


def load_modules(follow_path, teleop_path):
    # numpy 가 있어도 대역을 쓴다: numpy.linalg.solve(LU 분해)와 C++ 의 2x2 공식은 마지막 자리에서 다를 수 있어,
    # 임계값(pub_eps 등) 근처에서 판단이 갈리면 비교가 흔들린다. 대역은 C++ 와 같은 공식이라 결과가 비트 단위로 같다.
    np = types.ModuleType("numpy")
    np.array = lambda v, *a, **k: _Arr(v)
    np.asarray = _asarray
    np.eye = lambda n: _Arr([[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)])
    np.mean = lambda v: sum(v) / len(v)
    np.linalg = types.SimpleNamespace(solve=_solve, norm=lambda v: math.sqrt(sum(x * x for x in v.v)))
    sys.modules["numpy"] = np
    for n in ["cv2", "mediapipe", "mediapipe.tasks", "mediapipe.tasks.python", "rclpy", "rclpy.action", "rclpy.node",
              "rclpy.qos", "builtin_interfaces", "builtin_interfaces.msg", "control_msgs", "control_msgs.action",
              "sensor_msgs", "sensor_msgs.msg", "std_msgs", "std_msgs.msg", "trajectory_msgs", "trajectory_msgs.msg"]:
        sys.modules[n] = types.ModuleType(n)
    m = sys.modules
    m["mediapipe.tasks.python"].BaseOptions = _Any
    m["mediapipe.tasks.python"].vision = _Any()
    m["rclpy.action"].ActionClient = _Any
    m["rclpy.node"].Node = object
    m["rclpy.qos"].qos_profile_sensor_data = None
    for mod, names in [("builtin_interfaces.msg", ["Duration"]), ("control_msgs.action", ["GripperCommand"]),
                       ("sensor_msgs.msg", ["Image", "JointState"]), ("std_msgs.msg", ["Float64MultiArray", "String"]),
                       ("trajectory_msgs.msg", ["JointTrajectory", "JointTrajectoryPoint"])]:
        for n in names:
            setattr(m[mod], n, _Any)
    mods = {}
    for name, path in (("hand_follow", follow_path), ("hand_teleop", teleop_path)):
        mod = types.ModuleType(name)
        mod.__file__ = str(path)
        sys.modules[name] = mod   # hand_teleop 이 import hand_follow 를 한다
        exec(compile(Path(path).read_text(encoding="utf-8"), str(path), "exec"), mod.__dict__)
        mods[name] = mod
    return mods["hand_follow"], mods["hand_teleop"]


def _base_node(cls, hf, a):
    node = object.__new__(cls)
    node.__dict__.update(a=a, cur={}, target=None, size=None, ref=None, _ref_buf=[], depth_pos=0.0, depth_note="",
                         vel={"pan": 0.0, "tilt": 0.0, "depth": 0.0}, sent=None, last_pub=0.0, n_pub=0, log=None,
                         homing=False, cpp=False)
    node.fx = hf.OneEuro(a.smooth, a.smooth_beta)
    node.fy = hf.OneEuro(a.smooth, a.smooth_beta)
    node.fs = hf.OneEuro(a.smooth * 0.35, a.smooth_beta * 0.4)
    return node


def follow_node(hf, max_travel):
    """HandFollow, argparse 기본값."""
    a = types.SimpleNamespace(
        pan_joint="joint1", tilt_joint="joint4", pan_sign=-1.0, tilt_sign=1.0, gain=0.8, max_rate=0.4, deadband=0.06,
        pan_range=1.5, tilt_min=-1.0, tilt_max=1.5, no_depth=False, depth_sign=1.0, depth_gain=0.3,
        max_depth_speed=0.06, depth_deadband=0.18, ref_size=None, min_height=0.05, max_travel=max_travel,
        smooth=1.0, smooth_beta=4.0, accel=1.5, depth_accel=0.3, pub_rate=30.0, pub_eps=0.001, horizon=0.05,
        dry_run=True, log=None, cpp=False)
    return _base_node(hf.HandFollow, hf, a)


def teleop_node(hf, ht, pose, z_range):
    """HandTeleop, argparse 기본값. __init__ 이 하는 계산(q0, φ0, p4_0)만 따로 한다."""
    a = types.SimpleNamespace(
        neutral_x=0.5, neutral_y=0.5, deadzone=0.05, yaw_range=0.8, pan_range=1.2, pan_sign=-1.0, z_range=z_range,
        z_sign=1.0, min_height=0.05, max_speed=0.5, smooth=1.5, smooth_beta=8.0, pub_rate=30.0, pub_eps=0.001,
        horizon=0.05, dry_run=True, log=None, no_depth=True, ref_size=None, cpp=False)
    node = _base_node(ht.HandTeleop, hf, a)
    node.home = dict(zip(hf.ARM, pose))
    node.q0 = dict(node.home)
    node.phi0 = node.q0["joint2"] + node.q0["joint3"] + node.q0["joint4"]
    node.p4_0 = _Arr(hf.fk(node.q0["joint2"], node.q0["joint3"], node.q0["joint4"])[0])
    return node


def run_python(node, arm, in_path, out_path):
    """원본 control() 을 차례로. 팔은 마지막 명령으로 1차 지연(80 ms) — replay_main.cpp 와 같은 모델."""
    quiet, builtins.print = builtins.print, lambda *x, **k: None   # '기준 손 크기' 안내 끄기
    try:
        with open(in_path) as f, open(out_path, "w", encoding="utf-8") as out:
            next(f)
            out.write("published,t1,t2,t3,t4,vp,vt,vd,note\n")
            cur = cmd = None
            for line in f:
                t, dt, x, y, size, flags, *rest = line.strip().split(",")
                flags = int(flags)
                if cur is None:
                    cur = [float(v) for v in rest[:4]]
                    cmd = list(cur)
                else:
                    k = min(1.0, float(dt) / 0.08)
                    cur = [q + (m - q) * k for q, m in zip(cur, cmd)]
                node.cur = dict(zip(arm, cur))
                node.homing = bool(flags & 4)
                before = node.n_pub
                node.control((float(x), float(y)), float(size), float(t), float(dt), bool(flags & 1),
                             hold=bool(flags & 2))
                if node.n_pub > before:
                    cmd = [node.target[j] for j in arm]
                tg = [node.target[j] for j in arm] if node.target else [0.0] * 4
                out.write(f"{int(node.n_pub > before)}," + ",".join(f"{v:.10f}" for v in tg) +
                          f",{node.vel['pan']:.10f},{node.vel['tilt']:.10f},{node.vel['depth']:.10f},"
                          f"{node.depth_note}\n")
    finally:
        builtins.print = quiet


def run_cpp(replay, mode, in_path, out_path, avoid, param):
    with open(in_path) as fi, open(out_path, "w", encoding="utf-8") as fo:
        subprocess.run([str(replay), mode, "1" if avoid else "0", str(param)], stdin=fi, stdout=fo, check=True)


def read(path):
    return [line.split(",") for line in Path(path).read_text(encoding="utf-8").splitlines()[1:]]


def elbow_index(q3):   # omx_planar.cpp 와 같은 식
    a = (0.024, 0.128)
    b = (0.124 * math.cos(q3), -0.124 * math.sin(q3))
    r = (a[0] + b[0], a[1] + b[1])
    return abs(r[0] * b[1] - r[1] * b[0]) / (math.hypot(*r) * 0.124)


def compare(name, py, off, on):
    worst = max(abs(float(x) - float(y)) for p, c in zip(py, off) for x, y in zip(p[1:8], c[1:8]))
    mism = sum(p[0] != c[0] or p[8] != c[8] for p, c in zip(py, off))
    same = len(py) == len(off) and mism == 0 and worst < 1e-9
    py_min = min(elbow_index(float(p[3])) for p in py[1:])
    on_min = min(float(c[9]) for c in on[1:])
    safe = on_min >= ELBOW_STOP - 1e-6
    on_same = all(p[0] == c[0] and p[8] == c[8] and p[1:5] == c[1:5] for p, c in zip(py, on))
    print(f"[{name}] {len(py)} 프레임, 전송 {sum(int(p[0]) for p in py)}회")
    print(f"  특이점 처리 끔 vs 원본: 최대 차이 {worst:.1e}, 다른 프레임 {mism} -> {'같음' if same else '다름'}")
    print(f"  팔꿈치 지표 최소: 원본 {py_min:.4f} / C++ {on_min:.4f} -> {'OK' if safe else '경계 넘음'}"
          f"{' (특이점 처리를 켜도 원본과 같음)' if on_same else ''}")
    return same and safe


def main():
    default_replay = REPO / "install" / "mr_crab_control" / "lib" / "mr_crab_control" / "replay_follow"
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--replay", type=Path, default=default_replay, help="replay_follow 실행 파일")
    ap.add_argument("--hand-follow", type=Path, default=REPO / "hand_follow.py")
    ap.add_argument("--hand-teleop", type=Path, default=REPO / "hand_teleop.py")
    ap.add_argument("--teleop-pose", type=Path, default=REPO / "teleop_pose.json")
    a = ap.parse_args()
    if not a.replay.exists():
        sys.exit(f"replay_follow 가 없습니다: {a.replay} (먼저 ./build_cpp.sh)")
    hf, ht = load_modules(a.hand_follow, a.hand_teleop)
    pose = [float(json.loads(a.teleop_pose.read_text())[j]) for j in hf.ARM]
    ok = True
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        seq, py, off, on = d / "in.csv", d / "py.csv", d / "off.csv", d / "on.csv"
        print("== hand_follow")
        for name, far, travel in (("mix", False, 0.12), ("far", True, 0.12), ("far, max_travel 1.0", True, 1.0)):
            make_follow_sequence(seq, 40.0, far)
            run_python(follow_node(hf, travel), hf.ARM, seq, py)
            run_cpp(a.replay, "follow", seq, off, False, travel)
            run_cpp(a.replay, "follow", seq, on, True, travel)
            ok &= compare(name, read(py), read(off), read(on))
        print("== hand_teleop")
        for z_range in (0.08, 0.13, 0.25):
            make_teleop_sequence(seq, 40.0, pose)
            run_python(teleop_node(hf, ht, pose, z_range), hf.ARM, seq, py)
            run_cpp(a.replay, "teleop", seq, off, False, z_range)
            run_cpp(a.replay, "teleop", seq, on, True, z_range)
            ok &= compare(f"z_range {z_range}", read(py), read(off), read(on))
    print("통과" if ok else "실패")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
