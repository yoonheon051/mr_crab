"""hand_depth.py 와 hand_teleop.py --depth 시험. 로봇·ROS·카메라·MediaPipe 불필요 (numpy 만 필요).

    python3 tests/test_hand_depth.py
깊이 영상은 만들어 쓴다: 1.2 m 뒤의 벽 앞에 손바닥 모양을 놓고, RealSense 처럼 빈 화소(0)와 잡음을 섞는다.
"""
import math
import os
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import hand_depth as hd  # noqa: E402

W, H = 640, 480
RNG = np.random.default_rng(3)


def hand_points(cx=0.5, cy=0.5, size=0.12):
    """손을 편 모양의 랜드마크 21개 (정규화 좌표). 손바닥 중심이 대략 (cx, cy)."""
    a = W / H
    pts = [(0.0, 1.0)] + [(-0.5 - 0.15 * i, 0.6 - 0.25 * i) for i in range(4)]      # 손목, 엄지
    for x in (-0.45, -0.15, 0.15, 0.45):                                            # 검지·중지·약지·새끼
        pts += [(x, -0.2 - 0.45 * i) for i in range(4)]
    return [(cx + x * size / a, cy + y * size) for x, y in pts]


def depth_image(points, dist, wall=1.2, holes=0.1, noise=0.002):
    """uint16 mm. 손바닥(손목과 손가락 뿌리를 감싸는 네모) 안은 dist, 나머지는 벽."""
    d = np.full((H, W), wall)
    xs = [points[i][0] * W for i in (0, 5, 17)]
    ys = [points[i][1] * H for i in (0, 5, 17)]
    y0, y1, x0, x1 = (max(0, int(v)) for v in (min(ys), max(ys), min(xs), max(xs)))
    d[y0:y1, x0:x1] = dist
    d = d + RNG.normal(0, noise, d.shape)
    d[RNG.random(d.shape) < holes] = 0
    return (d * 1000).round().astype(np.uint16)


def image_msg(arr, encoding, stamp=0.0, pad=0):
    raw = arr.reshape(arr.shape[0], -1).view(np.uint8)
    raw = np.pad(raw, ((0, 0), (0, pad)))
    return types.SimpleNamespace(
        height=arr.shape[0], width=arr.shape[1], step=raw.shape[1], encoding=encoding, data=raw.tobytes(), is_bigendian=0,
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=int(stamp), nanosec=round(stamp % 1 * 1e9))))


# ── 거리 재기 ──
def test_to_array_formats():
    mm = np.arange(12, dtype=np.uint16).reshape(3, 4) * 100
    m = image_msg(mm, "16UC1", pad=6)          # 줄 끝에 남는 바이트가 있어도
    got, unit = hd.to_array(m.height, m.width, m.step, m.encoding, m.data)
    assert unit == 0.001 and (got == mm).all()
    got, _ = hd.to_array(3, 4, 8, "16UC1", mm.astype(">u2").tobytes(), big_endian=True)
    assert (got == mm).all()
    meters = (mm / 1000).astype(np.float32)
    got, unit = hd.to_array(3, 4, 16, "32FC1", meters.tobytes())
    assert unit == 1.0 and (got == meters).all()
    try:
        hd.to_array(3, 4, 12, "rgb8", bytes(36))
        raise SystemExit("컬러 영상을 깊이로 받았습니다")
    except ValueError:
        pass


def test_distance_of_palm():
    for dist in (0.3, 0.6, 0.9):
        for cx, cy in ((0.5, 0.5), (0.25, 0.3), (0.8, 0.7)):
            p = hand_points(cx, cy)
            got = hd.hand_distance(depth_image(p, dist, holes=0.3), 0.001, p)
            assert got is not None and abs(got - dist) < 0.003, (dist, cx, cy, got)


def test_distance_survives_background_and_nan():
    p = hand_points()
    d = depth_image(p, 0.6).astype(np.float32) / 1000
    d[:, : int(p[9][0] * W) - 20] = 1.2        # 손바닥 한쪽이 배경으로 읽혀도 중앙값은 손
    assert abs(hd.hand_distance(d, 1.0, p) - 0.6) < 0.003
    d[::2] = np.nan
    assert abs(hd.hand_distance(d, 1.0, p) - 0.6) < 0.003


def test_no_distance_when_unreliable():
    p = hand_points()
    assert hd.hand_distance(np.zeros((H, W), np.uint16), 0.001, p) is None          # 전부 빈 화소
    assert hd.hand_distance(depth_image(p, 0.6, holes=0.9), 0.001, p) is None       # 거의 빈 화소
    assert hd.hand_distance(depth_image(p, 2.5, wall=3.0), 0.001, p) is None        # 너무 멂
    assert hd.hand_distance(depth_image(p, 0.6), 0.001, hand_points(1.4, 0.5)) is None   # 화면 밖


def test_buffer_picks_same_moment():
    b = hd.DepthBuffer(size=3, max_gap=0.1)
    assert b.nearest(1.0) is None
    for i in range(5):
        b.add(10 + i / 30, i, 0.001)
    assert b.nearest(10 + 3 / 30 + 0.01) == (3, 0.001)
    assert b.nearest(10.0) == (2, 0.001)       # 지난 것은 버리고, 남은 것 중 가장 가까운 것
    assert b.nearest(9.9) is None and b.nearest(11.0) is None


# ── 전체 흐름: 컬러·깊이 영상 → 손 인식(가짜) → 팔 목표 ──
class _Stub:
    def __init__(self, *a, **k): pass
    def __getattr__(self, n): return _Stub()
    def __call__(self, *a, **k): return _Stub()


class _Node:
    def __init__(self, name): self.subs, self.out = {}, []
    def create_subscription(self, typ, topic, cb, qos): self.subs[topic] = cb
    def create_publisher(self, typ, topic, qos): return types.SimpleNamespace(publish=lambda m: self.out.append((topic, m)))
    def get_logger(self): return types.SimpleNamespace(warn=lambda s, **k: print("warn", s))


def load_teleop():
    """hand_teleop.py 를 가짜 ROS·OpenCV·MediaPipe 로 불러온다 (numpy 는 진짜)."""
    def mod(name, **attrs):
        sys.modules[name] = types.ModuleType(name)
        sys.modules[name].__dict__.update(attrs)
    msg = lambda: type("Msg", (types.SimpleNamespace,), {})   # noqa: E731
    mod("cv2", **{n: _Stub() for n in ("drawMarker", "line", "circle", "putText", "MARKER_CROSS",
                                       "FONT_HERSHEY_SIMPLEX", "LINE_AA")})
    mod("mediapipe", Image=_Stub, ImageFormat=_Stub())
    mod("mediapipe.tasks")
    mod("mediapipe.tasks.python", BaseOptions=_Stub, vision=_Stub())
    mod("rclpy")
    mod("rclpy.action", ActionClient=_Stub)
    mod("rclpy.node", Node=_Node)
    mod("rclpy.qos", qos_profile_sensor_data=None)
    for pkg, names in (("builtin_interfaces.msg", ["Duration"]), ("control_msgs.action", ["GripperCommand"]),
                       ("sensor_msgs.msg", ["Image", "JointState"]), ("std_msgs.msg", ["Float64MultiArray", "String"]),
                       ("trajectory_msgs.msg", ["JointTrajectory", "JointTrajectoryPoint"])):
        mod(pkg.split(".")[0])
        mod(pkg, **{n: msg() for n in names})
    import hand_teleop
    return hand_teleop


class Rig:
    """가짜 카메라와 팔. 팔은 마지막 명령을 바로 따라간다고 본다."""

    def __init__(self, ht, *args):
        node = []
        argv, sys.argv = sys.argv, ["hand_teleop.py", "--no-gripper", *args]
        run, ht.run = ht.run, lambda a, cls, banner: node.append(cls(a))
        try:
            ht.main()
        finally:
            sys.argv, ht.run = argv, run
        self.ht, self.n, self.t = ht, node[0], 50.0
        self.n.on_joints(types.SimpleNamespace(name=ht.ARM, position=[self.n.q0[j] for j in ht.ARM]))
        self.clock = types.SimpleNamespace(monotonic=lambda: self.t)
        sys.modules["hand_follow"].time = ht.time = self.clock

    def show(self, seconds, dist, points=None, depth_on=True):
        """손을 dist(m) 에 seconds 동안 보여 준다. dist None 이면 깊이가 빈 화소뿐."""
        n, p = self.n, points or hand_points()
        lms = [types.SimpleNamespace(x=x, y=y) for x, y in p]
        n.lm = types.SimpleNamespace(detect_for_video=lambda *a: types.SimpleNamespace(hand_landmarks=[lms]))
        depth = np.zeros((H, W), np.uint16) if dist is None else depth_image(p, dist)
        for _ in range(int(seconds * 30)):
            self.t += 1 / 30
            n.subs[n.a.topic](image_msg(np.zeros((H, W, 3), np.uint8), "rgb8", self.t))
            if depth_on:
                n.subs[n.a.depth_topic](image_msg(depth, "16UC1", self.t + 0.004))
            _, rgb, n.stamp = n.frame
            _, self.label = n.step(rgb)
            if n.target and not n.cpp:
                n.cur = dict(n.target)
        return self

    def moved(self):
        """joint4 위치가 기준 자세에서 움직인 양 (앞, 위) m."""
        t = self.n.target
        p = self.ht.fk(t["joint2"], t["joint3"], t["joint4"])[0]
        return p[0] - self.n.p4_0[0], p[1] - self.n.p4_0[1]


def near(a, b, tol=1.5e-3):
    return math.isclose(a, b, abs_tol=tol)


def test_teleop_follows_distance(ht):
    r = Rig(ht, "--depth").show(1.0, 0.6)
    y0 = r.moved()[1]                          # 손바닥 중심이 화면 가운데에서 조금 벗어난 만큼의 높이
    assert near(r.n.neutral_dist, 0.6, 0.003) and near(r.moved()[0], 0.0)
    fwd = r.show(4.0, 0.8).moved()
    assert near(fwd[0], 0.06) and near(fwd[1], y0), (fwd, y0)
    assert "x +6.0cm" in r.label and "dist 0.80m" in r.label, r.label
    assert near(r.show(2.0, None).moved()[0], 0.06) and "no depth" in r.label     # 못 재면 그 자리
    assert near(r.show(4.0, 0.4).moved()[0], -0.06)
    assert near(Rig(ht, "--depth", "--x-sign", "-1", "--neutral-dist", "0.6").show(4.0, 0.8).moved()[0], -0.06)


def test_teleop_without_depth_ignores_it(ht):
    r = Rig(ht)
    assert r.n.a.depth_topic not in r.n.subs
    assert near(r.show(1.0, 0.6, depth_on=False).show(3.0, 0.8, depth_on=False).moved()[0], 0.0)
    assert " x " not in r.label and "dist" not in r.label, r.label
    assert len(r.n.obs_extra()) == 4


def test_teleop_depth_topic_silent(ht):
    r = Rig(ht, "--depth").show(3.0, 0.6, depth_on=False)
    assert near(r.moved()[0], 0.0) and "calibrating (no depth)" in r.label, r.label


def test_cpp_observation_carries_distance(ht):
    r = Rig(ht, "--depth", "--cpp").show(0.5, 0.7)
    obs = [m.data for topic, m in r.n.out if topic == "/hand_teleop/observation"]
    assert obs and all(len(o) == 11 for o in obs) and near(obs[-1][10], 0.7, 0.003), obs[-1:]
    r.show(0.2, None)
    assert [m.data for topic, m in r.n.out if topic == "/hand_teleop/observation"][-1][10] == 0.0


if __name__ == "__main__":
    teleop = load_teleop()
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_")]
    for name, f in tests:
        f(*([teleop] if f.__code__.co_argcount else []))
        print("ok", name)
    print(f"{len(tests)} 개 통과")
