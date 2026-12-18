"""music_beats.py 시험 (librosa 불필요). cheolpuduck tests/test_music.py 의 분석 시험을 옮기고 박자 파일 형식을 더했다.

    python3 tests/test_music_beats.py
numpy 가 있으면 퍼센타일·이동 평균이 cheolpuduck(numpy) 구현과 같은지도 본다.
"""
import io
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import music_beats as mb  # noqa: E402


def linspace(a, b, n):
    return [a + (b - a) * i / (n - 1) for i in range(n)]


def test_half_time_for_fast_songs():
    beats = [i * 60 / 170 for i in range(int(10 / (60 / 170)))]
    rms_t = linspace(0, 10, 500)
    bm = mb.beatmap_from(beats, [1.0] * 500, rms_t, 10, 170)
    assert bm["half_time"] and math.isclose(bm["tempo"], 85)
    assert bm["beats"] == beats[::2]
    assert not mb.beatmap_from(beats, [1.0] * 500, rms_t, 10, 120)["half_time"]


def test_energy_follows_loudness():
    rms_t = linspace(0, 20, 2000)
    rms = [0.05 if t < 10 else 0.5 for t in rms_t]
    bm = mb.beatmap_from([i * 0.5 for i in range(40)], rms, rms_t, 20, 120)
    e = dict(zip(bm["energy_t"], bm["energy"]))
    at = lambda t: e[min(e, key=lambda k: abs(k - t))]  # noqa: E731
    assert at(3) < 0.2 and at(17) > 0.8
    assert min(bm["energy"]) >= 0 and max(bm["energy"]) <= 1


def test_uniformly_loud_song_stays_energetic():
    # 처음부터 끝까지 큰 곡: 1~2 dB 흔들림을 0~1 로 부풀리지 않아야 한다
    rms_t = linspace(0, 30, 3000)
    rms = [0.5 * (1 + 0.1 * math.sin(t * 3)) for t in rms_t]
    bm = mb.beatmap_from([i * 0.5 for i in range(60)], rms, rms_t, 30, 120)
    assert min(bm["energy"][100:-100]) > 0.8


def test_metronome_layers():
    bm = mb.metronome(120, 30)
    gaps = [b - a for a, b in zip(bm["beats"], bm["beats"][1:])]
    assert all(abs(g - 0.5) < 1e-6 for g in gaps)
    assert bm["beats"][0] == 1.0 and bm["beats"][-1] < 29.5
    e = dict(zip(bm["energy_t"], bm["energy"]))
    assert e[3.0] < 0.25 and 0.5 < e[15.0] < 0.7 and e[27.0] > 0.95


def test_file_format():
    out = io.StringIO()
    mb.write(mb.metronome(100, 6), out, "/tmp/song.mp3")
    lines = out.getvalue().splitlines()
    assert lines[0] == "audio,/tmp/song.mp3"
    assert lines[1].startswith("tempo,100") and lines[3] == "half_time,0"
    kinds = [ln.split(",")[0] for ln in lines]
    assert kinds.count("beat") == len(mb.metronome(100, 6)["beats"])
    assert all(len(ln.split(",")) == 3 for ln in lines if ln.startswith("energy"))
    try:
        mb.write(mb.metronome(100, 6), io.StringIO(), "/tmp/a,b.mp3")
        raise AssertionError("쉼표가 든 경로를 막아야 한다")
    except ValueError:
        pass


def test_matches_numpy():
    try:
        import numpy as np
    except ImportError:
        print("  (numpy 없음: 건너뜀)")
        return
    rnd = np.random.default_rng(1)
    for n in (1, 2, 7, 100, 1001):
        xs = rnd.normal(size=n).tolist()
        for q in (0, 10, 50, 95, 100):
            assert math.isclose(mb.percentile(xs, q), float(np.percentile(xs, q)), abs_tol=1e-12)
        for k in (1, 2, 5, 40):
            if n >= 2 and k > 1:
                pad = k // 2
                xp = np.pad(np.asarray(xs), (pad, k - 1 - pad), mode="edge")
                ref = np.convolve(xp, np.ones(k) / k, mode="valid")
                assert np.allclose(mb.smooth(xs, k), ref, atol=1e-12)


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
    print("모두 통과")
