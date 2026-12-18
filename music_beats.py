#!/usr/bin/env python3
"""음악 파일에서 박자와 곡의 세기를 뽑아 박자 파일(CSV)로 쓴다. C++ music_dance 가 이 파일로 춤을 만든다.

분석 방식은 cheolpuduck(https://github.com/yoonheon051/cheolpuduck)의 music.py 를 옮긴 것이다:
- librosa beat_track 으로 비트 시각과 템포, RMS 로 세기.
- 세기: 곡에서 큰 구간(95 퍼센타일)을 1, 그보다 12 dB 이상 작으면 0. 2초 이동 평균으로 부드럽게.
- 140 BPM 보다 빠른 곡은 한 박 걸러 춤춘다(half-time).

사용:
    python3 music_beats.py song.mp3 > song.beats.csv          # 음악 분석 (librosa 필요)
    python3 music_beats.py --bpm 120 --seconds 30 > metro.csv  # 메트로놈 (librosa·numpy 불필요, 시뮬레이션 시험용)

박자 파일 형식 (한 줄에 하나, 쉼표 구분):
    audio,<음악 파일 절대 경로>      (메트로놈이면 없음)
    tempo,<BPM>                      half-time 적용 후
    duration,<곡 길이 초>
    half_time,<0|1>
    beat,<시각 초>                   오름차순
    energy,<시각 초>,<세기 0~1>      오름차순
"""
import argparse
import math
import os
import sys

HALF_TIME_ABOVE_BPM = 140.0  # 이보다 빠른 곡은 한 박 걸러 춤춘다
ENERGY_SMOOTH_SEC = 2.0      # 세기 곡선을 몇 초 평균으로 부드럽게 할지 (약 1마디)
ENERGY_RANGE_DB = 12.0       # 곡에서 가장 큰 구간보다 이만큼(dB) 작으면 세기 0


def percentile(xs, q):
    """numpy.percentile(기본 linear 보간)과 같은 값."""
    s = sorted(xs)
    if not s:
        raise ValueError("빈 목록")
    pos = (len(s) - 1) * q / 100.0
    lo = int(math.floor(pos))
    hi = min(lo + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (pos - lo)


def smooth(xs, n):
    """길이 n 이동 평균. 양 끝은 끝값으로 채운다 (cheolpuduck music._smooth 와 같음)."""
    if n <= 1 or len(xs) < 2:
        return list(xs)
    pad = n // 2
    p = [xs[0]] * pad + list(xs) + [xs[-1]] * (n - 1 - pad)
    out, acc = [], sum(p[:n])
    for i in range(len(xs)):
        out.append(acc / n)
        if i + n < len(p):
            acc += p[i + n] - p[i]
    return out


def energy_curve(rms, rms_times):
    """RMS 곡선 -> 0~1 세기 곡선 (곡 전체 기준, dB).

    곡의 큰 구간(95 퍼센타일)을 1로 두고, 그보다 ENERGY_RANGE_DB 이상 작으면 0.
    곡의 조용한 구간(10 퍼센타일)이 그보다 더 크면 그 지점을 0으로 삼는다.
    그래서 처음부터 끝까지 비슷하게 큰 곡은 계속 1 근처에 머문다.
    """
    rms, rms_times = [float(v) for v in rms], [float(v) for v in rms_times]
    if not rms:
        return rms_times, rms
    db = [20 * math.log10(max(v, 1e-6)) for v in rms]
    hi = percentile(db, 95)
    lo = min(percentile(db, 10), hi - ENERGY_RANGE_DB)
    e = [min(max((d - lo) / (hi - lo), 0.0), 1.0) for d in db]
    if len(rms_times) > 1:
        dt = percentile([b - a for a, b in zip(rms_times, rms_times[1:])], 50)
    else:
        dt = 1.0
    return rms_times, smooth(e, max(1, int(round(ENERGY_SMOOTH_SEC / dt))))


def beatmap_from(beats, rms, rms_times, duration, tempo, half_time_above=HALF_TIME_ABOVE_BPM):
    """비트 시각과 RMS 곡선으로 박자 지도(dict)를 만든다 (librosa 없이 시험 가능)."""
    beats = [float(b) for b in beats]
    half = False
    if tempo > half_time_above and len(beats) >= 4:
        beats, tempo, half = beats[::2], tempo / 2.0, True
    et, e = energy_curve(rms, rms_times)
    return {"beats": beats, "energy_t": et, "energy": e, "tempo": float(tempo), "duration": float(duration),
            "half_time": half}


def metronome(bpm, seconds, start=1.0):
    """일정 템포, 세기는 처음 1/3 조용(0.2) → 1/3 중간(0.6) → 끝 1/3 크게(1.0). 층이 차례로 더해지는 걸 보기 좋게."""
    beat = 60.0 / bpm
    beats = []
    t = start
    while t < seconds - 0.5:
        beats.append(round(t, 6))
        t += beat
    et = [i * 0.5 for i in range(int(seconds / 0.5) + 1)]
    e = [0.2 if t < seconds / 3 else 0.6 if t < 2 * seconds / 3 else 1.0 for t in et]
    return {"beats": beats, "energy_t": et, "energy": smooth(e, 4), "tempo": float(bpm), "duration": float(seconds),
            "half_time": False}


def analyze(path, half_time_above=HALF_TIME_ABOVE_BPM):
    import librosa  # 무거워서 필요할 때만
    import numpy as np

    y, sr = librosa.load(path, sr=22050, mono=True)
    duration = len(y) / sr
    tempo, frames = librosa.beat.beat_track(y=y, sr=sr, units="frames")
    tempo = float(np.atleast_1d(tempo)[0])
    beats = librosa.frames_to_time(frames, sr=sr)
    rms = librosa.feature.rms(y=y)[0]
    rms_times = librosa.times_like(rms, sr=sr)
    return beatmap_from(beats.tolist(), rms.tolist(), rms_times.tolist(), duration, tempo, half_time_above)


def write(bm, out, audio=None):
    if audio:
        if "," in audio or "\n" in audio:
            raise ValueError("음악 파일 경로에 쉼표나 줄바꿈이 있으면 안 됩니다")
        out.write(f"audio,{audio}\n")
    out.write(f"tempo,{bm['tempo']:.6f}\nduration,{bm['duration']:.6f}\nhalf_time,{int(bm['half_time'])}\n")
    for b in bm["beats"]:
        out.write(f"beat,{b:.6f}\n")
    for t, e in zip(bm["energy_t"], bm["energy"]):
        out.write(f"energy,{t:.6f},{e:.6f}\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("music", nargs="?", help="음악 파일 (mp3/wav/ogg/flac)")
    ap.add_argument("--bpm", type=float, help="음악 대신 메트로놈 템포")
    ap.add_argument("--seconds", type=float, default=30.0, help="메트로놈 길이 (초)")
    a = ap.parse_args()
    if a.bpm:
        if not 30 <= a.bpm <= 240:
            sys.exit("--bpm 은 30~240 사이로 주세요")
        write(metronome(a.bpm, a.seconds), sys.stdout)
        return
    if not a.music:
        ap.error("음악 파일이나 --bpm 을 주세요")
    path = os.path.abspath(a.music)
    if not os.path.isfile(path):
        sys.exit(f"음악 파일이 없습니다: {path}")
    bm = analyze(path)
    if len(bm["beats"]) < 2:
        sys.exit("비트를 찾지 못했습니다. 리듬이 분명한 곡으로 시도하거나 --bpm 을 쓰세요.")
    print(f"[music] {bm['duration']:.0f}s, {bm['tempo']:.0f} BPM{' (half-time)' if bm['half_time'] else ''}, "
          f"비트 {len(bm['beats'])}개", file=sys.stderr)
    write(bm, sys.stdout, path)


if __name__ == "__main__":
    main()
