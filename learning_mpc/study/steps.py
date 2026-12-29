"""Offline stage selection and measurement. No vehicle command output."""
import csv
import math
import os
from pathlib import Path
import select
import struct
import time

import numpy as np

from .recorder import CORE, BRAKE, MUX, DATA, now, save

LEVELS = (1.0, 1.5, 2.0)
ROLES = ('analysis', 'validation')


class Preview:
    """Virtual targets for a Linux joydev F710 in XInput mode, not a driver."""

    def __init__(self):
        self.index = 0
        self.ready = self.held = False
        self.hat = 0

    def update(self, lt, steer, up, cancel):
        if cancel or not all(math.isfinite(x) and abs(x) <= 1 for x in (lt, steer, up)):
            self.ready = self.held = False
            self.hat = 0
        elif lt < -0.8:
            self.held = False
            if abs(steer) <= .05:
                direction = int(up > .5) - int(up < -.5)
                if direction and not self.hat and self.ready:
                    self.index = min(len(LEVELS) - 1, max(0, self.index + direction))
                self.hat = direction
                self.ready = not direction
            else:
                self.ready = False
        elif lt > .5 and self.ready and not self.hat and abs(steer) <= .05 and abs(up) <= .5:
            self.held = True
            self.ready = False
        elif lt <= .5 and self.held:
            self.held = self.ready = False
        return self.index + 1, LEVELS[self.index] if self.held else 0.


def preview(duration):
    """Read events locally. No ROS graph, no vehicle interface, no output device."""
    import fcntl
    if not 0 < duration <= 600:
        raise ValueError('시험 시간은 0초 초과 600초 이하입니다.')
    if Path('/sys/class/input/js0/device/name').read_text().strip() != 'Logitech Gamepad F710':
        raise ValueError('F710 장치가 아닙니다.')
    folder = DATA / 'preview'
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / (now().strftime('%Y%m%d_%H%M%S_%f') + '_pad.csv')
    state = Preview()
    with open('/dev/input/js0', 'rb', buffering=0) as pad, path.open('x') as out:
        axes, buttons = bytearray(64), bytearray(1024)
        fcntl.ioctl(pad, 0x80406a32, axes)
        fcntl.ioctl(pad, 0x84006a34, buttons)
        if list(axes[:8]) != [0, 1, 2, 3, 4, 5, 16, 17] or struct.unpack_from('HH', buttons, 8) != (310, 311):
            raise ValueError('F710 XInput 축 또는 버튼 배치 불일치')
        write = csv.writer(out)
        write.writerow(['time_s','lt','steer','up','cancel','level','virtual_mps'])
        print('비구동 패드 시험 · 방향키 위/아래로 선택, LT 누름/해제, 오른쪽 스틱 조향, LB/RB 취소')
        print(path)
        start = time.monotonic()
        inputs = {}
        last = None
        while (remaining := duration - (time.monotonic() - start)) > 0:
            if not select.select([pad], [], [], remaining)[0]:
                break
            events = os.read(pad.fileno(), 4096)
            if not events:
                raise ValueError('패드 연결 끊김')
            for _, value, kind, index in struct.iter_unpack('IhBB', events):
                inputs[kind & 127, index] = value
                keys = ((2, 2), (2, 3), (2, 7), (1, 4), (1, 5))
                if not all(key in inputs for key in keys):
                    continue
                lt, steer, hat, lb, rb = (inputs[key] for key in keys)
                sample = (lt/32767, -steer/32767, -hat/32767, bool(lb or rb))
                result = state.update(*sample)
                write.writerow([round(time.monotonic()-start, 5), *sample, *result])
                if result != last:
                    print(f'{result[0]}단 · 선택 {LEVELS[result[0]-1]:.1f} · 가상 목표 {result[1]:.1f} m/s')
                    last = result
            out.flush()
        if last is None:
            raise ValueError('패드 초기값 수신 실패')
        print('패드 시험 종료')


def review(rows, data, summary, out, plan=None):
    # Catch short events in raw streams before counting continuous 30 Hz samples.
    origin = summary['start_ns']
    t = data['time_s']
    spikes = [ns for ns, _, _, amps, *_ in rows[CORE] if abs(amps) >= 50]
    mux = rows[MUX]
    drops = [mid[0] for a, mid, b in zip(mux, mux[1:], mux[2:])
             if a[2] > .3 and mid[2] == 0 and b[2] > .3 and 0 < b[0]-a[0] < 100_000_000]
    events = spikes + drops + [ns for ns, *_ in rows[BRAKE]]
    valid = data['use'].astype(bool).copy()
    if events:
        times = (np.sort(np.asarray(events, dtype=np.int64)) - origin) * 1e-9
        valid &= np.searchsorted(times, t-.5) == np.searchsorted(times, t+.5, side='right')
    result = dict(plan=plan, raw_abs_current_ge_50A_samples=len(spikes),
                  single_frame_zero_commands=len(drops), raw_brake_messages=len(rows[BRAKE]),
                  levels=[])
    segments = []
    for level, target in enumerate(LEVELS, 1):
        selected = np.abs(data['target_mps'] - target) <= .025
        mask = valid & selected & (np.abs(data['motor_mps'] - target) <= .025)
        spans = np.flatnonzero(np.diff(np.r_[False,mask,False])).reshape(-1, 2)
        keep = np.zeros(len(t), dtype=bool)
        for left, right in spans:
            if right-left < 30:
                continue
            keep[left:right] = True
            segments.append((level, target, round(t[left],6), round(t[right-1],6), right-left))
        wheel = data['wheel_mps'][keep]
        result['levels'].append(dict(
            level=level, target_mps=target, requested_s=float(selected.sum()/30),
            valid_s=float(keep.sum()/30), samples=len(wheel),
            wheel_mean_mps=float(wheel.mean()) if len(wheel) else None,
            wheel_rmse_mps=float(np.mean((wheel-target)**2)**.5) if len(wheel) else None))
    out.mkdir(parents=True, exist_ok=True)
    save(out/'speed_steps.json', result)
    with (out/'speed_segments.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['level','target_mps','first_s','last_s','samples'])
        writer.writerows(segments)
    print('단계별 유효 시간', ' / '.join(f"{s['target_mps']:.1f} m/s {s['valid_s']:.1f}초"
                                      for s in result['levels']))
    print(out/'speed_steps.json')
    return result
