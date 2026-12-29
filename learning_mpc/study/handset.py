"""One manual run per recording. All times are monotonic seconds."""
import math


class Handset:
    def __init__(self, limit):
        if limit not in (.8, 1., 1.5, 2.):
            raise ValueError('지원하지 않는 속도')
        self.limit = limit
        self.phase = 'WAIT'
        self.reason = ''
        self.speed = 0.
        self.steer = 0.
        self.last = None
        self.neutral_since = None
        self.start = None
        self.previous = None

    def stop(self, why):
        self.phase = 'STOP'
        self.reason = self.reason or why
        self.speed = self.steer = 0.

    def pad(self, t, axes, buttons, fresh, healthy, stationary):
        if self.phase == 'STOP':
            return
        if self.last is not None and t - self.last >= .1 and self.phase != 'WAIT':
            self.stop('패드 수신 간격 초과')
            return
        self.last = t
        valid = (fresh and len(axes) == 8 and len(buttons) == 11
                 and all(math.isfinite(x) and abs(x) <= 1 for x in axes)
                 and all(x in (0, 1) for x in buttons))
        if not valid or not healthy:
            self.neutral_since = None
            if self.phase != 'WAIT':
                self.stop('패드 또는 센서 상태 이상')
            return
        lb, lt, steer = bool(buttons[4]), axes[2], axes[3]
        neutral = abs(steer) <= .05 and lt >= .8
        cancel = any(v for i, v in enumerate(buttons) if i != 4) or abs(axes[1]) > .1
        if self.phase == 'WAIT':
            if not stationary or lb or cancel or not neutral:
                self.neutral_since = None
            elif self.neutral_since is None:
                self.neutral_since = t
            elif t - self.neutral_since >= 1.:
                self.phase = 'READY'
        elif cancel:
            self.stop('취소 입력')
        elif self.phase == 'READY':
            if not stationary or not neutral:
                self.stop('중립 해제 또는 정지 불일치')
            elif lb:
                self.phase = 'LB'
        elif not lb:
            self.stop('LB 해제')
        elif self.phase == 'LB':
            if not stationary or abs(steer) > .05:
                self.stop('출발 전 중립 이상')
            elif lt < -.5:
                self.phase = 'RUN'
                self.start = t
        elif lt >= -.5:
            self.stop('LT 해제')
        else:
            self.steer = steer * .4

    def output(self, t):
        dt = 0 if self.previous is None else t - self.previous
        self.previous = t
        if self.phase not in ('WAIT', 'STOP') and (
                self.last is None or t - self.last >= .1 or not 0 <= dt < .1):
            self.stop('입력 또는 제어 주기 초과')
        if self.phase == 'RUN':
            self.speed = min(self.limit, self.speed + min(.025, dt) * .8)
        return self.speed, self.steer
