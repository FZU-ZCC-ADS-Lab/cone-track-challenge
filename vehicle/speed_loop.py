from __future__ import annotations
from dataclasses import dataclass
import numpy as np
PWM_HARD_MAX = 1620
PWM_FAST_MAX = 1680

@dataclass
class SpeedLoopConfig:
    pwm_mid: int = 1540
    pwm_floor: int = 1590
    pwm_breakaway: int = 1594
    pwm_max: int = PWM_HARD_MAX
    kp: float = 8.0
    ki: float = 75.0
    down_rate: float = 200.0
    up_rate: float = 20.0
    floor_bump_up: int = 6
    collapse_frac: float = 0.5
    hold_frac: float = 0.8
    overspeed_margin: float = 0.2
    floor_below_break: int = 4
    move_frames: int = 2
    floor_relax: float = 2.0
    start_margin: int = 20
    launch_from: int = 1540
    retry_hold: float = 0.8
    retry_gap: float = 0.3
    retry_step: int = 4
    launch_max: int = 1610
    stall_speed: float = 0.05
    target_rate: float = 0.0
    resume_after_stop: bool = False
    down_ff: bool = False
    down_band: float = 0.1
    ff_tau: float = 0.5
    kp_down: float = 80.0
    ff_pwm: tuple = (1560, 1580, 1590, 1600, 1610, 1620, 1630, 1640, 1650, 1660, 1670, 1680)
    ff_speed: tuple = (0.0, 0.54, 0.54, 0.55, 0.63, 1.11, 1.47, 1.93, 2.3, 2.79, 3.07, 3.83)
    i_limit: float = 80.0
    up_rate_moving: float = 0.0
    up_ff: bool = False

    def __post_init__(self):
        if self.up_rate_moving and self.up_rate_moving < self.up_rate:
            raise ValueError('up_rate_moving must be zero or at least up_rate')
        if not self.pwm_mid < self.pwm_floor <= self.pwm_breakaway <= self.pwm_max:
            raise ValueError(f'要满足 pwm_mid < pwm_floor <= pwm_breakaway <= pwm_max,给的是 {self.pwm_mid}/{self.pwm_floor}/{self.pwm_breakaway}/{self.pwm_max}')
        if self.pwm_max > PWM_FAST_MAX:
            raise ValueError(f'pwm_max 不能超过硬上限 {PWM_FAST_MAX}')
        if not 10.0 <= self.up_rate <= 70.0:
            raise ValueError(f'up_rate {self.up_rate} 超出可用区间 [10, 70] PWM/s:太慢电调不起转,太快等于跳变')
        if not 0.0 < self.collapse_frac < 1.0:
            raise ValueError('要满足 0 < collapse_frac < 1')
        if self.target_rate < 0:
            raise ValueError('target_rate 不能是负的')
        if not self.launch_from < self.launch_max <= self.pwm_max:
            raise ValueError(f'要满足 launch_from < launch_max <= pwm_max,给的是 {self.launch_from}/{self.launch_max}')
        if not self.pwm_mid <= self.launch_from < self.pwm_breakaway:
            raise ValueError(f'launch_from 要在 [pwm_mid, pwm_breakaway) 里,给的是 {self.launch_from}:跳过破静点就是突加油门')

class SpeedLoop:

    def __init__(self, cfg: SpeedLoopConfig | None=None):
        self.cfg = cfg or SpeedLoopConfig()
        self.floor = float(self.cfg.pwm_floor)
        self.ff_off = 0.0
        self.v_prev, self.dv = (None, 0.0)
        self.floor_base = self.floor
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.ref = 0.0
        self.last_pwm = float(self.cfg.pwm_mid)
        self.stalled = True
        self.reached = False
        self.launching = True
        self.moving_n = 0
        self._resume = None
        self._clear_steps()

    def _up_rate(self):
        c = self.cfg
        return c.up_rate_moving if c.up_rate_moving and (not self.stalled) else c.up_rate

    def steady_pwm(self, speed: float, raw: bool=False) -> float:
        c = self.cfg
        p = float(np.interp(speed, c.ff_speed[2:], c.ff_pwm[2:]))
        return p if raw else p + self.ff_off

    def brake(self):
        snap = self._resume
        if snap is None and (not self.stalled) and (self.last_pwm > self.cfg.pwm_mid):
            snap = (self.last_pwm, self.integral, self.launching, self.reached)
        self.reset()
        self._resume = snap

    def _clear_steps(self):
        self.step_pwm = None
        self.step_held = 0.0
        self.gap_left = 0.0

    def _adapt_floor(self, target, measured, dt):
        c = self.cfg
        if self.last_pwm <= self.floor + 1e-06 and measured > target + c.overspeed_margin and (self.floor > self.floor_base):
            self.floor = max(self.floor_base, self.floor - c.floor_relax * dt)
        if measured >= target * c.hold_frac:
            self.reached = True
            return
        if not (self.reached and measured < target * c.collapse_frac):
            return
        self.floor = min(float(min(c.pwm_max, c.pwm_breakaway + c.start_margin)), max(self.floor, self.last_pwm + c.floor_bump_up))
        self.reached = False

    def _learn_breakaway(self):
        c = self.cfg
        self.floor = self.floor_base = float(min(c.pwm_breakaway + c.start_margin, max(c.pwm_mid + 2, self.last_pwm - c.floor_below_break)))
        self.launching = False

    def _staircase(self, dt):
        c = self.cfg
        if self.gap_left > 0:
            self.gap_left -= dt
            if self.gap_left <= 1e-09:
                self.gap_left = 0.0
                self.step_pwm = min(float(c.launch_max), self.step_pwm + c.retry_step)
                self.step_held = 0.0
            self.last_pwm = float(c.pwm_mid)
            return self.last_pwm
        if self.step_pwm is None:
            self.step_pwm, self.step_held = (float(c.launch_from), 0.0)
        self.step_held += dt
        if self.step_held > c.retry_hold + 1e-09:
            self.gap_left = c.retry_gap
            self.last_pwm = float(c.pwm_mid)
            return self.last_pwm
        self.last_pwm = self.step_pwm
        return self.last_pwm

    def update(self, target: float, measured: float, dt: float) -> float:
        c = self.cfg
        if dt <= 0:
            return self.last_pwm
        if target <= 0:
            if c.resume_after_stop:
                self.brake()
            else:
                self.reset()
            return float(c.pwm_mid)
        if self._resume is not None:
            snap, self._resume = (self._resume, None)
            if measured >= c.stall_speed:
                self.last_pwm, self.integral, self.launching, self.reached = snap
                self.stalled = False
        self.moving_n = self.moving_n + 1 if measured >= c.stall_speed else 0
        if c.launch_from > c.pwm_mid:
            if measured < c.stall_speed and (self.launching or self.stalled):
                self.stalled = True
                return self._staircase(dt)
            if self.gap_left > 0:
                self.last_pwm = self.step_pwm
            self._clear_steps()
        if self.launching and self.moving_n >= c.move_frames:
            self._learn_breakaway()
        if self.last_pwm < self.floor:
            start = max(self.last_pwm, float(c.launch_from))
            self.last_pwm = min(max(self.floor, start), start + c.up_rate * dt)
            return self.last_pwm
        was_stalled = self.stalled
        self.stalled = measured < c.stall_speed
        if c.target_rate <= 0:
            self.ref = target
        else:
            if target > self.ref and measured > self.ref:
                self.ref = min(target, measured)
            elif target < self.ref and measured < self.ref:
                self.ref = max(target, measured)
            if not self.stalled:
                step = c.target_rate * dt
                self.ref += max(-step, min(step, target - self.ref))
        error = self.ref - measured
        if was_stalled and (not self.stalled):
            lim = c.i_limit / max(c.ki, 1e-09)
            self.integral = max(-lim, min(lim, (self.last_pwm - self.floor - c.kp * error) / max(c.ki, 1e-09)))
        if self.stalled:
            pwm = min(float(c.pwm_breakaway + c.start_margin), self.last_pwm + c.up_rate * dt)
        else:
            self._adapt_floor(target, measured, dt)
            saturated_low = self.last_pwm <= self.floor + 1e-06 and error < 0
            wanted = self.floor + c.kp * error + c.ki * self.integral
            capped_high = error > 0 and wanted >= min(float(c.pwm_max), self.last_pwm + self._up_rate() * dt)
            if not (saturated_low or capped_high):
                self.integral += error * dt
                self.integral = max(-c.i_limit / max(c.ki, 1e-09), min(c.i_limit / max(c.ki, 1e-09), self.integral))
            pwm = self.floor + c.kp * error + c.ki * self.integral
        if self.v_prev is not None:
            self.dv += ((measured - self.v_prev) / dt - self.dv) * min(1.0, dt / 0.3)
        self.v_prev = measured
        if (c.down_ff or c.up_ff) and (not self.stalled) and (abs(error) < c.down_band):
            op = self.floor + c.ki * self.integral
            self.ff_off += (op - self.steady_pwm(measured, raw=True) - self.ff_off) * min(1.0, dt / c.ff_tau)
        if c.down_ff and (not self.stalled) and (error < -c.down_band):
            if self.dv >= -0.2:
                self.ff_off += c.ki * (error + c.down_band) * dt
            pwm = max(self.floor, self.steady_pwm(self.ref) + c.kp_down * (error + c.down_band))
            lim = c.i_limit / max(c.ki, 1e-09)
            self.integral = max(-lim, min(lim, (pwm - self.floor - c.kp * error) / max(c.ki, 1e-09)))
        pwm = max(self.floor, min(float(c.pwm_max), pwm))
        if c.up_ff and (not self.stalled) and (error > c.down_band):
            ff = self.steady_pwm(self.ref)
            if pwm < ff:
                pwm = max(self.floor, min(float(c.pwm_max), ff))
                lim = c.i_limit / max(c.ki, 1e-09)
                self.integral = max(-lim, min(lim, (ff - self.floor - c.kp * error) / max(c.ki, 1e-09)))
        pwm = min(pwm, self.last_pwm + self._up_rate() * dt)
        pwm = max(pwm, self.last_pwm - c.down_rate * dt)
        pwm = max(self.floor, min(float(c.pwm_max), pwm))
        self.last_pwm = pwm
        return pwm
