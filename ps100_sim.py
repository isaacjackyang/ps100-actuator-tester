# -*- coding: utf-8 -*-
"""
PS100 驅動器模擬器（不接硬體也能試用 actuator_jog.py）

模擬項目：
  - 9600 bps 8N2 的傳輸時間、驅動器回應延遲
  - 485 速度模式：PA24 速度命令、PA40/PA41 加減速斜坡、PA53 伺服使能
  - 監看區 0x1000 轉速、0x1001/0x1002 32-bit 位置 (131072 counts/圈)
  - 機構硬限位（撞到就停住，可用來測「卡住偵測」）
  - 可選：方向相反（測「方向異常」保護）、隨機通訊失敗
用法：python actuator_jog.py --sim
"""
import random
import time

from ps100_modbus import ModbusError

CPR = 131072


class RealClock:
    now = staticmethod(time.perf_counter)
    sleep = staticmethod(time.sleep)


class SimLink:
    def __init__(self, clock=RealClock, baud=9600, start_pos=0,
                 travel=(-2 * CPR, 60 * CPR), wrong_dir=False, fail_rate=0.0, seed=1,
                 usb_latency=0.002, turnaround=0.003, drive_delay=0.002, jitter=0.0,
                 motor_tau=0.0, report_tau=0.0, speed_noise=0.0,
                 ramp_factor=1.0, speed_refresh=0.0, low_speed=0.0):
        self.clock = clock
        self.baud = baud
        self.pa = {n: 0 for n in range(128)}
        self.pa.update({4: 1, 22: 1, 23: 5000, 24: 0, 40: 100, 41: 100, 53: 1, 71: 1, 72: 96, 73: 0})
        self.pos = float(start_pos)
        self.v = 0.0                    # 實際轉速 rpm
        self.ref = 0.0                  # 驅動器內部斜坡後的速度命令
        self.v_rep = 0.0                # 回報的轉速（可加濾波）
        self.motor_tau = motor_tau      # 馬達跟隨速度命令的延遲（一階）
        self.report_tau = report_tau    # 轉速回報的濾波時間常數
        self.speed_noise = speed_noise  # 轉速回報的隨機雜訊 (rpm)
        self.ramp_factor = ramp_factor  # 實際加減速率 ÷ PA40/41 標稱值（實機約 0.8）
        self.speed_refresh = speed_refresh  # 轉速暫存器多久才更新一次（實機約 0.17 s）
        self.low_speed = low_speed      # 命令低於這個轉速時馬達幾乎跟不上（實機約 12 rpm）
        self.v_reg, self.t_reg = 0.0, -1e9
        self.eff_cmd = 0                # 驅動器內部已生效的速度命令
        self.pending = []               # [(生效時間, 命令)]
        self.t = clock.now()
        self.travel = travel
        self.sign = -1 if wrong_dir else 1
        self.fail_rate = fail_rate
        self.rng = random.Random(seed)
        self.usb_latency = usb_latency
        self.turnaround = turnaround
        self.drive_delay = drive_delay
        self.jitter = jitter            # 每次通訊額外隨機延遲上限 (秒)
        self.crashed = False
        self.closed = False

    # --- 物理 ---
    def _target(self):
        if self.pa[53] != 1 or self.pa[4] != 1 or self.pa[22] != 1:
            return 0.0
        c = float(self.eff_cmd)
        if self.low_speed and abs(c) < self.low_speed:
            c *= 0.18                    # 實機：命令 9 rpm 實際約 1.6 rpm
        return c

    def _advance(self, t_to):
        while self.t < t_to:
            while self.pending and self.pending[0][0] <= self.t:
                self.eff_cmd = self.pending.pop(0)[1]
            target = self._target()
            if target == 0 and self.v == 0 and self.ref == 0 and self.v_rep == 0 and not self.pending:
                self.t = t_to
                break
            dt = min(0.0005, t_to - self.t)
            speeding_up = abs(target) > abs(self.ref) and (self.ref == 0 or (target > 0) == (self.ref > 0))
            ms = self.pa[40] if speeding_up else self.pa[41]
            rate = 1000.0 / max(ms, 1) * 1000.0 * self.ramp_factor   # rpm/s
            dv = target - self.ref
            step = rate * dt
            self.ref = target if abs(dv) <= step else self.ref + (step if dv > 0 else -step)
            if self.motor_tau > 0:
                self.v += (self.ref - self.v) * min(1.0, dt / self.motor_tau)
                if abs(self.v - self.ref) < 1e-3:
                    self.v = self.ref
            else:
                self.v = self.ref
            if self.report_tau > 0:
                self.v_rep += (self.v - self.v_rep) * min(1.0, dt / self.report_tau)
                if abs(self.v_rep - self.v) < 1e-3:
                    self.v_rep = self.v
            else:
                self.v_rep = self.v
            self.pos += self.sign * self.v / 60.0 * CPR * dt
            lo, hi = self.travel
            if self.pos < lo or self.pos > hi:      # 撞到機構端點
                self.pos = min(max(self.pos, lo), hi)
                self.v = self.ref = self.v_rep = 0.0
                self.crashed = True
            self.t += dt

    # --- 通訊 ---
    def _char(self, n):
        return n * 11.0 / self.baud

    def _lat(self):
        return self.usb_latency + (self.rng.uniform(0, self.jitter) if self.jitter else 0.0)

    def _maybe_fail(self):
        if self.fail_rate and self.rng.random() < self.fail_rate:
            self.clock.sleep(0.15)
            self._advance(self.clock.now())
            raise ModbusError("逾時/無回應（模擬）")

    def _regs(self, addr, n):
        out = []
        p = int(round(self.pos))
        for a in range(addr, addr + n):
            if a < 128:
                v = self.pa[a]
            elif a == 0x1000:
                v_now = self.v_rep + (self.rng.uniform(-self.speed_noise, self.speed_noise) if self.speed_noise else 0.0)
                if self.speed_refresh:
                    if self.t - self.t_reg >= self.speed_refresh:
                        self.v_reg, self.t_reg = v_now, self.t
                    v_now = self.v_reg
                v = int(round(v_now)) * self.sign
            elif a == 0x1001:
                v = p & 0xFFFF
            elif a == 0x1002:
                v = (p >> 16) & 0xFFFF
            elif a == 0x1012:
                v = 320
            else:
                v = 0
            v &= 0xFFFF
            out.append(v - 0x10000 if v >= 0x8000 else v)
        return out

    def read(self, addr, count=1):
        if self.closed:
            raise ModbusError("序列埠已關閉（模擬）")
        self._maybe_fail()
        self.clock.sleep(self._char(8) + self._lat())
        self._advance(self.clock.now())
        vals = self._regs(addr, count)
        self.clock.sleep(self.turnaround + self._char(5 + 2 * count) + self.usb_latency)
        self._advance(self.clock.now())
        return vals

    def write(self, addr, value):
        if self.closed:
            raise ModbusError("序列埠已關閉（模擬）")
        lost_after_apply = False
        if self.fail_rate and self.rng.random() < self.fail_rate:
            lost_after_apply = self.rng.random() < 0.5
            if not lost_after_apply:
                self._maybe_fail_now()
        self.clock.sleep(self._char(8) + self._lat())
        now = self.clock.now()
        self._advance(now)
        value = value - 0x10000 if value >= 0x8000 else value
        if addr < 128:
            self.pa[addr] = value
            if addr == 24:
                self.pending.append((now + self.drive_delay, value))
        if lost_after_apply:
            self._maybe_fail_now()
        self.clock.sleep(self.turnaround + self._char(8) + self.usb_latency)
        self._advance(self.clock.now())

    def _maybe_fail_now(self):
        self.clock.sleep(0.15)
        self._advance(self.clock.now())
        raise ModbusError("逾時/無回應（模擬）")

    def close(self):
        self.closed = True
