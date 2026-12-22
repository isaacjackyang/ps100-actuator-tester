# -*- coding: utf-8 -*-
"""
致動器 手動測試介面（PS100 伺服，RS-485 速度模式）

執行：python actuator_jog.py          （或雙擊 啟動手動測試.bat）
      python actuator_jog.py --sim    （不接硬體，用模擬驅動器試用介面）

功能
  - 設定螺桿導程、皮帶輪比、方向反轉
  - ＋／− 按鈕：每按一次移動設定的 mm 數，移動速度用 mm/s 設定
  - A 點（＋ 端）／B 點（− 端）軟體極限：移到位置後按「設為目前位置」，或直接輸入 mm
  - 到 A 點、到 B 點、A↔B 來回 N 次
  - Esc／空白鍵／停止鈕 = 立即停止

控制方式
  驅動器的通訊位置模式沒有說明文件，所以沿用已實測的 485 速度模式 (PA4=1、PA22=1)：
  程式不斷讀編碼器位置 (0x1001/0x1002)，離目標遠時用設定速度，接近時降到低速，
  再依通訊延遲算好時間送「速度 0」。停好後誤差 > 0.02 mm 會再低速修正（最多 2 次）。
  保護：軟體極限、沒設極限那一側的單步上限、方向異常、卡住（不動）偵測、逾時、
        通訊失敗時連續送停止、待命時速度命令被改掉會自動歸 0。

注意
  - 沒有原點，位置是相對值。驅動器斷電重開後位置計數會重來，A/B 點必須重新設定。
  - 速度模式下如果通訊整個斷掉（USB 拔掉、電腦當機），驅動器會維持最後的速度命令繼續轉！
    請把急停或電源開關放在手邊。
"""
import csv
import json
import math
import os
import queue
import struct
import sys
import threading
import time
import tkinter as tk
import traceback
from tkinter import messagebox, simpledialog, ttk

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from ps100_modbus import (PS100, ModbusError, PA_MODE, PA_SPEED_SRC, PA_MAX_SPEED, PA_SPEED1,  # noqa: E402
                          PA_ACC, PA_DEC, PA_SERVO_EN, PA_ALARM_CLR, MON_SPEED, COUNTS_PER_REV)

CPR = COUNTS_PER_REV          # 131072 counts / 馬達一圈
MAX_RPM_SOFT = 3000           # 本程式允許的最高轉速（另外也不超過驅動器 PA23）
TOL_MM = 0.02                 # 定位容許誤差
MIN_TOL_COUNTS = 100
MAX_CORRECTIONS = 2           # 停好後最多修正幾次
MIN_CREEP_RPM = 20            # 實測：低於約 15 rpm 馬達跟不上命令（命令 9 rpm 實際只有 1.6 rpm）
CREEP_MAX_RPM = 40            # 接近目標時的低速上限
STAGE_RATIO = 6               # 巡航/低速 轉速比超過這個就插入中速段
TIMING_JITTER_S = 0.008       # 實測停止時序誤差約 ±7 ms（9600 bps）
RAMP_K_INIT = 0.75            # 實際加減速率 ÷ PA40/41 標稱值。實測約 0.80；還沒量到前先用偏慢的值（較安全）
RAMP_K_MIN, RAMP_K_MAX = 0.4, 1.05
LAG_INIT = 0.035              # 命令延遲。實測約 25 ms；還沒量到前先用偏長的值（估長只會慢，估短會衝過頭）
LAG_STOP_INIT = 0.025         # 低速時的停止延遲。實測約 25 ms（估錯只差零點零幾 mm，第一次就會修正）
LAG_MIN, LAG_MAX = 0.005, 0.3
LAG_MARGIN = 0.1              # 高速減速時延遲多估 10%
RATE_MARGIN = 0.05            # 規劃減速距離時，減速率少估 5%
STALL_S = 0.5                 # 有命令卻幾乎沒動超過這麼久 → 判定卡住
STALL_COUNTS = 30
IDLE_POLL_S = 0.2
PROBE_RPM = 60                # 連線後第一次移動先用這個轉速確認轉向
COMM_TIMEOUT = 0.15           # 序列埠逾時
MIN_SPAN_MM = 0.5             # A、B 點至少要相距多少

MOTION_CMDS = {"step", "goto", "cycle"}

PROGRAM_VERSION = "2026-12-18b"   # 改了什麼見「修改紀錄.md」
RECORD_NAME = "參數變更紀錄.csv"
DRIVE_SNAPSHOT = "drive_params_last.csv"      # 上次連線時讀到的驅動器參數（下次比對用）
DRIVE_BACKUP = "PS100_params_backup.csv"      # 2026-12-16 的參數備份（第一次比對的基準）
RUNTIME_PA = {PA_SPEED1, PA_ALARM_CLR}   # 運轉中本來就會變的（速度命令、清除警報），不列入變更紀錄
PA_NAMES = {4: "控制方式", 5: "速度比例增益", 6: "速度積分時間常數", 22: "速度指令來源", 23: "最高速度",
            24: "速度命令", 40: "加速時間", 41: "減速時間", 44: "方向", 53: "伺服使能",
            61: "清除警報", 71: "站號", 72: "鮑率", 73: "通訊格式"}


def pa_label(n):
    return f"PA{n} {PA_NAMES[n]}" if n in PA_NAMES else f"PA{n}"


def load_pa_csv(path):
    """讀參數檔（param,value；param 寫成 PA-n），讀不到回傳 None"""
    try:
        with open(path, encoding="utf-8-sig", newline="") as f:
            out = {}
            for row in csv.reader(f):
                name = row[0].strip().upper() if row else ""
                if len(row) >= 2 and name.startswith("PA") and name[2:].lstrip("-").isdigit():
                    out[int(name[2:].lstrip("-"))] = int(row[1])
            return out or None
    except (OSError, ValueError):
        return None


def save_pa_csv(path, vals):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["param", "value"])
        for n in sorted(vals):
            w.writerow([f"PA-{n}", vals[n]])
    os.replace(tmp, path)


class ChangeRecord:
    """參數變更紀錄（CSV，Excel 可直接開）。檔案被 Excel 開著寫不進去時先留著，下次再補寫"""
    HEADER = ["時間", "類別", "項目", "舊值", "新值", "說明"]

    def __init__(self, path):
        self.path = path
        self.lock = threading.Lock()
        self.pending = []

    def exists(self):
        return os.path.exists(self.path)

    def add(self, rows):
        """rows: [(類別, 項目, 舊值, 新值, 說明)]，成功回傳 None，失敗回傳錯誤訊息"""
        t = time.strftime("%Y-%m-%d %H:%M:%S")
        with self.lock:
            self.pending += [[t, *r] for r in rows]
            if not self.pending:
                return None
            try:
                os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
                new = not os.path.exists(self.path)
                with open(self.path, "a", encoding="utf-8-sig" if new else "utf-8", newline="") as f:
                    w = csv.writer(f)
                    if new:
                        w.writerow(self.HEADER)
                    w.writerows(self.pending)
                self.pending = []
                return None
            except OSError as e:
                return f"參數變更紀錄寫不進去（{os.path.basename(self.path)} 是不是被 Excel 開著？），下次再補寫：{e}"


class RealClock:
    now = staticmethod(time.perf_counter)
    sleep = staticmethod(time.sleep)


class Aborted(Exception):
    pass


class MoveError(Exception):
    pass


class CommLost(Exception):
    pass


class PlanError(Exception):
    pass


# ======================================================================
# 機構換算
# ======================================================================
class Geo:
    """機構換算快照。raw = 編碼器 counts；軸座標 mm = 方向 × (raw − 0 點) ÷ (counts/mm)"""

    def __init__(self, lead_mm, ratio, invert, zero_raw):
        if not lead_mm > 0:
            raise ValueError("螺桿導程必須大於 0")
        if not ratio > 0:
            raise ValueError("皮帶輪比必須大於 0")
        self.lead = lead_mm
        self.ratio = ratio
        self.dir = -1 if invert else 1
        self.zero = zero_raw or 0
        self.mm_per_rev = lead_mm / ratio          # 馬達一圈走幾 mm
        self.cpm = CPR / self.mm_per_rev           # counts / mm
        # 導程很大時，最低穩定轉速 × 停止時序誤差 就超過 TOL_MM，容許值放寬到做得到的程度
        self.tol = max(MIN_TOL_COUNTS, int(TOL_MM * self.cpm),
                       int(MIN_CREEP_RPM * CPR / 60.0 * TIMING_JITTER_S * 0.6))

    def mm(self, raw):
        return self.dir * (raw - self.zero) / self.cpm

    def raw(self, mm):
        return int(round(self.zero + self.dir * mm * self.cpm))

    def dmm(self, counts):
        """raw 位移量 → 軸 mm 位移量"""
        return self.dir * counts / self.cpm

    def rpm_to_mms(self, rpm):
        return self.dir * rpm * self.mm_per_rev / 60.0

    def bounds(self, a_raw, b_raw):
        """A = ＋ 端、B = − 端 → raw 的 (下限, 上限)，None = 沒設"""
        return (b_raw, a_raw) if self.dir > 0 else (a_raw, b_raw)


def plan_step(geo, cur, delta, lo, hi, cap_mm):
    """單步移動的目標（raw）。超過前方極限就只走到極限；前方沒設極限時單步不能超過 cap_mm"""
    s = 1 if delta > 0 else -1
    ahead = hi if s > 0 else lo
    name = "A 點" if s * geo.dir > 0 else "B 點"
    if ahead is None and cap_mm is not None and abs(delta) > cap_mm * geo.cpm + 1:
        raise PlanError(f"這個方向還沒設 {name}，單步不能超過 {cap_mm:g} mm"
                        "（可在「未設極限時單步上限」修改）")
    target = cur + delta
    if ahead is not None and (target - ahead) * s > 0:
        if (ahead - cur) * s <= geo.tol:
            raise PlanError(f"已在 {name}（軟體極限），不能再往這個方向移動")
        return ahead, f"會超過 {name}，只移動到 {name}"
    return target, None


# ======================================================================
# 通訊
# ======================================================================
class SerialLink:
    """真實驅動器。寫入時檢查回應是否為原封不動的回音（Modbus 06 的正常回應）"""

    def __init__(self, port, baud=9600, fmt="8N2", slave=1):
        import serial
        self._serial_exc = (serial.SerialException, OSError)
        self.dev = PS100(port, baud, fmt, slave, timeout=COMM_TIMEOUT)   # 正常回應約 30 ms

    def read(self, addr, count=1):
        try:
            return self.dev.read(addr, count)
        except self._serial_exc as e:
            raise ModbusError(f"序列埠錯誤：{e}")

    def write(self, addr, value):
        pdu = struct.pack(">BHH", 0x06, addr, value & 0xFFFF)
        try:
            resp = self.dev._xfer(pdu, 8)
        except self._serial_exc as e:
            raise ModbusError(f"序列埠錯誤：{e}")
        if resp[1:6] != pdu:
            raise ModbusError(f"寫入回應內容不符：{resp.hex(' ')}")

    def close(self):
        try:
            self.dev.close()
        except Exception:
            pass


# ======================================================================
# 定點移動（全部用 raw counts）
# ======================================================================
class Ramp:
    """驅動器內部速度斜坡的模型（轉速絕對值 rpm）：命令在「送出時間 + 延遲」生效，之後以固定斜率趨向命令值。
    實機量測：PS100 的實際加減速率約為 PA40/PA41 標稱值的 0.8 倍；回報的轉速約 0.17 秒才更新一次，
    不能拿來控制，所以控制只靠這個模型 + 位置"""

    def __init__(self, acc_rate, dec_rate, v0=0.0):
        self.acc, self.dec = acc_rate, dec_rate
        self.segs = [(-1e18, float(v0), float(v0))]      # (生效時間, 當時轉速, 目標轉速)

    def at(self, t):
        for t0, v0, vt in reversed(self.segs):
            if t >= t0:
                break
        dt = max(0.0, t - t0)
        return min(vt, v0 + self.acc * dt) if vt >= v0 else max(vt, v0 - self.dec * dt)

    def set(self, t_eff, target):
        v0 = self.at(t_eff)
        self.segs = [g for g in self.segs if g[0] < t_eff][-2:] + [(t_eff, v0, float(target))]


class Motion:
    def __init__(self, link, clock=RealClock, abort=None, on_sample=None):
        self.link = link
        self.clock = clock
        self.abort = abort if abort is not None else threading.Event()
        self.on_sample = on_sample
        # 驅動器特性：每次移動自動量測修正（存進設定檔，下次連線沿用）
        self.k = RAMP_K_INIT        # 實際加減速率 ÷ PA40/PA41 標稱值
        self.lag = LAG_INIT         # 送出速度命令 → 斜坡開始的延遲
        self.lag_stop = LAG_STOP_INIT   # 低速時送停止 → 停下的等效延遲
        self.n_fit = 0              # 量過幾次加速斜坡
        self._k_now = self.k        # 這次移動規劃用的值（量到新值後取較保守的一邊）
        self._lag_now = self.lag
        self.dir_ok = False         # 這次連線已確認過轉向（之後起步不必先低速試探）
        self.period = 0.03          # 讀一次位置的時間，自動更新
        self.acc_ms = 100           # PA40
        self.dec_ms = 100           # PA41
        self.tol = 262
        self.trace = None           # 設成 list 就會記錄每次取樣（除錯用）

    # --- 學到的驅動器特性 ---
    def learned(self):
        return {"k": round(self.k, 4), "lag": round(self.lag, 4),
                "lag_stop": round(self.lag_stop, 4), "n": self.n_fit}

    def load_learned(self, d):
        try:
            k, lag, ls, n = float(d["k"]), float(d["lag"]), float(d["lag_stop"]), int(d.get("n", 1))
        except (TypeError, KeyError, ValueError, AttributeError):
            return False
        if RAMP_K_MIN <= k <= RAMP_K_MAX and LAG_MIN <= lag <= LAG_MAX and LAG_MIN <= ls <= LAG_MAX:
            self.k, self.lag, self.lag_stop, self.n_fit = k, lag, ls, n
            self._k_now, self._lag_now = k, lag
            return True
        return False

    @property
    def acc_rate(self):
        """規劃用的加速率 rpm/s"""
        return 1e6 / self.acc_ms * self._k_now

    @property
    def dec_rate(self):
        return 1e6 / self.dec_ms * self._k_now

    @staticmethod
    def cps(rpm):
        return rpm * CPR / 60.0

    def brake(self, v1, v2):
        """從 v1 減速到 v2 rpm 會走的 counts（規劃用，減速率少估一點比較安全）"""
        if v1 <= v2:
            return 0.0
        t = (v1 - v2) / (self.dec_rate * (1 - RATE_MARGIN))
        return (self.cps(v1) + self.cps(v2)) / 2.0 * t

    # --- 通訊 ---
    def sample(self, tries=3):
        """讀 (位置, 轉速讀值, 取樣時間)。轉速讀值更新很慢，只供顯示"""
        last = None
        for _ in range(tries):
            t0 = self.clock.now()
            try:
                v = self.link.read(MON_SPEED, 3)
            except ModbusError as e:
                last = e
                continue
            t1 = self.clock.now()
            self.period = 0.8 * self.period + 0.2 * (t1 - t0)
            pos = (v[2] << 16) | (v[1] & 0xFFFF)
            ts = t0 + 0.45 * (t1 - t0)
            if self.trace is not None:
                self.trace.append((ts, "sample", pos, v[0], None))
            if self.on_sample:
                self.on_sample(pos, v[0])
            return pos, v[0], ts
        raise CommLost(f"讀取位置失敗：{last}")

    def command(self, rpm, tries=3):
        """寫速度命令 PA24，回傳送出前的時間"""
        last = None
        for _ in range(tries):
            t = self.clock.now()
            try:
                self.link.write(PA_SPEED1, int(rpm))
                return t
            except ModbusError as e:
                last = e
        raise CommLost(f"寫入速度命令失敗：{last}")

    def safe_stop(self, tries=10):
        """速度命令歸 0 並讀回確認，成功回傳 True"""
        for _ in range(tries):
            try:
                self.link.write(PA_SPEED1, 0)
                if self.link.read(PA_SPEED1, 1)[0] == 0:
                    return True
            except ModbusError:
                self.clock.sleep(0.05)
        return False

    def _sleep_until(self, t):
        d = t - self.clock.now()
        if d > 0:
            self.clock.sleep(min(d, 0.2))

    def trace_event(self, name, pos, spd, cmd, t=None):
        if self.trace is not None:
            self.trace.append((self.clock.now() if t is None else t, name, pos, spd, cmd))

    # --- 移動 ---
    def move_to(self, target, rpm, lo=None, hi=None):
        """移動到 raw 位置 target，回傳 (起點, 終點, 修正次數)。出錯時先停止再丟例外"""
        try:
            start, _, _ = self.sample()
            final, n = start, 0
            s0 = 1 if target >= start else -1
            dist0 = abs(target - start)
            if dist0 > self.tol:
                final = self._near(target, start, 1 if target >= start else -1, rpm, lo, hi)
            while abs(target - final) > self.tol and n < MAX_CORRECTIONS:
                if self.abort.is_set():
                    raise Aborted()
                n += 1
                final = self._correct(target, final, s0, dist0, rpm, lo, hi)
            return start, final, n
        except (Aborted, MoveError):
            self.safe_stop()
            raise
        except CommLost as e:
            ok = self.safe_stop()
            raise CommLost(f"{e}。" + ("已送出停止命令。" if ok else
                                       "停止命令也送不出去！馬達可能還在轉，請立即按急停或斷電！"))

    def _correct(self, target, cur, s0, dist0, rpm, lo, hi):
        """修正：盡量用和原本同一個方向進場"""
        return self._near(target, cur, s0, rpm, lo, hi)

    def _near(self, target, cur, s0, rpm, lo, hi):
        """距離太短、低速段來不及穩定時：先退一小段（從 s0 方向的後方），再用 s0 方向進場。
        退的位置超出 A/B 時，改從另一側進場"""
        dmin = self._min_dist(rpm)
        d = (target - cur) * s0
        if d >= dmin:
            return self._approach(target, rpm, lo, hi)
        for side in (s0, -s0):
            p = target - side * int(1.5 * dmin)
            if (lo is None or p >= lo) and (hi is None or p <= hi):
                if abs(p - cur) > self.tol:
                    self.trace_event(f"back-off {(p - cur) / CPR:+.3f} rev", cur, 0, None)
                    cur = self._approach(p, rpm, lo, hi)
                if (target - cur) * side >= 0.5 * dmin:
                    return self._approach(target, rpm, lo, hi)
        return self._approach(target, rpm, lo, hi)

    def _creep_rpm(self, v_rpm):
        """最後低速段的轉速：越慢越準，但實測低於約 15 rpm 馬達跟不上命令"""
        by_tol = self.tol / TIMING_JITTER_S * 60.0 / CPR      # 時序抖動造成的誤差 ≈ 容許值
        return max(1, int(min(v_rpm, max(MIN_CREEP_RPM, min(CREEP_MAX_RPM, by_tol)))))

    def _min_dist(self, v_rpm):
        """從靜止起步、還來得及看一次位置再決定何時停的最短距離（更短就先退一段再進場）"""
        c = self._creep_rpm(v_rpm)
        return self.cps(c) * (self.lag_stop + 2 * self.period) + self.brake(c, 0)

    def _hold(self):
        """每一段至少要跑多久：速度穩定後至少取樣一次，下一次換段才算得準"""
        return max(0.05, 2 * self.period + 0.01)

    @staticmethod
    def _stages(cruise, creep):
        if cruise <= creep:
            return [creep]
        if cruise > STAGE_RATIO * creep:
            return [cruise, int(round(math.sqrt(cruise * creep))), creep]
        return [cruise, creep]

    def _lag_hi(self):
        """高速段換段用的延遲（加一點安全餘量：延遲估太短會衝過頭）"""
        return self._lag_now * (1 + LAG_MARGIN)

    def _zones(self, S):
        """Z[i]：剩餘距離 ≤ Z[i] 時從 S[i] 換到下一段（最後一段 = 送停止）"""
        k = len(S) - 1
        hold = self._hold()
        Z = [0.0] * len(S)
        Z[k] = self.cps(S[k]) * self.lag_stop + self.brake(S[k], 0)
        for i in range(k - 1, -1, -1):
            Z[i] = (Z[i + 1] + self.cps(S[i + 1]) * hold
                    + self.cps(S[i]) * (self._lag_hi() + TIMING_JITTER_S) + self.brake(S[i], S[i + 1]))
        return Z

    def _plan(self, dist, v_rpm, creep):
        """各段轉速與換段距離。距離短到來不及反應時，降低巡航轉速"""
        v = v_rpm
        while True:
            S = self._stages(v, creep)
            Z = self._zones(S)
            if len(S) == 1 or dist > Z[0] + self.cps(v) * 3 * self.period:
                return S, Z
            v = max(creep, int(v * 0.8))

    def _time_to_zone(self, rem, ts, vfun, horizon, rest, lg, nxt):
        """依速度模型 vfun(絕對時間) 往前推算：從取樣時刻 ts 起，幾秒後送出命令剛好來得及？
        送出後還有 lg 秒延遲照原本的速度走，之後從當時的速度減到 nxt，再加上後面各段要走的 rest。
        horizon 內都還不必送 → None；已經晚了 → 0"""
        dt = 0.001
        n = int(horizon / dt) + 1
        nl = max(1, int(round(lg / dt)))
        v = [vfun(ts + j * dt) for j in range(n + nl + 1)]
        D = [0.0]
        for j in range(n + nl):
            D.append(D[-1] + self.cps((v[j] + v[j + 1]) / 2) * dt)
        for j in range(n):
            if rem - D[j] <= rest + (D[j + nl] - D[j]) + self.brake(v[j + nl], nxt):
                return j * dt
        return None

    def _time_budget(self, dist, S):
        t = dist / self.cps(S[0]) + 2 * S[0] / self.acc_rate + self._lag_now + 0.2
        for i in range(1, len(S)):
            t += self._hold() + self.cps(S[i - 1]) * (self._lag_now + 2 * self.period) / self.cps(S[i])
        return 1.5 * t + 2.0

    def _fit_ramp(self, t_c, v0, c, pts):
        """加速段的位置取樣 → (實際加速率 rpm/s, 斜坡開始時間 − 命令時間)；資料不夠回傳 None"""
        if c - v0 < 300:
            return None
        lo_v, hi_v = v0 + 0.12 * (c - v0), c - 0.12 * (c - v0)
        vel = []
        for (ta, pa), (tb, pb) in zip(pts, pts[1:]):
            if tb - ta > 1e-3:
                v = abs(pb - pa) / (tb - ta) * 60.0 / CPR
                if lo_v < v < hi_v:
                    vel.append(((ta + tb) / 2, v))
        if len(vel) < 3:
            return None
        n = len(vel)
        mt = sum(t for t, _ in vel) / n
        mv = sum(v for _, v in vel) / n
        sxx = sum((t - mt) ** 2 for t, _ in vel)
        if sxx <= 0:
            return None
        slope = sum((t - mt) * (v - mv) for t, v in vel) / sxx
        if slope <= 0:
            return None
        return slope, mt + (v0 - mv) / slope - t_c

    def _approach(self, target, v_rpm, lo, hi):
        clk = self.clock
        pos, spd, ts = self.sample()
        d0 = target - pos
        if d0 == 0:
            return pos
        s = 1 if d0 > 0 else -1
        dist = abs(d0)
        self._k_now, self._lag_now = self.k, self.lag
        creep = self._creep_rpm(v_rpm)
        S, Z = self._plan(dist, v_rpm, creep)
        k = len(S) - 1
        fit_res = None

        def commit_fit():
            """這次加速量到的斜率、延遲併入長期估計（變慢／變長時立刻採用大部分）"""
            if fit_res:
                k_obs, lag_obs = fit_res
                self.k += (0.7 if k_obs < self.k else 0.4) * (k_obs - self.k)
                self.lag += (0.7 if lag_obs > self.lag else 0.4) * (lag_obs - self.lag)
                self.n_fit += 1
                self.trace_event(f"learn k {self.k:.3f} lag {self.lag * 1000:.1f}ms", pos, 0, None)

        def zone_est(i, v):
            """粗估第 i 段的換段距離（通訊失敗時用）"""
            return Z[i] + self.brake(v, S[i])

        self.trace_event("plan " + "/".join(map(str, S)) + " rpm", pos, spd, None, ts)
        stage = 0
        probing = (not self.dir_ok) and S[0] > PROBE_RPM    # 這次連線第一次移動：先低速確認轉向
        cmd = PROBE_RPM if probing else S[0]
        t_cmd = self.command(s * cmd)
        self.trace_event("probe" if probing else "start", pos, spd, s * cmd, t_cmd)
        ramp = Ramp(self.acc_rate, self.dec_rate)
        ramp.set(t_cmd + self.lag, cmd)
        settle_at = t_cmd + self.lag + cmd / ramp.acc + self.period
        fit = None if probing else (t_cmd, 0.0, float(cmd), [(ts, pos)])   # 加速段資料：量測斜率和延遲
        t_begin = t_cmd
        timeout = self._time_budget(dist, S)
        runaway = max(3000, 2 * self.tol)
        guard = max(3000, 5 * self.tol)
        start = prog_pos = pos
        prog_t = t_cmd
        ahead = hi if s > 0 else lo
        rem, misses, learn = dist, 0, False
        seen, low, back = False, 0, 0            # 突然停住／反轉偵測
        prev_pos, prev_ts = pos, ts
        hist = [(ts, pos)]
        first = True

        while True:
            if self.abort.is_set():
                raise Aborted()
            if first:
                # 剛送出起步命令：先用起步前的位置判斷，很短的行程在第一次取樣前就要送停止
                first = False
                now = clk.now()
            else:
                try:
                    pos, spd, ts = self.sample(tries=1)
                    misses = 0
                except CommLost:
                    # 讀不到位置：離換段點還很遠才再試一次，否則直接停（由 move_to 送停止）
                    misses += 1
                    v_w = max(cmd, ramp.at(clk.now()))
                    rem_est = rem - self.cps(v_w) * (clk.now() - prev_ts)
                    if misses >= 2 or rem_est - self.cps(v_w) * (COMM_TIMEOUT + 2 * self.period) <= zone_est(stage, v_w):
                        raise
                    continue
                now = clk.now()
                rem = (target - pos) * s
                step_cnt = (pos - prev_pos) * s                        # 和上一次取樣比，往目標方向走了多少
                v_pos = abs(pos - prev_pos) / max(1e-3, ts - prev_ts) * 60.0 / CPR
                v_mid = ramp.at((ts + prev_ts) / 2)                    # 模型在這段時間中點的轉速
                prev_ts_old = prev_ts
                prev_pos, prev_ts = pos, ts
                hist.append((ts, pos))
                del hist[:-4]
                if fit is not None:
                    fit[3].append((ts, pos))

                # ---- 保護（全部用位置判斷）----
                back = back + 1 if step_cnt < -STALL_COUNTS else 0
                if rem > dist + runaway or back >= 2:
                    raise MoveError("方向異常：馬達往命令的反方向轉，已停止。請檢查驅動器方向參數 (PA44)。")
                if ahead is not None and (pos - ahead) * s > guard:
                    raise MoveError("超出軟體極限，已緊急停止。")
                if now - t_begin > timeout:
                    raise MoveError(f"移動逾時（超過 {timeout:.1f} 秒），已停止。")
                if abs(pos - prog_pos) > STALL_COUNTS:
                    prog_pos, prog_t = pos, now
                elif now - prog_t > STALL_S:
                    raise MoveError("馬達沒有在動（撞到機構端點、卡住，或伺服沒有 ON），已停止。")
                # 突然停住：只在模型轉速已穩定在命令值時判斷（加減速中模型和實際可能差很多）
                flat = prev_ts_old >= settle_at - self.period and abs(v_mid - cmd) <= 0.02 * cmd + 1
                if flat and cmd >= 30 and v_pos >= 0.6 * cmd:
                    seen = True
                if seen and flat and cmd >= 30 and v_pos < 0.3 * cmd:
                    low += 1
                    if low >= 2:
                        raise MoveError("馬達突然停住（撞到機構端點或卡住？），已停止。")
                else:
                    low = 0

                # ---- 加速中：用位置量測實際加速率與延遲 → 這次移動立刻改用量到的模型，規劃取保守的一邊 ----
                if fit is not None and stage == 0:
                    res = self._fit_ramp(*fit)
                    if res:
                        rate, lag_obs = res
                        k_obs = rate / (1e6 / self.acc_ms)
                        if RAMP_K_MIN <= k_obs <= RAMP_K_MAX and LAG_MIN <= lag_obs <= LAG_MAX:
                            fit_res = (k_obs, lag_obs)
                            if len(fit[3]) >= 6:             # 點數夠了就用這次量到的值（量測離散約 ±2%）
                                self._k_now, self._lag_now = k_obs, lag_obs
                            else:
                                self._k_now, self._lag_now = min(self.k, k_obs), max(self.lag, lag_obs)
                            ramp = Ramp(rate, rate * self.acc_ms / self.dec_ms, fit[1])
                            ramp.set(fit[0] + lag_obs, fit[2])
                            settle_at = fit[0] + lag_obs + (fit[2] - fit[1]) / rate + self.period
                            Z = self._zones(S)
                    if ts > settle_at + 0.02:            # 加速完成 → 併入長期估計
                        if fit_res:
                            self.trace_event(f"fit rate {fit_res[0] * 1e6 / self.acc_ms:.0f} "
                                             f"lag {fit_res[1] * 1000:.1f}ms", pos, spd, None, ts)
                        commit_fit()
                        fit = None

            # ---- 換段／停止 ----
            steady = (not probing) and now >= settle_at
            v_e = ramp.at(ts)
            vfun = ramp.at
            if len(hist) >= 3:
                # 位置算出的速度（外推到取樣時刻）明顯比模型快 → 驅動器沒跟上斜坡，用它才安全
                (ta, pa), (tb, pb) = hist[-3], hist[-1]
                v_win = abs(pb - pa) / max(1e-3, tb - ta) * 60.0 / CPR
                v_ext = v_win + v_e - ramp.at((ta + tb) / 2)
                if v_ext > v_e * 1.05 + 20:
                    v_e = v_ext
                    steady = False
                    vfun = (lambda t, v0=v_e, t0=ts, c=cmd, a=ramp.acc, d=ramp.dec:
                            min(c, v0 + a * (t - t0)) if v0 < c else max(c, v0 - d * (t - t0)))
            horizon = max(0.0, now - ts) + 1.5 * self.period          # 從取樣時刻到下一次取樣
            if rem <= 0 or (v_e > cmd + 2 and rem <= self.brake(v_e, cmd)):
                t_stop = self.command(0)             # 已經過頭／照目前減速一定衝過頭 → 直接停
                self.trace_event(f"overrun-stop (v_est {v_e:.0f})", pos, spd, 0, t_stop)
                break
            if stage < k:
                nxt, lg = S[stage + 1], self._lag_hi() + TIMING_JITTER_S
                rest = Z[stage + 1] + self.cps(nxt) * self._hold()
            else:
                nxt, lg, rest = 0, self.lag_stop, 0.0
            # 依速度模型算出：下次取樣前是否就該送換段／停止命令？該在哪一刻送？
            t_hit = self._time_to_zone(rem, ts, vfun, horizon, rest, lg, nxt)
            act = t_hit is not None
            wait_until = ts + t_hit if act else None
            why = "now" if act and wait_until <= clk.now() else "timed"
            if act:
                if wait_until is not None:
                    self._sleep_until(wait_until)
                if stage == k:
                    t_stop = self.command(0)
                    # 停止前低速段是否真的穩定在命令轉速（用位置確認）→ 才拿來學停止延遲
                    if steady and len(hist) >= 3 and hist[-3][0] >= settle_at - self.period:
                        (ta, pa), (tb, pb) = hist[-3], hist[-1]
                        v_win = abs(pb - pa) / max(1e-3, tb - ta) * 60.0 / CPR
                        learn = abs(v_win - cmd) <= 0.15 * cmd
                    self.trace_event(f"stop ({why})", pos, spd, 0, t_stop)
                    break
                if fit is not None:                  # 還在加速就要減速（短行程）→ 用目前量到的併入
                    commit_fit()
                    fit = None
                prev = v_e
                stage += 1
                cmd = S[stage]
                seen = False
                try:
                    t_cmd = self.command(s * cmd, tries=1)
                except CommLost:                     # 降速命令送不出去 → 直接停，之後再修正
                    t_stop = self.command(0)
                    break
                ramp.set(t_cmd + (fit_res[1] if fit_res else self.lag), cmd)
                self.trace_event(f"stage{stage} ({why} v_est {v_e:.0f})", pos, spd, s * cmd, t_cmd)
                settle_at = t_cmd + self.lag + max(0.0, prev - cmd) / ramp.dec + self.period
            elif probing and (pos - start) * s > 300:
                probing, seen = False, False         # 轉向確認 OK → 加到巡航速度
                self.dir_ok = True
                cmd = S[stage]
                t_cmd = self.command(s * cmd)
                ramp.set(t_cmd + self.lag, cmd)
                self.trace_event("cruise", pos, spd, s * cmd, t_cmd)
                settle_at = t_cmd + self.lag + (cmd - PROBE_RPM) / ramp.acc + self.period
                fit = (t_cmd, float(PROBE_RPM), float(cmd), [(ts, pos)])

        v_stop = float(cmd) if learn else max(1.0, ramp.at(t_stop))
        pos_at_stop = pos + s * self.cps(v_stop) * (t_stop - ts)
        final = self._settle(t_stop + self.lag_stop + v_stop / ramp.dec)
        if learn:      # 用實際滑行量修正停止延遲
            obs = ((final - pos_at_stop) * s - self.brake(v_stop, 0)) / self.cps(v_stop)
            if 0.0 <= obs <= LAG_MAX:
                self.lag_stop = min(LAG_MAX, max(LAG_MIN, 0.7 * self.lag_stop + 0.3 * obs))
                self.trace_event(f"lag_stop {obs * 1000:.1f}ms -> {self.lag_stop * 1000:.1f}ms",
                                 final, 0, None)
        if ahead is not None and (final - ahead) * s > guard:
            raise MoveError("停下的位置超出軟體極限！")
        return final

    def _settle(self, t_quiet):
        """等馬達停穩（只看位置）：預計停下的時間之後，連續兩次取樣位置幾乎不變"""
        t_end = self.clock.now() + 2.0
        prev = None
        while True:
            pos, _, ts = self.sample()
            if prev is not None and prev[0] >= t_quiet - 0.01 and abs(pos - prev[1]) <= 30:
                return pos
            prev = (ts, pos)
            if self.clock.now() > t_end:
                raise MoveError("已送停止命令，但馬達 2 秒後仍在移動！")


# ======================================================================
# 背景執行緒：獨佔序列埠，處理命令、待命時監看
# ======================================================================
class Controller:
    def __init__(self, make_link, clock=RealClock, log_dir=None, learned=None,
                 record=None, snap_path=None, baseline_path=None):
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.make_link = make_link
        self.record = record            # ChangeRecord：驅動器參數有變就記下來
        self.snap_path = snap_path
        self.baseline_path = baseline_path
        self.learned = learned          # 上次量到的驅動器特性（加減速率、延遲）
        self.log_dir = log_dir          # 每次移動的取樣紀錄寫到這裡（None = 不記錄）
        self._move_no = 0
        self.clock = clock
        self.q = queue.Queue()
        self.events = queue.Queue()
        self.abort = threading.Event()
        self.lock = threading.Lock()
        self.st = {"connected": False, "pos": None, "rpm": 0, "busy": False, "servo": None,
                   "mode_ok": None, "max_rpm": MAX_RPM_SOFT, "task": "", "comm_ok": True}
        self.link = None
        self.motion = None
        self.stop_ok = True
        self._running = True
        self._poll_n = 0
        self._quiet_until = 0.0

    # --- 給 UI 用 ---
    def snapshot(self):
        with self.lock:
            return dict(self.st)

    def post(self, *cmd):
        if cmd[0] in MOTION_CMDS:
            self._set(busy=True)
        self.q.put(cmd)

    def request_stop(self):
        self.abort.set()
        self.q.put(("stop",))

    def shutdown(self, timeout=6.0):
        self.abort.set()
        self.q.put(("quit",))
        self.thread.join(timeout)
        return self.stop_ok and not self.thread.is_alive()

    # --- 內部 ---
    def _set(self, **kw):
        with self.lock:
            self.st.update(kw)

    def log(self, text, level="info"):
        self.events.put(("log", level, text))

    def _rd(self, n):
        last = None
        for _ in range(3):
            try:
                return self.link.read(n, 1)[0]
            except ModbusError as e:
                last = e
        raise last

    def _set_pa(self, n, value, why=None):
        """寫參數並讀回確認。給了 why 就記進參數變更紀錄"""
        old = self._rd(n) if why else None
        self.link.write(n, value)
        got = self._rd(n)
        if got != value:
            raise ModbusError(f"PA{n} 寫入 {value} 但讀回 {got}")
        if why and old != value:
            self._record([("驅動器", pa_label(n), old, value, f"本程式寫入（{why}）")])
            snap = load_pa_csv(self.snap_path) if self.snap_path else None
            if snap is not None:
                snap[n] = value
                try:
                    save_pa_csv(self.snap_path, snap)
                except OSError:
                    pass

    def _record(self, rows):
        if self.record and rows:
            err = self.record.add(rows)
            if err:
                self.log(err, "warn")

    def _read_all_pa(self):
        """讀 PA0~PA127：先試一次讀 16 個，驅動器不接受就一個一個讀"""
        vals = {}
        for base in range(0, 128, 16):
            try:
                v = self.link.read(base, 16)
                if len(v) == 16:
                    vals.update({base + i: x for i, x in enumerate(v)})
                    continue
            except ModbusError:
                pass
            for n in range(base, base + 16):
                try:
                    vals[n] = self._rd(n)
                except ModbusError:
                    pass
        return vals

    def _check_params(self):
        """連線時讀全部參數，和上次連線（第一次則和備份檔）比較，不同的記進參數變更紀錄"""
        if not (self.record and self.snap_path):
            return
        try:
            cur = self._read_all_pa()
        except CommLost:
            return
        if len(cur) < 100:
            self.log(f"讀驅動器參數只讀到 {len(cur)} 個，這次不比對", "warn")
            return
        prev, src = load_pa_csv(self.snap_path), "上次連線"
        if prev is not None:
            src += time.strftime("（%m/%d %H:%M）", time.localtime(os.path.getmtime(self.snap_path)))
        elif self.baseline_path:
            prev = load_pa_csv(self.baseline_path)
            if prev is not None:
                src = (f"備份檔 {os.path.basename(self.baseline_path)}"
                       + time.strftime("（%m/%d %H:%M）", time.localtime(os.path.getmtime(self.baseline_path))))
        rows = []
        if prev is None:
            rows.append(("驅動器", "全部參數", "", f"{len(cur)} 個", f"第一次記錄，存成比對基準 {DRIVE_SNAPSHOT}"))
        else:
            for n in sorted(cur):
                if n not in RUNTIME_PA and n in prev and cur[n] != prev[n]:
                    rows.append(("驅動器", pa_label(n), prev[n], cur[n],
                                 f"連線時發現和{src}不同（在面板、其他程式或之前改的）"))
            if rows:
                shown = "、".join(f"{r[1]} {r[2]}→{r[3]}" for r in rows[:8])
                more = f" 等 {len(rows)} 個" if len(rows) > 8 else ""
                self.log(f"驅動器參數和{src}相比有 {len(rows)} 個不同：{shown}{more}"
                         f"（已記入 {os.path.basename(self.record.path)}）", "warn")
        self._record(rows)
        try:
            save_pa_csv(self.snap_path, cur)
        except OSError as e:
            self.log(f"驅動器參數存檔失敗：{e}", "warn")

    def start(self):
        self.thread.start()

    def is_alive(self):
        return self.thread.is_alive()

    def _loop(self):
        while self._running:
            try:
                cmd = self.q.get(timeout=IDLE_POLL_S)
            except queue.Empty:
                cmd = None
            try:
                if cmd:
                    self._dispatch(cmd)
                elif self.link:
                    self._idle()
            except Exception as e:
                self.log(f"程式錯誤：{e!r}", "error")
                traceback.print_exc()
                if self.motion:
                    self.motion.safe_stop()
                self._set(busy=False, task="")

    def _dispatch(self, cmd):
        name = cmd[0]
        if name == "connect":
            self._connect()
        elif name == "quit":
            self._do_quit()
        elif self.link is None:
            self._set(busy=False)
        elif name == "stop":
            self._do_stop()
        elif name in MOTION_CMDS:
            self._motion(cmd)
        elif name == "servo":
            self._servo(cmd[1])
        elif name == "alarm_clear":
            try:
                self.link.write(PA_ALARM_CLR, 1)
                self.log("已送出清除警報 (PA61=1)")
            except ModbusError as e:
                self.log(f"清除警報失敗：{e}", "error")
        elif name == "speed_mode":
            try:
                self.motion.safe_stop()
                self._set_pa(PA_SPEED_SRC, 1, why="設為 485 速度模式")
                self._set_pa(PA_MODE, 1, why="設為 485 速度模式")
                self.log("已寫入 PA24=0、PA22=1、PA4=1。請把驅動器斷電重開，再重新連線。", "warn")
            except ModbusError as e:
                self.log(f"設定速度模式失敗：{e}", "error")

    def _connect(self):
        try:
            self.link = self.make_link()
        except Exception as e:
            self.link = None
            self.log(f"連線失敗：{e}", "error")
            self.events.put(("conn_failed",))
            return
        m = self.motion = Motion(self.link, self.clock, self.abort,
                                 on_sample=lambda p, r: self._set(pos=p, rpm=r))
        try:
            pa = {n: self._rd(n) for n in (PA_MODE, PA_SPEED_SRC, PA_MAX_SPEED, PA_SPEED1,
                                           PA_ACC, PA_DEC, PA_SERVO_EN)}
            if pa[PA_SPEED1] != 0:
                if not m.safe_stop():
                    raise ModbusError("無法把速度命令 PA24 歸 0")
                self.log(f"連線時速度命令 PA24 = {pa[PA_SPEED1]}，已先歸 0", "warn")
            m.acc_ms, m.dec_ms = max(1, pa[PA_ACC]), max(1, pa[PA_DEC])
            if self.learned and m.load_learned(self.learned):
                note = (f"沿用上次量到的驅動器特性：實際加減速率 = 標稱 × {m.k:.2f}、"
                        f"命令延遲 {m.lag * 1000:.0f} ms、停止延遲 {m.lag_stop * 1000:.0f} ms")
            else:
                note = "還沒量過驅動器特性，前幾次移動會用保守的估計，邊走邊量"
            self._set(learn=m.learned())
            mode_ok = pa[PA_MODE] == 1 and pa[PA_SPEED_SRC] == 1
            servo = pa[PA_SERVO_EN] == 1
            pos, rpm, _ = m.sample()
            self._set(connected=True, mode_ok=mode_ok, servo=servo, pos=pos, rpm=rpm, comm_ok=True,
                      max_rpm=max(1, min(MAX_RPM_SOFT, pa[PA_MAX_SPEED])))
            self.log(f"已連線。加/減速 PA40/PA41 = {m.acc_ms}/{m.dec_ms} ms，"
                     f"最高速 PA23 = {pa[PA_MAX_SPEED]} rpm。{note}")
            if not mode_ok:
                self.log(f"驅動器不是 485 速度模式 (PA4={pa[PA_MODE]}、PA22={pa[PA_SPEED_SRC]})，"
                         "請按「設為 485 速度模式」後斷電重開。", "error")
            if not servo:
                self.log("伺服目前是 OFF (PA53=0)，要移動請先按「伺服 ON」。", "warn")
            self.events.put(("connected", pos))
            try:
                self._check_params()
            except Exception as e:          # 記錄失敗不影響操作
                self.log(f"比對驅動器參數失敗：{e!r}", "warn")
        except (ModbusError, CommLost) as e:
            self.log(f"驅動器沒有回應：{e}", "error")
            self.link.close()
            self.link = self.motion = None
            self.events.put(("conn_failed",))

    def _do_quit(self):
        if self.link:
            self.stop_ok = self.motion.safe_stop()
            self.link.close()
        self.link = self.motion = None
        self._set(connected=False, busy=False)
        self._running = False

    def _do_stop(self):
        ok = self.motion.safe_stop()
        keep = []
        while True:                       # 丟掉還在排隊的移動命令
            try:
                c = self.q.get_nowait()
            except queue.Empty:
                break
            if c[0] not in MOTION_CMDS and c[0] != "stop":
                keep.append(c)
        for c in keep:
            self.q.put(c)
        self.abort.clear()
        self._quiet_until = self.clock.now() + 1.0
        self._set(busy=False, task="")
        if ok:
            self.log("已停止")
        else:
            self.log("停止命令失敗！請立即按急停或斷電！", "error")

    def _servo(self, on):
        try:
            if not self.motion.safe_stop():        # 先確定速度命令是 0
                raise ModbusError("無法把速度命令歸 0")
            self._set_pa(PA_SERVO_EN, 1 if on else 0, why="按「伺服 " + ("ON」" if on else "OFF」"))
            self._set(servo=on)
            self.log("伺服 ON（PA53=1）" if on else "伺服 OFF（PA53=0，改回外部 DI1 使能）")
        except ModbusError as e:
            self.log(f"切換伺服失敗：{e}", "error")

    def _idle(self):
        try:
            pos, rpm, _ = self.motion.sample()
            self._poll_n += 1
            if self._poll_n % 5 == 0:
                cmd = self._rd(PA_SPEED1)
                self._set(servo=self._rd(PA_SERVO_EN) == 1)
                if cmd != 0:
                    self.motion.safe_stop()
                    self.log(f"待命中發現速度命令 PA24 = {cmd}（被其他程式改了？），已歸 0", "warn")
            if abs(rpm) > 5 and self.clock.now() > self._quiet_until:
                self.motion.safe_stop()
                self._quiet_until = self.clock.now() + 2.0
                self.log(f"待命中偵測到馬達在轉（{rpm} rpm），已送停止", "warn")
            if not self.st["comm_ok"]:
                self._set(comm_ok=True)
                self.log("通訊恢復")
        except (CommLost, ModbusError) as e:
            if self.st["comm_ok"]:
                self._set(comm_ok=False)
                self.log(f"通訊中斷：{e}", "error")

    # --- 移動命令 ---
    def _motion(self, cmd):
        name = cmd[0]
        try:
            if self.abort.is_set():       # 停止鍵比這個命令先按
                return
            if not self.st["mode_ok"]:
                self.log("驅動器不是 485 速度模式，不能移動", "error")
                return
            servo = self._rd(PA_SERVO_EN) == 1
            self._set(servo=servo)
            if not servo:
                self.log("伺服沒有 ON，不能移動", "error")
                return
            getattr(self, "_do_" + name)(*cmd[1:])
        except Aborted:
            self.log("已中止移動", "warn")
        except PlanError as e:
            self.log(str(e), "warn")
        except MoveError as e:
            self.log(str(e), "error")
        except CommLost as e:
            self._set(comm_ok=False)
            self.log(str(e), "error")
        except ModbusError as e:
            self.motion.safe_stop()
            self.log(f"通訊錯誤：{e}", "error")
        finally:
            self._quiet_until = self.clock.now() + 1.0
            self._set(busy=False, task="")
            self.events.put(("move_done",))

    def _run_move(self, geo, target, rpm, lo, hi, label):
        self.motion.tol = geo.tol
        t0 = self.clock.now()
        self.motion.trace = [] if self.log_dir else None
        result = "?"
        try:
            start, final, n = self.motion.move_to(target, rpm, lo, hi)
            result = f"final {geo.mm(final):+.4f} mm err {geo.dmm(final - target):+.4f} mm corrections {n}"
        except Exception as e:
            result = f"{type(e).__name__}: {e}"
            raise
        finally:
            self._set(learn=self.motion.learned())
            self._write_trace(geo, target, rpm, lo, hi, label, t0, result)
        err = geo.dmm(final - target)
        text = (f"{label}：實際移動 {geo.dmm(final - start):+.3f} mm → 位置 {geo.mm(final):+.3f} mm，"
                f"誤差 {err:+.3f} mm" + (f"（修正 {n} 次）" if n else "") +
                f"，{self.clock.now() - t0:.1f} 秒")
        self.log(text, "info" if abs(final - target) <= geo.tol else "warn")

    def _write_trace(self, geo, target, rpm, lo, hi, label, t0, result):
        """把這次移動的每次取樣寫進 logs/trace_日期.csv（出錯也寫），失敗不影響運轉"""
        tr, self.motion.trace = self.motion.trace, None
        if not tr or not self.log_dir:
            return
        try:
            os.makedirs(self.log_dir, exist_ok=True)
            path = os.path.join(self.log_dir, time.strftime("trace_%Y%m%d.csv"))
            new = not os.path.exists(path)
            self._move_no += 1
            mid = time.strftime("%H%M%S") + f"-{self._move_no}"
            mm = lambda r: "" if r is None else f"{geo.mm(r):.4f}"
            with open(path, "a", encoding="utf-8-sig" if new else "utf-8", newline="") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(["move", "t_s", "event", "pos_mm", "to_go_mm", "speed_rpm", "cmd_rpm"])
                w.writerow([mid, 0, f"# {label} | target {mm(target)} mm | {rpm} rpm | "
                            f"lo {mm(lo)} hi {mm(hi)} | lead {geo.mm_per_rev:g} mm/rev | "
                            f"PA40/41 {self.motion.acc_ms}/{self.motion.dec_ms} | "
                            f"k {self.motion.k:.3f} lag {self.motion.lag * 1000:.1f} ms "
                            f"lag_stop {self.motion.lag_stop * 1000:.1f} ms | {result}"])
                for (t, name, pos, spd, cmd) in tr:
                    w.writerow([mid, f"{t - t0:.4f}", name, f"{geo.mm(pos):.4f}",
                                f"{geo.dmm(target - pos):.4f}", spd, "" if cmd is None else cmd])
        except OSError:
            pass

    def _do_step(self, delta, rpm, lo, hi, cap_mm, geo):
        self.motion.tol = geo.tol
        cur, _, _ = self.motion.sample()
        target, note = plan_step(geo, cur, delta, lo, hi, cap_mm)
        if note:
            self.log(note, "warn")
        label = f"移動 {geo.dmm(target - cur):+.3f} mm"
        self._set(task=label)
        self._run_move(geo, target, rpm, lo, hi, label)

    def _do_goto(self, target, rpm, lo, hi, geo, name):
        self._set(task=f"前往 {name}")
        self._run_move(geo, target, rpm, lo, hi, f"到 {name}")

    def _do_cycle(self, a, b, n, dwell, rpm, lo, hi, geo):
        for i in range(n):
            for raw, name in ((b, "B 點"), (a, "A 點")):
                self._set(task=f"來回 {i + 1}/{n}：前往 {name}")
                self._run_move(geo, raw, rpm, lo, hi, f"[{i + 1}/{n}] 到 {name}")
                end = self.clock.now() + dwell
                while self.clock.now() < end:
                    if self.abort.is_set():
                        raise Aborted()
                    self.clock.sleep(min(0.05, max(0.0, end - self.clock.now())))
        self.log(f"A↔B 來回 {n} 次完成")


# ======================================================================
# 視窗
# ======================================================================
DEFAULT_CFG = {"port": "COM3", "baud": 9600, "fmt": "8N2", "slave": 1,
               "lead_mm": 10.0, "ratio": 1.0, "invert": False,
               "speed_mm_s": 5.0, "step_mm": 1.0, "cap_mm": 10.0, "cycles": 3, "dwell_s": 0.5,
               "zero_raw": None, "a_raw": None, "b_raw": None, "last_raw": None,
               "drive_learn": None, "drive_learn_rec": None, "program_version": None}

# 參數變更紀錄要追蹤的設定
TRACKED_CFG = (("lead_mm", "螺桿導程 (mm)"), ("ratio", "皮帶輪比"), ("invert", "方向反轉"),
               ("speed_mm_s", "移動速度 (mm/s)"), ("step_mm", "單步距離 (mm)"),
               ("cap_mm", "未設極限時單步上限 (mm)"), ("cycles", "A↔B 來回次數"), ("dwell_s", "停留時間 (s)"),
               ("port", "序列埠"), ("zero_raw", "零點 (raw)"), ("a_raw", "A 點 (raw)"), ("b_raw", "B 點 (raw)"))


def fmt_cfg(v):
    if v is None:
        return "（未設）"
    if isinstance(v, bool):
        return "是" if v else "否"
    if isinstance(v, float):
        return f"{v:g}"
    return str(v)


def fmt_learn(d):
    if not d:
        return "（還沒量）"
    return (f"k {d['k']:.3f}、命令延遲 {d['lag'] * 1000:.1f} ms、"
            f"停止延遲 {d['lag_stop'] * 1000:.1f} ms")


def learn_changed(a, b):
    """自動量到的驅動器特性變化夠大才記錄（每次移動都會微調）"""
    if not a or not b:
        return a != b
    try:
        return (abs(a["k"] - b["k"]) >= 0.03 or abs(a["lag"] - b["lag"]) >= 0.004
                or abs(a["lag_stop"] - b["lag_stop"]) >= 0.004)
    except (KeyError, TypeError):
        return True


def load_cfg(path):
    cfg = dict(DEFAULT_CFG)
    try:
        with open(path, encoding="utf-8") as f:
            cfg.update({k: v for k, v in json.load(f).items() if k in DEFAULT_CFG})
    except (OSError, ValueError):
        pass
    return cfg


def save_cfg(path, cfg):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(cfg, f, ensure_ascii=False, indent=1)
    os.replace(tmp, path)


FONT = ("Microsoft JhengHei", 10)
FONT_B = ("Microsoft JhengHei", 10, "bold")
BLUE, GRAY = "#1565c0", "#9e9e9e"


class App:
    def __init__(self, root, sim=False):
        self.root = root
        self.sim = sim
        name = "actuator_jog_settings_sim.json" if sim else "actuator_jog_settings.json"
        self.cfg_path = os.path.join(HERE, name)
        self.log_dir = os.path.join(HERE, "logs_sim" if sim else "logs")
        self.cfg = load_cfg(self.cfg_path)
        if sim:
            self.record = ChangeRecord(os.path.join(self.log_dir, "參數變更紀錄_sim.csv"))
            self.snap_path = os.path.join(self.log_dir, "drive_params_last_sim.csv")
            self.baseline_path = None
        else:
            self.record = ChangeRecord(os.path.join(HERE, RECORD_NAME))
            self.snap_path = os.path.join(HERE, DRIVE_SNAPSHOT)
            self.baseline_path = os.path.join(HERE, DRIVE_BACKUP)
        self._saved = dict(self.cfg)       # 上次存檔的設定（比對哪些改了）
        self.ctrl = None
        self._cache = {}
        root.title("致動器手動測試" + ("（模擬驅動器）" if sim else ""))
        root.option_add("*Font", FONT)
        self._vars()
        self._build()
        root.bind("<Escape>", lambda e: self.stop())
        root.bind("<space>", lambda e: self.stop())
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.log("就緒，按「連線」開始。" + ("（模擬模式，不會動到真的馬達）" if sim else
                                         "第一次使用請先用小的單步距離確認方向。"))
        self._record_start()
        self.log(f"參數變更會記在 {os.path.relpath(self.record.path, HERE)}")
        root.after(100, self.refresh)

    # ------------------------------------------------------------------ 介面
    def _vars(self):
        c = self.cfg
        self.v_port = tk.StringVar(value="模擬" if self.sim else c["port"])
        self.v_lead = tk.StringVar(value=f"{c['lead_mm']:g}")
        self.v_ratio = tk.StringVar(value=f"{c['ratio']:g}")
        self.v_invert = tk.BooleanVar(value=bool(c["invert"]))
        self.v_speed = tk.StringVar(value=f"{c['speed_mm_s']:g}")
        self.v_step = tk.StringVar(value=f"{c['step_mm']:g}")
        self.v_cap = tk.StringVar(value=f"{c['cap_mm']:g}")
        self.v_cycles = tk.StringVar(value=str(c["cycles"]))
        self.v_dwell = tk.StringVar(value=f"{c['dwell_s']:g}")

    def _build(self):
        r = self.root
        ttk.Style().configure("TLabelframe.Label", font=FONT_B)
        main = ttk.Frame(r, padding=8)
        main.grid(row=0, column=0, sticky="nsew")
        r.columnconfigure(0, weight=1)
        r.rowconfigure(0, weight=1)
        main.columnconfigure(0, weight=1)
        main.columnconfigure(1, weight=1)
        main.rowconfigure(2, weight=1)

        # ---- 連線 ----
        f = ttk.LabelFrame(main, text="連線", padding=6)
        f.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 6))
        ttk.Label(f, text="序列埠").grid(row=0, column=0)
        self.cb_port = ttk.Combobox(f, textvariable=self.v_port, width=8)
        self.cb_port.grid(row=0, column=1, padx=4)
        self.btn_ports = ttk.Button(f, text="重新掃描", command=self.refresh_ports)
        self.btn_ports.grid(row=0, column=2)
        self.btn_conn = ttk.Button(f, text="連線", width=7, command=self.toggle_conn)
        self.btn_conn.grid(row=0, column=3, padx=(8, 4))
        self.lbl_conn = ttk.Label(f, text="未連線", foreground="gray", width=14)
        self.lbl_conn.grid(row=0, column=4, sticky="w")
        self.lbl_servo = ttk.Label(f, text="伺服：--", width=10)
        self.lbl_servo.grid(row=0, column=5, padx=(6, 0))
        self.btn_son = ttk.Button(f, text="伺服 ON", width=8, command=lambda: self.servo(True))
        self.btn_son.grid(row=0, column=6, padx=2)
        self.btn_soff = ttk.Button(f, text="伺服 OFF", width=8, command=lambda: self.servo(False))
        self.btn_soff.grid(row=0, column=7, padx=2)
        self.btn_alarm = ttk.Button(f, text="清除警報", command=self.alarm_clear)
        self.btn_alarm.grid(row=0, column=8, padx=(8, 2))
        self.btn_mode = ttk.Button(f, text="設為 485 速度模式", command=self.speed_mode)
        self.btn_mode.grid(row=0, column=9, padx=2)
        self.btn_mode.grid_remove()
        self.refresh_ports()

        left = ttk.Frame(main)
        left.grid(row=1, column=0, sticky="nsew", padx=(0, 6))
        right = ttk.Frame(main)
        right.grid(row=1, column=1, sticky="nsew")

        # ---- 機構設定 ----
        f = ttk.LabelFrame(left, text="機構設定", padding=6)
        f.pack(fill="x")
        ttk.Label(f, text="螺桿導程").grid(row=0, column=0, sticky="w")
        self.e_lead = ttk.Entry(f, textvariable=self.v_lead, width=8, justify="right")
        self.e_lead.grid(row=0, column=1, padx=4, pady=2)
        ttk.Label(f, text="mm（螺桿轉一圈走幾 mm）").grid(row=0, column=2, sticky="w")
        ttk.Label(f, text="皮帶輪比").grid(row=1, column=0, sticky="w")
        self.e_ratio = ttk.Entry(f, textvariable=self.v_ratio, width=8, justify="right")
        self.e_ratio.grid(row=1, column=1, padx=4, pady=2)
        ttk.Label(f, text="馬達轉幾圈 = 螺桿 1 圈（直結或 1:1 填 1）").grid(row=1, column=2, sticky="w")
        self.chk_inv = ttk.Checkbutton(f, text="方向反轉（＋／− 按鈕的實際方向對調）",
                                       variable=self.v_invert, command=self.on_invert)
        self.chk_inv.grid(row=2, column=0, columnspan=3, sticky="w", pady=(4, 0))
        self.lbl_mech = ttk.Label(f, text="", foreground="#555")
        self.lbl_mech.grid(row=3, column=0, columnspan=3, sticky="w")

        # ---- 移動 ----
        f = ttk.LabelFrame(left, text="移動", padding=6)
        f.pack(fill="x", pady=(6, 0))
        f.columnconfigure(3, weight=1)
        ttk.Label(f, text="移動速度").grid(row=0, column=0, sticky="w")
        self.e_speed = ttk.Entry(f, textvariable=self.v_speed, width=8, justify="right")
        self.e_speed.grid(row=0, column=1, padx=4, pady=2)
        ttk.Label(f, text="mm/s").grid(row=0, column=2, sticky="w")
        self.lbl_rpm = ttk.Label(f, text="", foreground="#555")
        self.lbl_rpm.grid(row=0, column=3, sticky="w", padx=6)
        ttk.Label(f, text="單步距離").grid(row=1, column=0, sticky="w")
        self.e_step = ttk.Entry(f, textvariable=self.v_step, width=8, justify="right")
        self.e_step.grid(row=1, column=1, padx=4, pady=2)
        ttk.Label(f, text="mm").grid(row=1, column=2, sticky="w")
        q = ttk.Frame(f)
        q.grid(row=2, column=0, columnspan=4, sticky="w", pady=(2, 8))
        ttk.Label(q, text="快選").pack(side="left", padx=(0, 4))
        for v in (0.1, 0.5, 1, 5, 10, 50):
            ttk.Button(q, text=f"{v:g}", width=4, takefocus=0,
                       command=lambda v=v: self.v_step.set(f"{v:g}")).pack(side="left", padx=1)
        b = ttk.Frame(f)
        b.grid(row=3, column=0, columnspan=4, sticky="ew")
        b.columnconfigure(0, weight=1)
        b.columnconfigure(1, weight=1)
        big = ("Microsoft JhengHei", 17, "bold")
        self.btn_minus = tk.Button(b, text="−", font=big, bg=BLUE, fg="white", activebackground="#0d47a1",
                                   activeforeground="white", disabledforeground="#e0e0e0", height=2,
                                   takefocus=0, command=lambda: self.step(-1))
        self.btn_minus.grid(row=0, column=0, sticky="ew", padx=(0, 3))
        self.btn_plus = tk.Button(b, text="＋", font=big, bg=BLUE, fg="white", activebackground="#0d47a1",
                                  activeforeground="white", disabledforeground="#e0e0e0", height=2,
                                  takefocus=0, command=lambda: self.step(1))
        self.btn_plus.grid(row=0, column=1, sticky="ew", padx=(3, 0))
        self.btn_stop = tk.Button(f, text="■  停止（Esc／空白鍵）", font=("Microsoft JhengHei", 15, "bold"),
                                  bg="#c62828", fg="white", activebackground="#8e0000",
                                  activeforeground="white", height=2, takefocus=0, command=self.stop)
        self.btn_stop.grid(row=4, column=0, columnspan=4, sticky="ew", pady=(8, 0))

        # ---- 目前位置 ----
        f = ttk.LabelFrame(right, text="目前位置", padding=6)
        f.pack(fill="x")
        f.columnconfigure(0, weight=1)
        self.lbl_pos = tk.Label(f, text="--", font=("Consolas", 28, "bold"), anchor="e")
        self.lbl_pos.grid(row=0, column=0, columnspan=2, sticky="ew")
        self.lbl_spd = ttk.Label(f, text="", foreground="#555")
        self.lbl_spd.grid(row=1, column=0, sticky="w")
        self.lbl_raw = ttk.Label(f, text="", foreground="#888")
        self.lbl_raw.grid(row=2, column=0, sticky="w")
        self.btn_zero = ttk.Button(f, text="目前位置設為 0", command=self.set_zero)
        self.btn_zero.grid(row=1, column=1, rowspan=2, sticky="e")

        # ---- 軟體極限 ----
        f = ttk.LabelFrame(right, text="軟體極限（A 點 = ＋ 端，B 點 = − 端）", padding=6)
        f.pack(fill="x", pady=(6, 0))
        self.lim = {}
        for row, key, name in ((0, "a", "A 點"), (1, "b", "B 點")):
            ttk.Label(f, text=name, font=FONT_B).grid(row=row, column=0, sticky="w")
            lbl = ttk.Label(f, text="未設定", width=12, anchor="e")
            lbl.grid(row=row, column=1, padx=4)
            b1 = ttk.Button(f, text="設為目前位置", command=lambda k=key: self.teach(k))
            b2 = ttk.Button(f, text="輸入…", width=6, command=lambda k=key: self.input_point(k))
            b3 = ttk.Button(f, text="清除", width=5, command=lambda k=key: self.clear_point(k))
            b4 = ttk.Button(f, text=f"到 {name}", width=7, command=lambda k=key: self.goto(k))
            for i, w in enumerate((b1, b2, b3, b4)):
                w.grid(row=row, column=2 + i, padx=1, pady=2)
            self.lim[key] = (lbl, b1, b2, b3, b4)
        self.lbl_range = ttk.Label(f, text="", foreground="#555", wraplength=430, justify="left")
        self.lbl_range.grid(row=2, column=0, columnspan=6, sticky="w", pady=(2, 0))
        c = ttk.Frame(f)
        c.grid(row=3, column=0, columnspan=6, sticky="w", pady=(4, 0))
        ttk.Label(c, text="沒設極限的方向，單步上限").pack(side="left")
        self.e_cap = ttk.Entry(c, textvariable=self.v_cap, width=6, justify="right")
        self.e_cap.pack(side="left", padx=4)
        ttk.Label(c, text="mm").pack(side="left")

        # ---- A↔B 來回 ----
        f = ttk.LabelFrame(right, text="A↔B 來回", padding=6)
        f.pack(fill="x", pady=(6, 0))
        ttk.Label(f, text="次數").grid(row=0, column=0)
        self.e_cycles = ttk.Entry(f, textvariable=self.v_cycles, width=5, justify="right")
        self.e_cycles.grid(row=0, column=1, padx=4)
        ttk.Label(f, text="每端停留").grid(row=0, column=2, padx=(8, 0))
        self.e_dwell = ttk.Entry(f, textvariable=self.v_dwell, width=5, justify="right")
        self.e_dwell.grid(row=0, column=3, padx=4)
        ttk.Label(f, text="秒").grid(row=0, column=4)
        self.btn_cycle = ttk.Button(f, text="開始來回（先到 B 再回 A）", command=self.cycle)
        self.btn_cycle.grid(row=0, column=5, padx=(10, 0))
        self.lbl_task = ttk.Label(f, text="", foreground=BLUE)
        self.lbl_task.grid(row=1, column=0, columnspan=6, sticky="w", pady=(4, 0))

        # ---- 紀錄 ----
        f = ttk.LabelFrame(main, text="紀錄", padding=4)
        f.grid(row=2, column=0, columnspan=2, sticky="nsew", pady=(6, 0))
        f.columnconfigure(0, weight=1)
        f.rowconfigure(0, weight=1)
        self.txt = tk.Text(f, height=9, wrap="word", state="disabled", font=("Microsoft JhengHei", 9))
        self.txt.grid(row=0, column=0, sticky="nsew")
        sb = ttk.Scrollbar(f, command=self.txt.yview)
        sb.grid(row=0, column=1, sticky="ns")
        self.txt["yscrollcommand"] = sb.set
        self.txt.tag_configure("warn", foreground="#e65100")
        self.txt.tag_configure("error", foreground="#c62828")

    # ------------------------------------------------------------------ 小工具
    def log(self, text, level="info"):
        try:
            os.makedirs(self.log_dir, exist_ok=True)
            with open(os.path.join(self.log_dir, time.strftime("log_%Y%m%d.txt")), "a", encoding="utf-8") as f:
                f.write(time.strftime("%Y-%m-%d %H:%M:%S  ") + f"[{level}] {text}\n")
        except OSError:
            pass
        self.txt.config(state="normal")
        self.txt.insert("end", time.strftime("%H:%M:%S  ") + text + "\n", level)
        if int(self.txt.index("end-1c").split(".")[0]) > 1500:
            self.txt.delete("1.0", "500.0")
        self.txt.see("end")
        self.txt.config(state="disabled")

    def err(self, text):
        self.log(text, "error")
        self.root.bell()

    def _num(self, var, name, integer=False, positive=False, lo=None):
        s = var.get().strip()
        try:
            v = int(s) if integer else float(s)
        except ValueError:
            raise ValueError(f"「{name}」請輸入{'整數' if integer else '數字'}")
        if positive and not v > 0:
            raise ValueError(f"「{name}」必須大於 0")
        if lo is not None and v < lo:
            raise ValueError(f"「{name}」不能小於 {lo}")
        return v

    def _geo(self):
        return Geo(self._num(self.v_lead, "螺桿導程", positive=True),
                    self._num(self.v_ratio, "皮帶輪比", positive=True),
                    self.v_invert.get(), self.cfg["zero_raw"])

    def _rpm(self, geo, st):
        sp = self._num(self.v_speed, "移動速度", positive=True)
        rpm = int(round(sp / geo.mm_per_rev * 60))
        mx = st.get("max_rpm", MAX_RPM_SOFT)
        if rpm > mx:
            raise ValueError(f"速度太快：{sp:g} mm/s = {rpm} rpm，上限 {mx} rpm"
                             f"（{mx * geo.mm_per_rev / 60:.1f} mm/s）")
        return max(1, rpm)

    def _bounds(self, geo):
        return geo.bounds(self.cfg["a_raw"], self.cfg["b_raw"])

    def _st(self):
        self._drain()
        return self.ctrl.snapshot() if self.ctrl else {}

    def _drain(self):
        """先處理背景執行緒送來的訊息，紀錄順序才會正確"""
        if getattr(self, "_draining", False):
            return
        self._draining = True
        try:
            while self.ctrl:
                try:
                    ev = self.ctrl.events.get_nowait()
                except queue.Empty:
                    break
                self._event(ev)
        finally:
            self._draining = False

    def _ready(self):
        st = self._st()
        if not st.get("connected"):
            self.err("尚未連線")
        elif st.get("busy"):
            self.err("正在移動中，請等它停好或按停止")
        elif not st.get("mode_ok"):
            self.err("驅動器不是 485 速度模式")
        elif not st.get("servo"):
            self.err("伺服沒有 ON")
        else:
            return st
        return None

    def _save(self):
        c = self.cfg
        for key, var, conv in (("lead_mm", self.v_lead, float), ("ratio", self.v_ratio, float),
                               ("speed_mm_s", self.v_speed, float), ("step_mm", self.v_step, float),
                               ("cap_mm", self.v_cap, float), ("cycles", self.v_cycles, int),
                               ("dwell_s", self.v_dwell, float)):
            try:
                c[key] = conv(var.get())
            except ValueError:
                pass
        c["invert"] = bool(self.v_invert.get())
        learn = self.ctrl.snapshot().get("learn") if self.ctrl else None
        if learn:
            c["drive_learn"] = learn
        if not self.sim:
            c["port"] = self.v_port.get().strip()
        self._record_changes(c)
        try:
            save_cfg(self.cfg_path, c)
        except OSError as e:
            self.log(f"設定存檔失敗：{e}", "error")

    def _point_note(self, c, key):
        """A/B/零點：說明欄附上 mm"""
        raw = c.get(key)
        if raw is None or key not in ("a_raw", "b_raw"):
            return ""
        try:
            g = Geo(float(c["lead_mm"]), float(c["ratio"]), bool(c["invert"]), c["zero_raw"])
            return f"= {g.mm(raw):+.3f} mm"
        except (ValueError, TypeError):
            return ""

    def _record_rows(self, rows):
        err = self.record.add(rows)
        if err:
            self.log(err, "warn")

    def _record_start(self):
        """開程式時：紀錄檔還沒有就先記下目前設定當起點；程式版本換了也記一筆"""
        c, rows = self.cfg, []
        if not self.record.exists():
            rows += [("程式設定", label, "", fmt_cfg(c.get(k)), ("開始記錄時的設定 " + self._point_note(c, k)).strip())
                     for k, label in TRACKED_CFG if not (self.sim and k == "port")]
            if c.get("drive_learn"):
                rows.append(("驅動器特性（自動量測）", "加減速率倍率 / 延遲", "", fmt_learn(c["drive_learn"]),
                             "開始記錄時的值"))
                c["drive_learn_rec"] = c["drive_learn"]
        if c.get("program_version") != PROGRAM_VERSION:
            rows.append(("程式", "版本", fmt_cfg(c.get("program_version")), PROGRAM_VERSION, "改了什麼見 修改紀錄.md"))
            c["program_version"] = PROGRAM_VERSION
        if rows:
            self._record_rows(rows)
            try:
                save_cfg(self.cfg_path, c)
            except OSError:
                pass
        self._saved = dict(c)

    def _record_changes(self, c):
        """和上次存檔比較，改過的設定記進參數變更紀錄"""
        rows = []
        for k, label in TRACKED_CFG:
            if self.sim and k == "port":
                continue
            if c.get(k) != self._saved.get(k):
                rows.append(("程式設定", label, fmt_cfg(self._saved.get(k)), fmt_cfg(c.get(k)),
                             self._point_note(c, k)))
        if learn_changed(c.get("drive_learn_rec"), c.get("drive_learn")):
            rows.append(("驅動器特性（自動量測）", "加減速率倍率 / 延遲", fmt_learn(c.get("drive_learn_rec")),
                         fmt_learn(c.get("drive_learn")), "程式每次移動自動量測，變化較大時才記錄"))
            c["drive_learn_rec"] = c.get("drive_learn")
        if rows:
            self._record_rows(rows)
        self._saved = dict(c)

    # ------------------------------------------------------------------ 動作
    def refresh_ports(self):
        if self.sim:
            self.cb_port["values"] = ["模擬"]
            return
        import serial.tools.list_ports
        self.cb_port["values"] = [p.device for p in serial.tools.list_ports.comports()]

    def toggle_conn(self):
        if self.ctrl:
            st = self._st()
            if st.get("connected") and st.get("pos") is not None:
                self.cfg["last_raw"] = st["pos"]
            ok = self.ctrl.shutdown()
            self._drain()
            self.ctrl = None
            self._save()
            self.log("已中斷連線")
            if not ok:
                messagebox.showwarning("注意", "中斷連線時沒能確認停止命令，請確認馬達已經停止。",
                                       parent=self.root)
            return
        if self.sim:
            from ps100_sim import SimLink
            start = self.cfg.get("last_raw") or 0
            make = lambda: SimLink(start_pos=start)  # noqa: E731
        else:
            port = self.v_port.get().strip()
            c = self.cfg
            make = lambda: SerialLink(port, c["baud"], c["fmt"], c["slave"])  # noqa: E731
        self._save()
        self.ctrl = Controller(make, log_dir=self.log_dir, learned=self.cfg.get("drive_learn"),
                               record=self.record, snap_path=self.snap_path, baseline_path=self.baseline_path)
        self.ctrl.start()
        self.ctrl.post("connect")

    def stop(self):
        if self.ctrl:
            self.ctrl.request_stop()

    def servo(self, on):
        if not self._st().get("connected"):
            return self.err("尚未連線")
        if not on and not messagebox.askokcancel(
                "伺服 OFF", "伺服 OFF 後馬達沒有扭力，可以用手推動。\n"
                "如果是垂直軸或有外力，負載可能會滑落！\n"
                "（被推動過之後，A/B 點會不準）\n\n確定要 OFF？", parent=self.root):
            return
        self.ctrl.post("servo", on)

    def alarm_clear(self):
        if self.ctrl:
            self.ctrl.post("alarm_clear")

    def speed_mode(self):
        if self.ctrl and messagebox.askokcancel(
                "設為 485 速度模式", "會寫入 PA24=0、PA22=1、PA4=1。\n寫完要把驅動器斷電重開才會生效。",
                parent=self.root):
            self.ctrl.post("speed_mode")

    def step(self, sign):
        st = self._ready()
        if not st:
            return
        try:
            geo = self._geo()
            rpm = self._rpm(geo, st)
            step = self._num(self.v_step, "單步距離", positive=True)
            cap = self._num(self.v_cap, "單步上限", positive=True)
        except ValueError as e:
            return self.err(str(e))
        delta = sign * geo.dir * int(round(step * geo.cpm))
        if abs(delta) <= geo.tol:
            return self.err(f"單步距離太小，最小約 {geo.tol / geo.cpm + 0.0005:.3f} mm")
        lo, hi = self._bounds(geo)
        self.ctrl.post("step", delta, rpm, lo, hi, cap, geo)

    def goto(self, k):
        name = "A 點" if k == "a" else "B 點"
        st = self._ready()
        if not st:
            return
        raw = self.cfg[k + "_raw"]
        if raw is None:
            return self.err(f"{name} 還沒設定")
        try:
            geo = self._geo()
            rpm = self._rpm(geo, st)
        except ValueError as e:
            return self.err(str(e))
        lo, hi = self._bounds(geo)
        self.ctrl.post("goto", raw, rpm, lo, hi, geo, name)

    def cycle(self):
        st = self._ready()
        if not st:
            return
        a, b = self.cfg["a_raw"], self.cfg["b_raw"]
        if a is None or b is None:
            return self.err("A 點和 B 點都要先設定")
        try:
            geo = self._geo()
            rpm = self._rpm(geo, st)
            n = self._num(self.v_cycles, "次數", integer=True, positive=True)
            dwell = self._num(self.v_dwell, "停留時間", lo=0)
        except ValueError as e:
            return self.err(str(e))
        lo, hi = self._bounds(geo)
        self.ctrl.post("cycle", a, b, n, dwell, rpm, lo, hi, geo)

    def _idle_pos(self):
        st = self._st()
        if not st.get("connected") or st.get("pos") is None:
            self.err("尚未連線")
        elif st.get("busy"):
            self.err("移動中不能設定，請等它停好")
        else:
            return st["pos"]
        return None

    def teach(self, k):
        pos = self._idle_pos()
        if pos is not None:
            self._set_point(k, pos)

    def input_point(self, k):
        name = "A 點" if k == "a" else "B 點"
        if self._st().get("busy"):
            return self.err("移動中不能設定，請等它停好")
        try:
            geo = self._geo()
        except ValueError as e:
            return self.err(str(e))
        cur = self.cfg[k + "_raw"]
        pos = self._st().get("pos")
        init = geo.mm(cur) if cur is not None else (geo.mm(pos) if pos is not None else 0.0)
        v = simpledialog.askfloat(f"輸入 {name}", f"{name} 位置（mm，以目前的 0 點為準）：",
                                  initialvalue=round(init, 3), parent=self.root)
        if v is not None:
            self._set_point(k, geo.raw(v))

    def _set_point(self, k, raw):
        name = "A 點" if k == "a" else "B 點"
        try:
            geo = self._geo()
        except ValueError as e:
            return self.err(str(e))
        a = raw if k == "a" else self.cfg["a_raw"]
        b = raw if k == "b" else self.cfg["b_raw"]
        if a is not None and b is not None and geo.mm(a) - geo.mm(b) < MIN_SPAN_MM:
            messagebox.showerror(
                "A/B 點設定錯誤",
                f"A 點是 ＋ 端、B 點是 − 端，A 必須比 B 大至少 {MIN_SPAN_MM:g} mm。\n"
                f"這樣設定會變成 A = {geo.mm(a):+.3f} mm、B = {geo.mm(b):+.3f} mm。\n\n"
                "如果是 + / − 方向弄反了：先「清除」另一點，或勾選／取消「方向反轉」。",
                parent=self.root)
            return
        self.cfg[k + "_raw"] = raw
        self._save()
        self.log(f"{name} 設為 {geo.mm(raw):+.3f} mm")

    def clear_point(self, k):
        if self._st().get("busy"):
            return self.err("移動中不能清除，請等它停好")
        self.cfg[k + "_raw"] = None
        self._save()
        self.log(("A 點" if k == "a" else "B 點") + " 已清除", "warn")

    def set_zero(self):
        pos = self._idle_pos()
        if pos is None:
            return
        self.cfg["zero_raw"] = pos
        self._save()
        self.log("目前位置設為 0（A/B 點的實際位置不變，只是顯示的數字跟著改）")

    def on_invert(self):
        c = self.cfg
        c["a_raw"], c["b_raw"] = c["b_raw"], c["a_raw"]
        self._save()
        msg = "方向" + ("已反轉" if self.v_invert.get() else "恢復原本") + "：＋／− 按鈕的實際方向對調了。"
        if c["a_raw"] is not None or c["b_raw"] is not None:
            msg += "A、B 點已互換（A 仍是 ＋ 端），可動範圍不變。"
        self.log(msg, "warn")

    def on_close(self):
        if self.ctrl:
            st = self._st()
            if st.get("connected") and st.get("pos") is not None:
                self.cfg["last_raw"] = st["pos"]
            ok = self.ctrl.shutdown()
            self.ctrl = None
            if not ok:
                messagebox.showwarning("警告", "關閉時沒能確認停止命令已送到驅動器，請確認馬達已經停止！",
                                       parent=self.root)
        self._save()
        self.root.destroy()

    # ------------------------------------------------------------------ 事件
    def _event(self, ev):
        kind = ev[0]
        if kind == "log":
            self.log(ev[2], ev[1])
        elif kind == "connected":
            self._on_connected(ev[1])
        elif kind == "conn_failed":
            if self.ctrl:
                self.ctrl.shutdown(1.0)
            self.ctrl = None
        elif kind == "move_done":
            pos = self._st().get("pos")
            if pos is not None:
                self.cfg["last_raw"] = pos
                self._save()

    def _on_connected(self, pos):
        c = self.cfg
        try:
            geo = self._geo()
        except ValueError:
            geo = Geo(10.0, 1.0, False, 0)
        if (c["a_raw"] is not None and c["b_raw"] is not None
                and geo.mm(c["a_raw"]) - geo.mm(c["b_raw"]) < MIN_SPAN_MM):
            c["a_raw"] = c["b_raw"] = None      # A 必須在 ＋ 端（舊版定義相反）
            self.log("存檔裡的 A/B 點順序不對（A 應在 ＋ 端、B 在 − 端），已清除，請重新設定。", "warn")
        last = c.get("last_raw")
        same = last is not None and abs(pos - last) <= max(2000, 0.2 * geo.cpm)
        has_lim = c["a_raw"] is not None or c["b_raw"] is not None
        if not same:
            if has_lim:
                diff = f"（差 {abs(geo.dmm(pos - last)):.2f} mm）" if last is not None else ""
                messagebox.showwarning(
                    "位置基準已改變",
                    f"目前位置和上次關閉程式時不同{diff}，可能驅動器重新上電過，或致動器被手動推動過。\n\n"
                    "上次的 A/B 點已經不準，已清除，請重新設定。", parent=self.root)
                self.log("位置基準已改變，上次的 A/B 點已清除，請重新設定。", "warn")
            c["a_raw"] = c["b_raw"] = None
            c["zero_raw"] = pos
        elif has_lim:
            keep = messagebox.askyesno(
                "沿用上次的 A/B 點？",
                "目前位置和上次關閉程式時相同。\n\n"
                "只有在「驅動器沒有斷電過」而且「致動器沒有被手動推動過」時，上次的 A/B 點才是對的。\n\n"
                "要沿用上次的 A/B 點嗎？（選「否」會清除，請重新設定）", parent=self.root)
            if keep:
                self.log("沿用上次的 A/B 點")
            else:
                c["a_raw"] = c["b_raw"] = None
                c["zero_raw"] = pos
                self.log("已清除上次的 A/B 點", "warn")
        if c["zero_raw"] is None:
            c["zero_raw"] = pos
        c["last_raw"] = pos
        self._save()

    # ------------------------------------------------------------------ 畫面更新
    def _cfgw(self, w, **kw):
        """只有值改變時才更新元件，避免閃爍"""
        key = id(w)
        old = self._cache.setdefault(key, {})
        new = {k: v for k, v in kw.items() if old.get(k) != v}
        if new:
            w.config(**new)
            old.update(new)

    def _enable(self, w, on):
        if isinstance(w, tk.Button):
            kw = {"state": "normal" if on else "disabled"}
            if w in (self.btn_minus, self.btn_plus):
                kw["bg"] = BLUE if on else GRAY
            self._cfgw(w, **kw)
        else:
            key = ("st", id(w))
            if self._cache.get(key) != on:
                w.state(["!disabled"] if on else ["disabled"])
                self._cache[key] = on

    def refresh(self):
        try:
            self._refresh()
        except Exception:
            traceback.print_exc()
        self.root.after(100, self.refresh)

    def _refresh(self):
        st = self._st()
        conn, busy, pos = bool(st.get("connected")), bool(st.get("busy")), st.get("pos")
        comm_ok = st.get("comm_ok", True)
        try:
            geo, geo_err = self._geo(), None
        except ValueError as e:
            geo, geo_err = None, str(e)
        c = self.cfg

        # 連線狀態
        if not self.ctrl:
            text, color = "未連線", "gray"
        elif not conn:
            text, color = "連線中…", "gray"
        elif not comm_ok:
            text, color = "通訊中斷！", "red"
        elif not st.get("mode_ok"):
            text, color = "不是速度模式", "red"
        else:
            text, color = "已連線" + ("（模擬）" if self.sim else ""), "green"
        self._cfgw(self.lbl_conn, text=text, foreground=color)
        servo = st.get("servo") if conn else None
        self._cfgw(self.lbl_servo, text={None: "伺服：--", True: "伺服：ON", False: "伺服：OFF"}[servo],
                   foreground={None: "gray", True: "green", False: "red"}[servo])
        self._cfgw(self.btn_conn, text="中斷" if self.ctrl else "連線")
        if conn and st.get("mode_ok") is False:
            self.btn_mode.grid()
        else:
            self.btn_mode.grid_remove()

        # 機構、速度
        if geo:
            self._cfgw(self.lbl_mech, text=f"馬達 1 圈 = {geo.mm_per_rev:g} mm，1 mm = {geo.cpm:,.0f} counts",
                       foreground="#555")
            try:
                rpm = self._rpm(geo, st)
                self._cfgw(self.lbl_rpm, text=f"= {rpm} rpm", foreground="#555")
            except ValueError as e:
                self._cfgw(self.lbl_rpm, text=str(e).split("，")[0], foreground="red")
        else:
            self._cfgw(self.lbl_mech, text=geo_err, foreground="red")
            self._cfgw(self.lbl_rpm, text="")

        # 位置
        lo, hi = self._bounds(geo) if geo else (None, None)
        outside = pos is not None and ((lo is not None and pos < lo - (geo.tol if geo else 0)) or
                                       (hi is not None and pos > hi + (geo.tol if geo else 0)))
        if conn and pos is not None and geo:
            self._cfgw(self.lbl_pos, text=f"{geo.mm(pos):+.3f} mm", fg="#c62828" if outside else "black")
            rpm_now = st.get("rpm", 0)
            self._cfgw(self.lbl_spd, text=f"轉速 {rpm_now} rpm（{geo.rpm_to_mms(rpm_now):+.2f} mm/s）")
            self._cfgw(self.lbl_raw, text=f"編碼器 {pos:,} counts")
        else:
            self._cfgw(self.lbl_pos, text="--", fg="black")
            self._cfgw(self.lbl_spd, text="")
            self._cfgw(self.lbl_raw, text="")

        # 極限
        a, b = c["a_raw"], c["b_raw"]
        for k, raw in (("a", a), ("b", b)):
            lbl = self.lim[k][0]
            self._cfgw(lbl, text=f"{geo.mm(raw):+.3f} mm" if (raw is not None and geo) else "未設定",
                       foreground="black" if raw is not None else "gray")
        try:
            cap = f"{self._num(self.v_cap, '單步上限', positive=True):g}"
        except ValueError:
            cap = "?"
        if not geo:
            rng = ""
        elif a is not None and b is not None:
            rng = f"可動範圍 B {geo.mm(b):+.3f} ～ A {geo.mm(a):+.3f} mm（行程 {geo.mm(a) - geo.mm(b):.3f} mm）"
        elif a is not None:
            rng = f"只設了 A 點：＋ 方向不會超過 A；− 方向每次單步最多 {cap} mm"
        elif b is not None:
            rng = f"只設了 B 點：− 方向不會超過 B；＋ 方向每次單步最多 {cap} mm"
        else:
            rng = f"還沒設極限：每次單步最多 {cap} mm。建議先慢慢移到兩端，設好 A、B 點。"
        if outside:
            rng += "\n目前位置在 A～B 範圍外！只能往範圍內移動。"
        self._cfgw(self.lbl_range, text=rng, foreground="#c62828" if outside else "#555")

        # ＋／− 按鈕文字
        try:
            s = f"{self._num(self.v_step, '單步', positive=True):g} mm"
        except ValueError:
            s = ""
        self._cfgw(self.btn_minus, text=f"−  {s}")
        self._cfgw(self.btn_plus, text=f"＋  {s}")
        self._cfgw(self.lbl_task, text=st.get("task", "") if busy else "")

        # 可用狀態
        can_cmd = conn and not busy and comm_ok
        can_move = can_cmd and bool(st.get("mode_ok")) and bool(st.get("servo")) and geo is not None
        for w in (self.btn_minus, self.btn_plus):
            self._enable(w, can_move)
        for k, raw in (("a", a), ("b", b)):
            _, b_teach, b_input, b_clear, b_goto = self.lim[k]
            self._enable(b_teach, can_cmd and geo is not None)
            self._enable(b_input, not busy and geo is not None)
            self._enable(b_clear, not busy and raw is not None)
            self._enable(b_goto, can_move and raw is not None)
        self._enable(self.btn_cycle, can_move and a is not None and b is not None)
        for w in (self.btn_zero, self.btn_son, self.btn_soff, self.btn_alarm, self.btn_mode):
            self._enable(w, can_cmd)
        for w in (self.chk_inv, self.e_lead, self.e_ratio):
            self._enable(w, not busy)
        self._enable(self.cb_port, self.ctrl is None and not self.sim)
        self._enable(self.btn_ports, self.ctrl is None and not self.sim)


def main():
    sim = "--sim" in sys.argv
    root = tk.Tk()
    App(root, sim=sim)
    root.mainloop()


if __name__ == "__main__":
    main()
