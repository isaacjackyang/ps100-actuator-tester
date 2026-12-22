//! 定點移動：用 485 速度命令（PA24）做軟體定位，全部用 raw counts。
//!
//! 巡航 → 中速 → 低速 → 停止，每一段都依「驅動器斜坡模型 + 位置」算出該在哪一刻送下一個命令。
//! 轉速暫存器約 0.17 秒才更新一次，只供顯示，不拿來控制。
use crate::clock::Clock;
use crate::geo::{cps, CPR};
use crate::modbus::{Link, LinkError, COMM_TIMEOUT};
use crate::params::{MON_BASE, PA_SPEED1};
use serde::{Deserialize, Serialize};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

pub const MAX_RPM_SOFT: i32 = 3000;
/// 移動速度的下限：靜止時下 25 rpm 以下的命令，實測要 0.2 秒以上才動得起來
pub const MIN_RPM: i32 = 30;
const MIN_TOL_COUNTS: f64 = 100.0;
const CREEP_MAX_RPM: f64 = 40.0;
const STAGE_RATIO: f64 = 6.0;
const JITTER_S: f64 = 0.008;
const K_INIT: f64 = 0.75;
const K_RANGE: (f64, f64) = (0.4, 1.05);
const LAG_INIT: f64 = 0.031;
const LAG_STOP_INIT: f64 = 0.021;
const LAG_RANGE: (f64, f64) = (0.002, 0.3);
const LAG_MARGIN: f64 = 0.10;
const RATE_MARGIN: f64 = 0.05;
/// 量過這麼多次加速之後，規劃的安全餘量減半
const N_TRUST: u32 = 8;
const STALL_S: f64 = 0.5;
const STALL_COUNTS: i64 = 30;
const PROBE_RPM: f64 = 60.0;
/// 修正完還差這麼多就當成異常，不算完成
const FAR_COUNTS: i64 = 3000;
/// 起步後至少以起步轉速跑這麼久，才降到低速
const KICK_S: f64 = 0.04;

#[derive(Debug, Clone, PartialEq)]
pub enum MoveErr {
    Aborted,
    /// 移動本身有問題（卡住、方向不對、逾時…）
    Fault(String),
    /// 通訊失敗
    Comm(String),
}

impl std::fmt::Display for MoveErr {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self {
            MoveErr::Aborted => write!(f, "已中止移動"),
            MoveErr::Fault(s) | MoveErr::Comm(s) => write!(f, "{s}"),
        }
    }
}

/// 自動量測到的驅動器特性（存進設定檔，下次沿用）
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Learned {
    /// 實際加減速率 ÷ PA40/41 標稱值
    pub k: f64,
    /// 開始送命令 → 斜坡開始
    pub lag: f64,
    /// 低速時送停止 → 停下的等效延遲（raw ＋ 方向、− 方向）
    pub lag_stop: [f64; 2],
    pub n: u32,
    pub baud: u32,
}

impl Learned {
    pub fn initial(baud: u32) -> Self {
        Learned { k: K_INIT, lag: LAG_INIT, lag_stop: [LAG_STOP_INIT; 2], n: 0, baud: 9600 }.for_baud(baud)
    }
    /// 鮑率不同時，延遲差在命令幀的傳輸時間（8 bytes）
    pub fn for_baud(mut self, baud: u32) -> Self {
        let d = 88.0 / baud as f64 - 88.0 / self.baud.max(1) as f64;
        self.lag += d;
        self.lag_stop.iter_mut().for_each(|x| *x += d);
        self.baud = baud;
        self
    }
    pub fn valid(&self) -> bool {
        let ok = |v: f64, r: (f64, f64)| v >= r.0 && v <= r.1;
        ok(self.k, K_RANGE) && ok(self.lag, LAG_RANGE) && self.lag_stop.iter().all(|v| ok(*v, LAG_RANGE))
    }
    pub fn text(&self) -> String {
        format!(
            "k {:.3}、命令延遲 {:.1} ms、停止延遲 {:.1}/{:.1} ms",
            self.k,
            self.lag * 1e3,
            self.lag_stop[0] * 1e3,
            self.lag_stop[1] * 1e3
        )
    }
    pub fn changed_much(&self, o: &Learned) -> bool {
        (self.k - o.k).abs() > 0.03
            || (self.lag - o.lag).abs() > 0.004
            || (0..2).any(|i| (self.lag_stop[i] - o.lag_stop[i]).abs() > 0.004)
    }
}

/// 可調的定位參數
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Tune {
    pub tol_mm: f64,
    pub max_corr: u32,
    pub creep_rpm: f64,
    pub start_rpm: f64,
}

impl Default for Tune {
    fn default() -> Self {
        Tune { tol_mm: 0.02, max_corr: 2, creep_rpm: 20.0, start_rpm: 50.0 }
    }
}

impl Tune {
    pub fn clamped(self) -> Self {
        Tune {
            tol_mm: self.tol_mm.clamp(0.005, 1.0),
            max_corr: self.max_corr.min(5),
            creep_rpm: self.creep_rpm.clamp(15.0, 40.0),
            start_rpm: self.start_rpm.clamp(30.0, 100.0),
        }
    }
    /// 容許誤差（counts）。導程很大時，低速 × 停止時序誤差就超過 tol_mm，放寬到做得到的程度
    pub fn tol_counts(&self, cpm: f64) -> i64 {
        (self.tol_mm * cpm).max(MIN_TOL_COUNTS).max(cps(self.creep_rpm) * JITTER_S * 0.6) as i64
    }
}

/// 驅動器內部速度斜坡的模型（轉速絕對值 rpm）
#[derive(Clone)]
struct Ramp {
    acc: f64,
    dec: f64,
    /// (生效時間, 當時轉速, 目標轉速)
    segs: Vec<(f64, f64, f64)>,
}

impl Ramp {
    fn new(acc: f64, dec: f64, v0: f64) -> Self {
        Ramp { acc, dec, segs: vec![(-1e18, v0, v0)] }
    }
    fn at(&self, t: f64) -> f64 {
        let &(t0, v0, vt) = self.segs.iter().rev().find(|g| t >= g.0).unwrap_or(&self.segs[0]);
        let dt = (t - t0).max(0.0);
        if vt >= v0 {
            vt.min(v0 + self.acc * dt)
        } else {
            vt.max(v0 - self.dec * dt)
        }
    }
    fn set(&mut self, t: f64, target: f64) {
        let v0 = self.at(t);
        self.segs.retain(|g| g.0 < t);
        let n = self.segs.len();
        self.segs.drain(..n.saturating_sub(2));
        self.segs.push((t, v0, target));
    }
}

#[derive(Clone, Debug)]
pub struct TraceRow {
    pub t: f64,
    pub event: String,
    pub pos: i64,
    pub speed_reg: i32,
    pub cmd: Option<i32>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sample {
    pub t: f64,
    pub pos: i64,
    pub speed_reg: i32,
}

#[derive(Clone, Debug, Default)]
pub struct MoveResult {
    pub start: i64,
    pub target: i64,
    pub end: i64,
    pub corrections: u32,
    /// 從開始到確認停穩
    pub total_s: f64,
    /// 進入容許範圍並且不再離開的時間；沒進去 = None
    pub inpos_s: Option<f64>,
    /// 同樣距離、速度、加減速的理想梯形時間
    pub ideal_s: f64,
    /// 位置算出的最高轉速
    pub peak_rpm: f64,
}

struct Fit {
    t_c: f64,
    v0: f64,
    c: f64,
    pts: Vec<(f64, i64)>,
}

pub struct Motion {
    pub link: Box<dyn Link>,
    clock: Arc<dyn Clock>,
    /// 停止計數；移動開始後數字變了就代表有人按停止
    stop_seq: Arc<AtomicU64>,
    my_seq: u64,
    pub on_sample: Box<dyn FnMut(Sample) + Send>,
    /// 移動中每次取樣都檢查；回傳原因 = 立刻停止（只觸發一次）
    pub guard: Option<Box<dyn FnMut() -> Option<String> + Send>>,
    pub learned: Learned,
    pub tune: Tune,
    pub tol: i64,
    pub acc_ms: f64,
    pub dec_ms: f64,
    /// 這次連線已確認過轉向
    pub dir_ok: bool,
    pub trace: Option<Vec<TraceRow>>,
    /// 送停止後最多等多久要停穩
    pub settle_limit: f64,
    /// 寫過幾次速度命令 PA24（可能每次都寫進驅動器的 EEPROM）
    pub speed_writes: u64,
    period: f64,
    k_now: f64,
    lag_now: f64,
    hist: Vec<(f64, i64)>,
}

type Res<T> = Result<T, MoveErr>;

fn fault<T>(s: impl Into<String>) -> Res<T> {
    Err(MoveErr::Fault(s.into()))
}

fn within(v: f64, r: (f64, f64)) -> bool {
    v >= r.0 && v <= r.1
}

/// 兩點之間的平均轉速（絕對值）
fn vel(a: (f64, i64), b: (f64, i64)) -> f64 {
    (b.1 - a.1).abs() as f64 / (b.0 - a.0).max(1e-3) * 60.0 / CPR
}

impl Motion {
    pub fn new(link: Box<dyn Link>, clock: Arc<dyn Clock>, stop_seq: Arc<AtomicU64>, learned: Learned) -> Self {
        let my_seq = stop_seq.load(Ordering::SeqCst);
        Motion {
            link,
            clock,
            stop_seq,
            my_seq,
            on_sample: Box::new(|_| {}),
            guard: None,
            tune: Tune::default(),
            tol: 262,
            acc_ms: 100.0,
            dec_ms: 100.0,
            dir_ok: false,
            trace: None,
            settle_limit: 2.0,
            speed_writes: 0,
            period: 0.03,
            k_now: learned.k,
            lag_now: learned.lag,
            learned,
            hist: Vec::new(),
        }
    }

    /// 移動前設定「從這個計數之後按的停止才算」
    pub fn arm(&mut self, seq: u64) {
        self.my_seq = seq;
    }
    pub fn aborted(&self) -> bool {
        self.stop_seq.load(Ordering::SeqCst) != self.my_seq
    }

    fn trusted(&self) -> bool {
        self.learned.n >= N_TRUST
    }
    fn margin(&self) -> f64 {
        if self.trusted() { 0.5 } else { 1.0 }
    }
    fn acc_rate(&self) -> f64 {
        1e6 / self.acc_ms * self.k_now
    }
    fn dec_rate(&self) -> f64 {
        1e6 / self.dec_ms * self.k_now
    }
    /// 從 v1 減速到 v2 會走的 counts（減速率少估一點比較安全）
    fn brake(&self, v1: f64, v2: f64) -> f64 {
        if v1 <= v2 {
            return 0.0;
        }
        let t = (v1 - v2) / (self.dec_rate() * (1.0 - RATE_MARGIN * self.margin()));
        (cps(v1) + cps(v2)) / 2.0 * t
    }

    // ---------------------------------------------------------------- 通訊
    pub fn sample(&mut self, tries: u32) -> Res<Sample> {
        let mut last = LinkError::Timeout(0);
        for _ in 0..tries {
            let t0 = self.clock.now();
            match self.link.read(MON_BASE, 3) {
                Ok(r) => {
                    self.period = 0.8 * self.period + 0.2 * (self.clock.now() - t0);
                    let pos = ((r.vals[2] as i32) << 16 | (r.vals[1] as u16 as i32)) as i64;
                    let s = Sample { t: r.t, pos, speed_reg: r.vals[0] as i32 };
                    self.log("sample", s.t, pos, s.speed_reg, None);
                    self.hist.push((s.t, pos));
                    (self.on_sample)(s);
                    if let Some(why) = self.guard.as_mut().and_then(|g| g()) {
                        self.guard = None; // 接下來停止、等停穩時不要再觸發
                        return Err(MoveErr::Fault(why));
                    }
                    return Ok(s);
                }
                Err(e) => last = e,
            }
        }
        Err(MoveErr::Comm(format!("讀取位置失敗：{last}")))
    }

    fn command(&mut self, rpm: i64, tries: u32) -> Res<f64> {
        let mut last = LinkError::Timeout(0);
        for _ in 0..tries {
            match self.write_speed(PA_SPEED1, rpm as i16) {
                Ok(t) => return Ok(t),
                Err(e) => last = e,
            }
        }
        Err(MoveErr::Comm(format!("寫入速度命令失敗：{last}")))
    }

    /// 速度命令歸 0 並讀回確認
    pub fn safe_stop(&mut self) -> bool {
        for _ in 0..10 {
            if self.write_speed(PA_SPEED1, 0).is_ok() {
                if let Ok(r) = self.link.read(PA_SPEED1, 1) {
                    if r.vals[0] == 0 {
                        return true;
                    }
                }
            }
            self.clock.sleep(0.02);
        }
        false
    }

    fn log(&mut self, ev: &str, t: f64, pos: i64, spd: i32, cmd: Option<i32>) {
        if let Some(tr) = &mut self.trace {
            tr.push(TraceRow { t, event: ev.into(), pos, speed_reg: spd, cmd });
        }
    }

    // ---------------------------------------------------------------- 移動
    /// 移動到 raw 位置 target。出錯時一定先停止再回傳錯誤
    pub fn move_to(&mut self, target: i64, rpm: i32, lo: Option<i64>, hi: Option<i64>) -> Res<MoveResult> {
        self.hist.clear();
        let t0 = self.clock.now();
        match self.move_inner(target, rpm as f64, lo, hi) {
            Ok((start, end, n)) => Ok(self.summary(t0, start, target, end, n, rpm as f64)),
            Err(e) => {
                const LOST: &str = "停止命令送不出去！馬達可能還在轉，請立即按急停或斷電！";
                let ok = self.safe_stop();
                if ok {
                    let _ = self.settle(self.clock.now()); // 等它真的停下來，下一個移動才不會接在滑行中
                }
                match e {
                    MoveErr::Comm(m) => {
                        Err(MoveErr::Comm(format!("{m}。{}", if ok { "已送出停止命令。" } else { LOST })))
                    }
                    e if ok => Err(e),
                    e => Err(MoveErr::Comm(format!("{e}。{LOST}"))),
                }
            }
        }
    }

    fn summary(&self, t0: f64, start: i64, target: i64, end: i64, corrections: u32, rpm: f64) -> MoveResult {
        let mut inpos_s = None;
        for &(t, p) in self.hist.iter().rev() {
            if (p - target).abs() > self.tol {
                break;
            }
            inpos_s = Some(t - t0);
        }
        let peak_rpm = self.hist.windows(3).map(|w| vel(w[0], w[2])).fold(0.0, f64::max);
        // 理想梯形（或三角形）速度曲線
        let (d, v) = ((target - start).abs() as f64, cps(rpm));
        let (a, b) = (cps(self.acc_rate()), cps(self.dec_rate()));
        let ramp_d = v * v / 2.0 * (1.0 / a + 1.0 / b);
        let ideal_s = if d >= ramp_d {
            v / a + v / b + (d - ramp_d) / v
        } else {
            let vp = (2.0 * d / (1.0 / a + 1.0 / b)).sqrt();
            vp / a + vp / b
        };
        MoveResult { start, target, end, corrections, total_s: self.clock.now() - t0, inpos_s, ideal_s, peak_rpm }
    }

    fn move_inner(&mut self, target: i64, rpm: f64, lo: Option<i64>, hi: Option<i64>) -> Res<(i64, i64, u32)> {
        let start = self.sample(3)?.pos;
        let s0 = if target >= start { 1 } else { -1 };
        let (mut end, mut n) = (start, 0);
        if (target - start).abs() > self.tol {
            end = self.near(target, start, s0, rpm, lo, hi)?;
        }
        while (target - end).abs() > self.tol && n < self.tune.max_corr {
            if self.aborted() {
                return Err(MoveErr::Aborted);
            }
            n += 1;
            end = self.near(target, end, s0, rpm, lo, hi)?; // 修正也用原本的方向進場
        }
        if (target - end).abs() > FAR_COUNTS.max(3 * self.tol) {
            return fault("停下後離目標還很遠，修正也沒用：可能碰到機構端點、被外力推動，或驅動器有警報。");
        }
        Ok((start, end, n))
    }

    fn write_speed(&mut self, n: u16, v: i16) -> Result<f64, LinkError> {
        self.speed_writes += 1;
        self.link.write(n, v)
    }

    /// 靜止時連續取樣，回傳位置跳動的峰對峰值（counts），已扣掉停下後慢慢滑動的部分。有振動時會明顯變大
    pub fn still_noise(&mut self, n: u32) -> Res<f64> {
        let (mut p, mut p0) = (Vec::<(f64, f64)>::new(), None);
        for _ in 0..n {
            if self.aborted() {
                return Err(MoveErr::Aborted);
            }
            let s = self.sample(3)?;
            p.push((s.t, (s.pos - *p0.get_or_insert(s.pos)) as f64));
        }
        let k = p.len() as f64;
        let (mt, mx) = (p.iter().map(|q| q.0).sum::<f64>() / k, p.iter().map(|q| q.1).sum::<f64>() / k);
        let sxx = p.iter().map(|q| (q.0 - mt).powi(2)).sum::<f64>().max(1e-9);
        let v = p.iter().map(|q| (q.0 - mt) * (q.1 - mx)).sum::<f64>() / sxx;
        let r = || p.iter().map(|q| q.1 - v * (q.0 - mt));
        Ok(r().fold(f64::MIN, f64::max) - r().fold(f64::MAX, f64::min))
    }

    /// 用固定低速跑一小段，回傳位置的跳動（counts RMS，已扣掉平滑變化）：速度環開始振盪時會變大
    pub fn steady_run(&mut self, dir: i64, rpm: f64, secs: f64, lo: Option<i64>, hi: Option<i64>) -> Res<f64> {
        let r = self.steady_inner(dir, rpm, secs, lo, hi);
        if r.is_err() && !self.safe_stop() {
            return Err(MoveErr::Comm("停止命令送不出去！馬達可能還在轉，請立即按急停或斷電！".into()));
        }
        r
    }

    fn steady_inner(&mut self, dir: i64, rpm: f64, secs: f64, lo: Option<i64>, hi: Option<i64>) -> Res<f64> {
        let start = self.sample(3)?.pos;
        let t0 = self.command(dir * rpm as i64, 3)? + self.learned.lag + 0.25; // 等速度穩定才開始看
        let mut p: Vec<(f64, f64)> = vec![];
        loop {
            if self.aborted() {
                return Err(MoveErr::Aborted);
            }
            let x = self.sample(1)?;
            if hi.is_some_and(|h| dir > 0 && x.pos > h) || lo.is_some_and(|l| dir < 0 && x.pos < l) {
                return fault("超出軟體極限，已停止。");
            }
            if x.t >= t0 {
                p.push((x.t - t0, (x.pos - start) as f64));
            }
            if x.t >= t0 + secs {
                break;
            }
        }
        let t = self.command(0, 3)?;
        self.settle(t + self.learned.lag)?;
        let n = p.len() as f64;
        let (mt, mx) = (p.iter().map(|q| q.0).sum::<f64>() / n, p.iter().map(|q| q.1).sum::<f64>() / n);
        let sxx = p.iter().map(|q| (q.0 - mt).powi(2)).sum::<f64>().max(1e-9);
        let v = p.iter().map(|q| (q.0 - mt) * (q.1 - mx)).sum::<f64>() / sxx;
        if v * (dir as f64) < 0.5 * cps(rpm) {
            return fault("低速等速測試時馬達跟不上命令，已停止。");
        }
        // 用殘差的二次差分估雜訊：速度慢慢爬回命令值的平滑曲線不算，只看跳動
        let r: Vec<f64> = p.iter().map(|q| q.1 - mx - v * (q.0 - mt)).collect();
        let d2: f64 = r.windows(3).map(|w| (w[0] - 2.0 * w[1] + w[2]).powi(2)).sum();
        Ok((d2 / (6.0 * (n - 2.0).max(1.0))).sqrt())
    }

    fn kick(&self, rpm: f64) -> f64 {
        self.tune.start_rpm.min(rpm)
    }

    /// 距離太短、低速段來不及穩定時：先退一小段，再用 s0 方向進場（退的位置超出 A/B 就改從另一側）
    fn near(&mut self, target: i64, cur: i64, s0: i64, rpm: f64, lo: Option<i64>, hi: Option<i64>) -> Res<i64> {
        self.reset_now();
        let kick = self.kick(rpm);
        let dmin = self.min_dist(rpm);
        let coarse_min = cps(kick) * (self.learned.lag + KICK_S) + self.brake(kick, 0.0);
        for side in [s0, -s0] {
            let ahead = ((target - cur) * side) as f64;
            if ahead >= dmin {
                break;
            }
            let back = (1.25 * dmin - ahead).max(coarse_min);
            let p = cur - side * back as i64;
            if lo.is_none_or(|l| p >= l) && hi.is_none_or(|h| p <= h) {
                let t = self.clock.now();
                self.log(&format!("back-off {:+.3} rev", (p - cur) as f64 / CPR), t, cur, 0, None);
                self.approach(p, rpm, lo, hi, back < 4.0 * dmin)?; // 退開不必準，起步轉速直接停
                break;
            }
        }
        self.approach(target, rpm, lo, hi, false)
    }

    fn reset_now(&mut self) {
        (self.k_now, self.lag_now) = (self.learned.k, self.learned.lag);
    }

    /// 最後低速段的轉速：越慢越準，但太低馬達跟不上命令
    fn creep(&self, v: f64) -> f64 {
        let by_tol = self.tol as f64 / JITTER_S * 60.0 / CPR;
        let lo = self.tune.creep_rpm;
        by_tol.clamp(lo, CREEP_MAX_RPM.max(lo)).min(v).round().max(1.0)
    }
    /// 第 i 段至少跑多久。最後低速段要等速度穩定並取樣，中速段量過特性之後可以短一點
    fn hold(&self, last: bool) -> f64 {
        if last || !self.trusted() {
            (2.0 * self.period + 0.01).max(0.05)
        } else {
            (1.5 * self.period).max(0.035)
        }
    }
    /// 高速段換段用的延遲（加安全餘量：延遲估太短會衝過頭）
    fn lag_hi(&self) -> f64 {
        self.lag_now * (1.0 + LAG_MARGIN * self.margin()) + JITTER_S * if self.trusted() { 0.4 } else { 1.0 }
    }

    fn stages(cruise: f64, creep: f64) -> Vec<f64> {
        if cruise <= creep {
            vec![creep]
        } else if cruise > STAGE_RATIO * creep {
            vec![cruise, (cruise * creep).sqrt().round(), creep]
        } else {
            vec![cruise, creep]
        }
    }

    /// Z[i]：剩餘距離 ≤ Z[i] 時從 S[i] 換到下一段（最後一段 = 送停止）
    fn zones(&self, s: &[f64], ls: f64) -> Vec<f64> {
        let k = s.len() - 1;
        let mut z = vec![0.0; s.len()];
        z[k] = cps(s[k]) * ls + self.brake(s[k], 0.0);
        for i in (0..k).rev() {
            z[i] = z[i + 1] + cps(s[i + 1]) * self.hold(i + 1 == k) + cps(s[i]) * self.lag_hi() + self.brake(s[i], s[i + 1]);
        }
        z
    }

    /// 從靜止起步、還來得及先跑穩再決定何時停的最短距離
    fn min_dist(&self, rpm: f64) -> f64 {
        let kick = self.kick(rpm);
        let s = Self::stages(kick, self.creep(rpm));
        let ls = self.learned.lag_stop[0].max(self.learned.lag_stop[1]);
        self.zones(&s, ls)[0] + cps(kick) * KICK_S
    }

    /// 各段轉速與換段距離。距離短到來不及反應時，降低巡航轉速
    fn plan(&self, dist: f64, rpm: f64, ls: f64) -> (Vec<f64>, Vec<f64>) {
        let (kick, creep) = (self.kick(rpm), self.creep(rpm));
        let mut v = rpm;
        loop {
            let s = Self::stages(v, creep);
            let z = self.zones(&s, ls);
            if v <= kick || dist > z[0] + cps(v) * 3.0 * self.period {
                return (s, z);
            }
            v = (v * 0.8).floor().max(kick);
        }
    }

    /// 依速度模型往前推算：從取樣時刻起，幾秒後送出命令剛好來得及？
    /// horizon 內都還不必送 → None；已經晚了 → 0
    #[allow(clippy::too_many_arguments)]
    fn time_to_zone(
        &self,
        rem: f64,
        ts: f64,
        vf: &dyn Fn(f64) -> f64,
        horizon: f64,
        rest: f64,
        lg: f64,
        nxt: f64,
    ) -> Option<f64> {
        const DT: f64 = 0.0005;
        let n = (horizon / DT) as usize + 1;
        let nl = ((lg / DT).round() as usize).max(1);
        let v: Vec<f64> = (0..=n + nl).map(|j| vf(ts + j as f64 * DT)).collect();
        let mut d = vec![0.0; n + nl + 1];
        for j in 0..n + nl {
            d[j + 1] = d[j] + cps((v[j] + v[j + 1]) / 2.0) * DT;
        }
        (0..n).find(|&j| rem - d[j] <= rest + (d[j + nl] - d[j]) + self.brake(v[j + nl], nxt)).map(|j| j as f64 * DT)
    }

    fn time_budget(&self, dist: f64, s: &[f64]) -> f64 {
        let mut t = dist / cps(s[0]) + 2.0 * s[0] / self.acc_rate() + self.lag_now + 0.2;
        for w in s.windows(2) {
            t += self.hold(true) + cps(w[0]) * (self.lag_now + 2.0 * self.period) / cps(w[1]);
        }
        1.5 * t + 2.0
    }

    /// 加速段的位置取樣 → (實際加速率 rpm/s, 斜坡開始 − 命令時間)
    fn fit_ramp(f: &Fit) -> Option<(f64, f64)> {
        if f.c - f.v0 < 300.0 {
            return None;
        }
        let m = 0.12 * (f.c - f.v0);
        let v: Vec<(f64, f64)> = f
            .pts
            .windows(2)
            .filter(|w| w[1].0 - w[0].0 > 1e-3)
            .map(|w| ((w[0].0 + w[1].0) / 2.0, vel(w[0], w[1])))
            .filter(|(_, v)| *v > f.v0 + m && *v < f.c - m)
            .collect();
        if v.len() < 3 {
            return None;
        }
        let n = v.len() as f64;
        let (mt, mv) = (v.iter().map(|x| x.0).sum::<f64>() / n, v.iter().map(|x| x.1).sum::<f64>() / n);
        let sxx: f64 = v.iter().map(|x| (x.0 - mt).powi(2)).sum();
        let slope = v.iter().map(|x| (x.0 - mt) * (x.1 - mv)).sum::<f64>() / sxx.max(1e-12);
        (slope > 0.0).then(|| (slope, mt + (f.v0 - mv) / slope - f.t_c))
    }

    fn commit_fit(&mut self, r: Option<(f64, f64)>) {
        if let Some((k, lag)) = r {
            let l = &mut self.learned;
            // 變慢／變長時採用大部分，變好時慢慢採用
            l.k += if k < l.k { 0.7 } else { 0.4 } * (k - l.k);
            l.lag += if lag > l.lag { 0.7 } else { 0.4 } * (lag - l.lag);
            l.n += 1;
            let e = format!("learn {}", self.learned.text());
            let (t, p) = (self.clock.now(), self.hist.last().map_or(0, |h| h.1));
            self.log(&e, t, p, 0, None);
        }
    }
    /// 一次進場。coarse = 只是退開，不必準（起步轉速直接停）
    fn approach(&mut self, target: i64, rpm: f64, lo: Option<i64>, hi: Option<i64>, coarse: bool) -> Res<i64> {
        let x = self.sample(3)?;
        let (mut pos, mut spd, mut ts) = (x.pos, x.speed_reg, x.t);
        let d0 = target - pos;
        if d0 == 0 {
            return Ok(pos);
        }
        let s = d0.signum();
        let dist = d0.abs() as f64;
        let di = if s > 0 { 0 } else { 1 };
        let ls = self.learned.lag_stop[di];
        self.reset_now();
        let (stages, mut z) = if coarse {
            let v = vec![self.kick(rpm)];
            let z = self.zones(&v, ls);
            (v, z)
        } else {
            self.plan(dist, rpm, ls)
        };
        let k = stages.len() - 1;
        self.log(&format!("plan {stages:?} rpm"), ts, pos, spd, None);

        let mut probing = !self.dir_ok && stages[0] > PROBE_RPM; // 連線後第一次移動先低速確認轉向
        let mut cmd = if probing { PROBE_RPM } else { stages[0] };
        let mut t_cmd = self.command(s * cmd as i64, 3)?;
        let ev = if probing { "probe" } else { "start" };
        self.log(ev, t_cmd, pos, spd, Some((s * cmd as i64) as i32));
        let mut ramp = Ramp::new(self.acc_rate(), self.dec_rate(), 0.0);
        ramp.set(t_cmd + self.lag_now, cmd);
        let mut settle_at = t_cmd + self.lag_now + cmd / ramp.acc + self.period;
        let mut fit = (!probing).then(|| Fit { t_c: t_cmd, v0: 0.0, c: cmd, pts: vec![(ts, pos)] });
        let mut fit_res: Option<(f64, f64)> = None;

        let t_begin = t_cmd;
        let timeout = self.time_budget(dist, &stages);
        let runaway = (2 * self.tol).max(3000) as f64;
        let guard = (5 * self.tol).max(3000);
        let start = pos;
        let (mut prog_pos, mut prog_t) = (pos, t_cmd);
        let ahead = if s > 0 { hi } else { lo };
        let mut best = pos; // 到過最遠的位置（判斷是不是被推回）
        let (mut stage, mut misses, mut low, mut back) = (0usize, 0, 0, 0);
        let mut slow_since: Option<f64> = None;
        let mut seen = false;
        let mut prev = (ts, pos);
        let mut h: Vec<(f64, i64)> = vec![(ts, pos)];
        let mut rem = dist;
        let mut first = true;
        let mut learn = false;
        let t_stop;

        loop {
            if self.aborted() {
                return Err(MoveErr::Aborted);
            }
            let now;
            if first {
                first = false; // 剛起步：先用起步前的位置判斷，很短的行程不能等到第一次取樣
                now = self.clock.now();
            } else {
                match self.sample(1) {
                    Ok(x) => {
                        (pos, spd, ts) = (x.pos, x.speed_reg, x.t);
                        misses = 0;
                    }
                    Err(e) => {
                        // 離換段點還很遠才再試一次，否則直接停
                        misses += 1;
                        let v = cmd.max(ramp.at(self.clock.now()));
                        let r = rem - cps(v) * (self.clock.now() - prev.0);
                        let danger = cps(v) * (COMM_TIMEOUT + 2.0 * self.period) + z[stage] + self.brake(v, stages[stage]);
                        if misses >= 2 || r <= danger {
                            return Err(e);
                        }
                        continue;
                    }
                }
                now = self.clock.now();
                rem = ((target - pos) * s) as f64;
                let step = (pos - prev.1) * s;
                let v_pos = vel(prev, (ts, pos));
                let v_mid = ramp.at((ts + prev.0) / 2.0);
                let prev_ts = prev.0;
                prev = (ts, pos);
                h.push(prev);
                if let Some(f) = &mut fit {
                    f.pts.push(prev);
                }

                // ---- 保護（全部用位置判斷）----
                if (pos - best) * s > 0 {
                    best = pos;
                }
                back = if step < -STALL_COUNTS { back + 1 } else { 0 };
                if rem > dist + runaway || back >= 2 || (best - pos) * s > 3000 {
                    return fault(if (best - start) * s > 3000 {
                        "移動到一半被推回／彈回：可能撞到機構端點，或驅動器警報放掉扭力。已停止，請看驅動器面板的警報碼。"
                    } else {
                        "方向異常：馬達往命令的反方向轉，已停止。請檢查驅動器的方向參數。"
                    });
                }
                if ahead.is_some_and(|a| (pos - a) * s > guard) {
                    return fault("超出軟體極限，已緊急停止。");
                }
                if now - t_begin > timeout {
                    return fault(format!("移動逾時（超過 {timeout:.1} 秒），已停止。"));
                }
                const STUCK: &str = "馬達沒有在動（撞到機構端點、卡住、伺服沒有 ON，或驅動器有警報），已停止。";
                if (pos - prog_pos).abs() > STALL_COUNTS {
                    (prog_pos, prog_t) = (pos, now);
                } else if now - prog_t > STALL_S {
                    return fault(STUCK);
                }
                // 只在模型轉速已穩定時判斷（加減速中模型和實際可能差很多）
                let flat = prev_ts >= settle_at - self.period && (v_mid - cmd).abs() <= 0.02 * cmd + 1.0;
                if flat && cmd >= 30.0 && v_pos >= 0.6 * cmd {
                    seen = true;
                }
                if seen && flat && cmd >= 30.0 && v_pos < 0.3 * cmd {
                    low += 1;
                    if low >= 2 {
                        return fault("馬達突然停住（撞到機構端點或卡住？），已停止。");
                    }
                } else {
                    low = 0;
                }
                if flat && v_pos < 0.5 * cmd {
                    let t0 = *slow_since.get_or_insert(prev_ts);
                    if now - t0 > if cmd >= 50.0 { 0.25 } else { 0.4 } {
                        if v_pos < 0.05 * cmd {
                            return fault(STUCK);
                        }
                        return fault(format!(
                            "馬達跟不上命令（命令 {cmd:.0} rpm，實際約 {v_pos:.0} rpm），已停止。可能碰到機構端點、卡住，或負載太大。"
                        ));
                    }
                } else {
                    slow_since = None;
                }

                // ---- 加速中：量測實際加速率與延遲，這次移動立刻採用 ----
                if stage == 0 {
                    if let Some(f) = &fit {
                        if let Some((rate, lag)) = Self::fit_ramp(f) {
                            let kk = rate * self.acc_ms / 1e6;
                            if within(kk, K_RANGE) && within(lag, LAG_RANGE) {
                                fit_res = Some((kk, lag));
                                (self.k_now, self.lag_now) = if f.pts.len() >= 6 {
                                    (kk, lag)
                                } else {
                                    (self.learned.k.min(kk), self.learned.lag.max(lag))
                                };
                                ramp = Ramp::new(rate, rate * self.acc_ms / self.dec_ms, f.v0);
                                ramp.set(f.t_c + lag, f.c);
                                settle_at = f.t_c + lag + (f.c - f.v0) / rate + self.period;
                                z = self.zones(&stages, ls);
                            }
                        }
                        if ts > settle_at + 0.02 {
                            self.commit_fit(fit_res);
                            fit = None;
                        }
                    }
                }
            }

            // ---- 換段／停止 ----
            let mut v_e = ramp.at(ts);
            let mut ext = None;
            if h.len() >= 3 {
                // 位置算出的速度明顯比模型快 → 驅動器沒跟上斜坡，用它才安全
                let (a, b) = (h[h.len() - 3], h[h.len() - 1]);
                let v_ext = vel(a, b) + v_e - ramp.at((a.0 + b.0) / 2.0);
                if v_ext > v_e * 1.05 + 20.0 {
                    v_e = v_ext;
                    ext = Some(v_ext);
                }
            }
            let horizon = (now - ts).max(0.0) + 1.5 * self.period;
            if rem <= 0.0 || (v_e > cmd + 2.0 && rem <= self.brake(v_e, cmd)) {
                t_stop = self.command(0, 3)?; // 已經過頭／一定會衝過頭 → 直接停
                self.log(&format!("overrun-stop (v {v_e:.0})"), t_stop, pos, spd, Some(0));
                break;
            }
            let (nxt, lg, rest) = if stage < k {
                (stages[stage + 1], self.lag_hi(), z[stage + 1] + cps(stages[stage + 1]) * self.hold(stage + 1 == k))
            } else {
                (0.0, ls, 0.0)
            };
            // 低速段實際速度明顯不正常（摩擦大、卡卡的）→ 用量到的速度算停止點
            let mut odd = None;
            if stage == k && k > 0 && h.len() >= 3 && h[h.len() - 3].0 >= settle_at - self.period {
                let v = vel(h[h.len() - 2], h[h.len() - 1]);
                // 積分補償會讓它慢慢回到命令轉速，往前估一點
                odd = (!within(v / cmd, (0.72, 1.3))).then_some(v + 0.35 * (cmd - v));
            }
            let vf = |t: f64| match ext {
                _ if odd.is_some() => odd.unwrap_or(cmd),
                Some(v0) if v0 < cmd => cmd.min(v0 + ramp.acc * (t - ts)),
                Some(v0) => cmd.max(v0 - ramp.dec * (t - ts)),
                None => ramp.at(t),
            };
            if let Some(dt) = self.time_to_zone(rem, ts, &vf, horizon, rest, lg, nxt) {
                let wait = ts + dt - self.clock.now();
                let why = if wait > 0.0 { "timed" } else { "now" };
                self.clock.sleep(wait.min(0.2));
                if stage == k {
                    t_stop = self.command(0, 3)?;
                    // 低速段真的在跑、而且是「邊動邊降下來」的 → 拿來學停止延遲
                    if !coarse && k > 0 && h.len() >= 3 && h[h.len() - 3].0 >= settle_at - self.period {
                        learn = within(vel(h[h.len() - 3], h[h.len() - 1]) / cmd, (0.65, 1.3));
                    }
                    self.log(&format!("stop ({why})"), t_stop, pos, spd, Some(0));
                    break;
                }
                if fit.take().is_some() {
                    self.commit_fit(fit_res); // 還在加速就要減速（短行程）
                }
                stage += 1;
                cmd = stages[stage];
                (seen, slow_since) = (false, None);
                match self.command(s * cmd as i64, 1) {
                    Ok(t) => t_cmd = t,
                    Err(_) => {
                        t_stop = self.command(0, 3)?; // 降速命令送不出去 → 直接停，之後再修正
                        break;
                    }
                }
                ramp.set(t_cmd + fit_res.map_or(self.learned.lag, |r| r.1), cmd);
                self.log(&format!("stage{stage} ({why} v {v_e:.0})"), t_cmd, pos, spd, Some((s * cmd as i64) as i32));
                settle_at = t_cmd + self.learned.lag + (v_e - cmd).max(0.0) / ramp.dec + self.period;
            } else if probing && (pos - start) * s > 300 {
                probing = false; // 轉向 OK → 加到巡航速度
                (seen, slow_since) = (false, None);
                self.dir_ok = true;
                cmd = stages[stage];
                t_cmd = self.command(s * cmd as i64, 3)?;
                ramp.set(t_cmd + self.lag_now, cmd);
                self.log("cruise", t_cmd, pos, spd, Some((s * cmd as i64) as i32));
                settle_at = t_cmd + self.lag_now + (cmd - PROBE_RPM) / ramp.acc + self.period;
                fit = Some(Fit { t_c: t_cmd, v0: PROBE_RPM, c: cmd, pts: vec![(ts, pos)] });
            }
        }

        let v_stop = if learn { cmd } else { ramp.at(t_stop).max(1.0) };
        let at_stop = pos as f64 + s as f64 * cps(v_stop) * (t_stop - ts);
        let end = self.settle(t_stop + ls + v_stop / ramp.dec)?;
        if (end - start) * s > 300 {
            self.dir_ok = true;
        }
        if learn {
            // 用實際滑行量修正停止延遲（單次最多採信 ±10 ms）
            let obs = ((end as f64 - at_stop) * s as f64 - self.brake(v_stop, 0.0)) / cps(v_stop);
            let new = (ls + 0.3 * (obs - ls).clamp(-0.01, 0.01)).clamp(LAG_RANGE.0, LAG_RANGE.1);
            self.learned.lag_stop[di] = new;
            let t = self.clock.now();
            self.log(&format!("lag_stop {:.1}ms -> {:.1}ms", obs * 1e3, new * 1e3), t, end, 0, None);
        }
        if ahead.is_some_and(|a| (end - a) * s > guard) {
            return fault("停下的位置超出軟體極限！");
        }
        Ok(end)
    }

    /// 等馬達停穩（只看位置）：預計停下的時間之後，連續兩次取樣幾乎不變
    fn settle(&mut self, t_quiet: f64) -> Res<i64> {
        let t_end = self.clock.now() + self.settle_limit;
        let mut prev: Option<Sample> = None;
        loop {
            let x = self.sample(3)?;
            if prev.is_some_and(|p| p.t >= t_quiet - 0.01 && (x.pos - p.pos).abs() <= 30) {
                return Ok(x.pos);
            }
            prev = Some(x);
            if self.clock.now() > t_end {
                return fault(format!("已送停止命令，但馬達 {} 秒後仍在移動！", self.settle_limit));
            }
        }
    }
}
