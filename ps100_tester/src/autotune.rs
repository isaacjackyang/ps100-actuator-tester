//! 一鍵 Auto-tune 剛性：在 A/B 範圍內來回動，逐級調硬速度環（PA5 比例增益↑、PA6 積分時間↓），
//! 出現振動或定位變差就停，只從「兩倍增益也測過沒問題」的等級裡選定位最快的一級（6 dB 增益餘量）。
//!
//! 判斷依據：編碼器位置（約 28 ms 一筆），加上麥克風和加速度計（有開的話）。
//! 聲音和加速度是和「原本增益」的同一套動作比較，所以不需要先錄基準；有錄的話連原本的增益也能檢查。
use crate::clock::Clock;
use crate::geo::{Geo, CPR};
use crate::motion::{Learned, Motion, MoveErr, MoveResult, TraceRow};
use crate::sensor::{alarms, Sensors};
use crate::util::{append_csv, csv_row, Lock};
use crate::vibe::{cruise, measure, Cruise, Spectra, Vib};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

pub const PA_KP: u16 = 5;
pub const PA_TI: u16 = 6;
/// 每一級的倍率：2 的立方根，每三級剛好一倍（驗證餘量時正好對得上）
pub const RATIO: f64 = 1.259_921_05;
pub const MAX_KP: i32 = 1500;
/// 一次最多試到原本的幾倍
const MAX_RISE: f64 = 4.0;
pub const MIN_TI: i32 = 10;
/// A/B 行程至少要這麼長才能調
pub const MIN_SPAN: f64 = 20.0;
/// 靜止時位置跳動超過這個就當成振動（實機正常 ≤ 4 counts；40 counts ≈ 0.003 mm @導程 10）
const VIB_COUNTS: f64 = 40.0;
/// 等速低速跑的位置跳動：超過「最平順那一級」的這個倍數（而且超過下限）就當成振盪
const ROUGH_RATIO: f64 = 1.8;
const ROUGH_COUNTS: f64 = 70.0;
const ROUGH_RPM: f64 = 30.0;
/// 出問題的增益（或試過最高的增益）× 這個 = 可以用的上限
const MARGIN: f64 = 0.5;

/// 從 base 起算第 r 倍剛性的 (PA5, PA6)
pub fn gains(base: (i32, i32), r: f64) -> (i32, i32) {
    let kp = (base.0 as f64 * r).round().clamp(5.0, MAX_KP.max(base.0) as f64) as i32;
    let ti = (base.1 as f64 / r).round().clamp(MIN_TI.min(base.1) as f64, 1000.0) as i32;
    (kp, ti)
}

#[derive(Clone, Debug, PartialEq)]
pub enum State {
    Running,
    Good,
    Vibrates,
    /// 沒有明顯振動，但定位比較軟的等級差很多
    Worse,
    Fault(String),
    /// 第一次覺得有問題，但馬上重測是正常的（旁邊的聲音，或剛好多修正幾次）
    Retested,
}

#[derive(Clone, Debug)]
pub struct Level {
    pub kp: i32,
    pub ti: i32,
    pub state: State,
    /// 靜止時位置跳動（峰對峰 counts，取最大）
    pub vib: f64,
    /// 等速低速跑的位置跳動（counts RMS）
    pub rough: f64,
    /// 剛降到低速時，實際轉速 ÷ 命令轉速（越接近 1 越硬）
    pub follow: Option<f64>,
    pub inpos_s: f64,
    pub err_rms: f64,
    pub err_max: f64,
    /// 麥克風、加速度計：和正常相比最大幾倍（已扣掉增益變大本來就會變吵的部分）
    pub ear: [Option<f32>; 2],
    /// 聲音或加速度判定有振動的說明
    pub why: String,
    by_ear: bool,
    learned: Learned,
}

impl Level {
    pub fn state_text(&self) -> String {
        match &self.state {
            State::Good => "正常".into(),
            State::Vibrates => "振動".into(),
            State::Worse => "定位變差".into(),
            State::Fault(e) => format!("異常：{e}"),
            State::Retested => "有雜音，重測正常".into(),
            State::Running => String::new(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct TuneRun {
    pub started: String,
    pub before: (i32, i32),
    pub after: Option<(i32, i32)>,
    pub levels: Vec<Level>,
    pub now: String,
    /// None = 進行中；Some = 結論或失敗原因
    pub ended: Option<String>,
    pub ok: bool,
    pub csv: PathBuf,
}

pub struct TuneJob {
    pub geo: Geo,
    pub p1: i64,
    pub p2: i64,
    pub lo: Option<i64>,
    pub hi: Option<i64>,
    pub rpm: i32,
    pub ears: Arc<Sensors>,
}

impl TuneJob {
    /// 用 A/B 中間最多 50 mm 的範圍
    pub fn new(geo: Geo, a: i64, b: i64, rpm: i32) -> Result<TuneJob, String> {
        let span = geo.mm(a) - geo.mm(b);
        if span < MIN_SPAN {
            return Err(format!("A、B 點至少要相距 {MIN_SPAN} mm 才能 Auto-tune（現在 {span:.1} mm）"));
        }
        let (mid, half) = ((geo.mm(a) + geo.mm(b)) / 2.0, (span * 0.4).min(25.0));
        let (lo, hi) = geo.bounds(Some(a), Some(b));
        Ok(TuneJob { p1: geo.raw(mid - half), p2: geo.raw(mid + half), lo, hi, rpm, geo, ears: Sensors::none() })
    }
    pub fn stroke(&self) -> f64 {
        self.geo.dmm(self.p2 - self.p1).abs()
    }
}

pub fn read_pa(m: &mut Motion, n: u16) -> Result<i32, MoveErr> {
    let mut last = String::new();
    for _ in 0..3 {
        match m.link.read(n, 1) {
            Ok(r) => return Ok(r.vals[0] as i32),
            Err(e) => last = e.to_string(),
        }
    }
    Err(MoveErr::Comm(format!("讀 PA{n} 失敗：{last}")))
}

/// 寫參數並讀回確認
pub fn write_pa(m: &mut Motion, n: u16, v: i32) -> Result<(), MoveErr> {
    let mut last = String::new();
    for _ in 0..3 {
        // 回應掉了也可能已經寫進去，所以一律以讀回的值為準
        let w = m.link.write(n, v as i16);
        last = match (read_pa(m, n), w) {
            (Ok(x), _) if x == v => return Ok(()),
            (_, Err(e)) => e.to_string(),
            (Ok(x), _) => format!("寫入 {v} 但讀回 {x}"),
            (Err(e), _) => e.to_string(),
        };
    }
    Err(MoveErr::Comm(format!("寫 PA{n} 失敗：{last}")))
}

/// 換增益。調硬時先加比例再縮積分，調軟時相反：過程中不會經過更不穩的組合
pub fn set_gains(m: &mut Motion, to: (i32, i32)) -> Result<(), MoveErr> {
    if to.0 >= read_pa(m, PA_KP)? {
        write_pa(m, PA_KP, to.0)?;
        write_pa(m, PA_TI, to.1)
    } else {
        write_pa(m, PA_TI, to.1)?;
        write_pa(m, PA_KP, to.0)
    }
}

type OnMove<'a> = &'a mut dyn FnMut(&TuneRun, &str, Option<&MoveResult>, Vec<TraceRow>);

struct Tuner<'a> {
    m: &'a mut Motion,
    clock: Arc<dyn Clock>,
    job: &'a TuneJob,
    run: &'a mut TuneRun,
    on: OnMove<'a>,
    /// 聲音、加速度的正常值，和它是在 PA5 多少時量的
    refs: Option<(i32, [Option<Spectra>; 2])>,
}

/// 執行 Auto-tune。不管成功、失敗、停止，回傳時驅動器一定是「選定值」或「原值」，
/// 只有通訊斷掉、寫不回去時例外（錯誤訊息會講明）
pub fn autotune(m: &mut Motion, clock: Arc<dyn Clock>, job: &TuneJob, run: &mut TuneRun, on: OnMove) -> Result<(), MoveErr> {
    let limit = std::mem::replace(&mut m.settle_limit, 0.6);
    let learned = m.learned;
    // 有錄過基準就用來檢查原本的增益；之後改和原本的增益比
    let refs = job.ears.refs();
    let kp0 = job.ears.base.lk().as_ref().map_or(1, |b| b.gains.0);
    let refs = refs.iter().any(Option::is_some).then_some((kp0, refs));
    let mut t = Tuner { m, clock, job, run, on, refs };
    let r = t.go();
    t.m.guard = None;
    t.m.settle_limit = limit;
    t.m.trace = None;
    match r {
        Ok(()) => {
            t.run.ok = true;
            Ok(())
        }
        Err(e) => {
            t.m.safe_stop();
            t.m.learned = learned;
            let before = t.run.before;
            let back = set_gains(t.m, before);
            let tail = match &back {
                Ok(()) => format!("PA5/PA6 已還原成 {}/{}", before.0, before.1),
                Err(x) => format!("還原 PA5/PA6 失敗（{x}）！驅動器可能停在調整中的值，重新連線後請按「還原」（原值 {}/{}）", before.0, before.1),
            };
            t.run.ended = Some(format!("{e}。{tail}"));
            if back.is_err() {
                return Err(MoveErr::Comm(format!("{e}。{tail}")));
            }
            Err(e)
        }
    }
}

impl Tuner<'_> {
    fn note(&mut self, s: String) {
        self.run.now = s;
        (self.on)(self.run, "", None, vec![]);
    }

    /// 移動一次，停下後再取樣 n 筆看有沒有跳動。回傳 (結果, 取樣, 靜止跳動)
    fn mv(&mut self, target: i64, rpm: i32, label: &str, kp: i32, n: u32) -> Result<(MoveResult, Vec<TraceRow>, f64), MoveErr> {
        self.m.trace = Some(vec![]);
        let mark = self.job.ears.mark();
        let r = self.m.move_to(target, rpm, self.job.lo, self.job.hi);
        let tr = self.m.trace.take().unwrap_or_default();
        (self.on)(self.run, label, r.as_ref().ok(), tr.clone());
        let still = if r.is_ok() { Some(self.m.still_noise(n)) } else { None };
        if !matches!(r, Err(MoveErr::Aborted | MoveErr::Comm(_))) {
            let wave = cruise(&tr, 1e6 / self.m.acc_ms * self.m.learned.k);
            self.chart(label, kp, mark, still.as_ref().and_then(|s| s.as_ref().ok()).copied(), wave, None);
        }
        Ok((r?, tr, still.unwrap_or(Ok(0.0))?))
    }

    /// 停著聽 n 筆，也記進圖表：尖叫常常一換增益、還沒動就開始了
    fn quiet(&mut self, label: &str, kp: i32, n: u32) -> Result<f64, MoveErr> {
        let mark = self.job.ears.mark();
        let r = self.m.still_noise(n);
        if !matches!(r, Err(MoveErr::Aborted | MoveErr::Comm(_))) {
            self.chart(label, kp, mark, r.as_ref().ok().copied(), None, None);
        }
        r
    }

    /// 記進檢測圖表。增益變大本來就會變吵，正常值跟著放大，圖上的門檻才會是同一條
    fn chart(&self, label: &str, kp: i32, mark: [u64; 2], still: Option<f64>, wave: Option<Cruise>, rough: Option<(f64, f64)>) {
        let ears = &self.job.ears;
        let k = self.louder(kp) as f32;
        let refs = self.refs.as_ref().map_or([None, None], |r| r.1.clone());
        let mut ev = ears.evidence(mark, &refs);
        for (m, e) in ev.iter_mut().flatten() {
            m.ratio = m.ratio.map(|r| r / k);
            e.normal.iter_mut().flatten().for_each(|x| *x *= k);
        }
        let mut v = Vib { still, cruise: wave.as_ref().map(|w| (w.0, w.1)), ch: ev.clone().map(|e| e.map(|e| e.0)), flags: vec![] };
        if let Some(s) = still.filter(|s| *s > VIB_COUNTS) {
            v.flags.push(format!("編碼器：停止後位置還在跳動 {s:.0} counts"));
        }
        if let (Some((_, x)), Some((n, lim))) = (v.cruise, rough.filter(|r| v.cruise.is_some_and(|c| c.1 > r.1))) {
            v.flags.push(format!("編碼器：低速等速時位置跳動 {x:.0} counts（正常約 {n:.0}，門檻 {lim:.0}）"));
        }
        v.flags.extend(alarms(&v.ch, ears.cfg().sens));
        ears.add_move(label, &v, &ev, &wave, Some((VIB_COUNTS, rough)));
    }

    /// 測一級。Err 只有「停止」和「通訊失敗」；振動、移動異常記在 state
    fn level_once(&mut self, g: (i32, i32)) -> Result<Level, MoveErr> {
        let mut l = Level {
            kp: g.0,
            ti: g.1,
            state: State::Running,
            vib: 0.0,
            rough: 0.0,
            follow: None,
            inpos_s: 0.0,
            err_rms: 0.0,
            err_max: 0.0,
            ear: [None; 2],
            why: String::new(),
            by_ear: false,
            learned: self.m.learned,
        };
        self.run.levels.push(l.clone());
        let i = self.run.levels.len() - 1;
        self.note(format!("測試第 {} 級：PA5 = {}、PA6 = {}", i + 1, g.0, g.1));
        set_gains(self.m, g)?;
        let mark = self.job.ears.mark();
        let hit = self.arm_guard(g.0, mark);
        let r = self.measure(&mut l, mark);
        self.m.guard = None;
        let good = || self.run.levels[..i].iter().filter(|x| x.state == State::Good);
        let best_t = good().map(|x| x.inpos_s).fold(f64::MAX, f64::min);
        let worse = l.inpos_s > 1.3 * best_t || good().next().is_some_and(|b| l.err_rms > (2.0 * b.err_rms).max(0.02));
        l.state = match r {
            Ok(true) if worse => State::Worse,
            Ok(true) => State::Good,
            Ok(false) => State::Vibrates,
            Err(MoveErr::Fault(e)) if hit.load(Ordering::SeqCst) => {
                self.ear(&mut l, mark);
                (l.why, l.by_ear) = (e, true);
                State::Vibrates
            }
            Err(MoveErr::Fault(e)) if e.contains("仍在移動") => State::Vibrates,
            Err(MoveErr::Fault(e)) => State::Fault(e),
            Err(e) => {
                l.state = State::Fault(e.to_string());
                self.run.levels[i] = l;
                return Err(e);
            }
        };
        l.learned = self.m.learned;
        self.run.levels[i] = l.clone();
        self.save(&l);
        // 之後都和「測過正常、最軟的一級」比
        if l.state == State::Good && self.refs.as_ref().is_none_or(|r| i == 0 || l.kp < r.0) {
            self.refs = Some((l.kp, self.job.ears.learn(mark)));
        }
        Ok(l)
    }

    /// 測一級；有疑問時馬上再測一次確認（可能是旁邊的聲音，或剛好多修正了幾次）
    fn level(&mut self, g: (i32, i32)) -> Result<Level, MoveErr> {
        let l = self.level_once(g)?;
        if !(l.state == State::Worse || l.state == State::Vibrates && l.by_ear) {
            return Ok(l);
        }
        self.m.safe_stop();
        self.clock.sleep(0.5);
        let i = self.run.levels.len() - 1;
        if l.by_ear {
            self.wait_quiet()?;
        }
        let l = self.level_once(g)?;
        if l.state == State::Good {
            self.run.levels[i].state = State::Retested;
        }
        Ok(l)
    }

    /// 退回確定正常的增益、停著聽：還是很吵就代表聲音不是馬達來的，等它停
    fn wait_quiet(&mut self) -> Result<(), MoveErr> {
        let Some(g) = self.run.levels.iter().rev().find(|l| l.state == State::Good).map(|l| (l.kp, l.ti)) else { return Ok(()) };
        set_gains(self.m, g)?;
        self.clock.sleep(0.4);
        for _ in 0..30 {
            let mark = self.job.ears.mark();
            self.m.still_noise(16)?;
            let refs = self.refs.as_ref().map_or([None, None], |r| r.1.clone());
            if alarms(&self.job.ears.measure(mark, &refs), self.job.ears.cfg().sens).is_empty() {
                return Ok(());
            }
            self.note("馬達停著也聽得到很大的聲音，應該是旁邊的聲音，等它停…".into());
        }
        Err(MoveErr::Fault("馬達停著時旁邊一直有很大的聲音，沒辦法判斷。請等安靜再試，或先關掉麥克風".into()))
    }

    /// 增益變大，正常的電流聲也會跟著變大，門檻要一起放寬
    fn louder(&self, kp: i32) -> f64 {
        self.refs.as_ref().map_or(1.0, |r| (kp as f64 / r.0 as f64).max(1.0))
    }

    /// 移動中也一直聽，持續有異常就馬上停
    fn arm_guard(&mut self, kp: i32, mark: [u64; 2]) -> Arc<AtomicBool> {
        let hit = Arc::new(AtomicBool::new(false));
        let Some((_, refs)) = self.refs.clone() else { return hit };
        let (ears, k, h) = (self.job.ears.clone(), self.job.ears.cfg().sens * self.louder(kp), hit.clone());
        self.m.guard = Some(Box::new(move || {
            let m = [0, 1].map(|i| {
                let need = ears.info(i).filter(|_| ears.on(i))?.need;
                measure(&ears.tail(i, mark, need), refs[i].as_ref(), need)
            });
            let why = alarms(&m, k).into_iter().next()?;
            h.store(true, Ordering::SeqCst);
            Some(why)
        }));
        hit
    }

    /// 這一級到目前為止，聲音和加速度有沒有異常
    fn ear(&self, l: &mut Level, mark: [u64; 2]) -> bool {
        let Some((_, refs)) = &self.refs else { return false };
        let k = self.louder(l.kp);
        let m = self.job.ears.measure(mark, refs);
        for (a, x) in l.ear.iter_mut().zip(&m) {
            if let Some(r) = x.and_then(|x| x.ratio) {
                *a = Some(a.unwrap_or(0.0).max(r / k as f32));
            }
        }
        let a = alarms(&m, self.job.ears.cfg().sens * k);
        (l.why, l.by_ear) = (a.join("；"), !a.is_empty());
        l.by_ear
    }

    /// Ok(false) = 有振動
    fn measure(&mut self, l: &mut Level, mark: [u64; 2]) -> Result<bool, MoveErr> {
        let tag = format!("AutoTune PA5={} PA6={}", l.kp, l.ti);
        let ok = |s: &mut Self, l: &mut Level, still: f64| {
            l.vib = l.vib.max(still);
            l.vib <= VIB_COUNTS && !s.ear(l, mark)
        };
        // 先靜止看，再慢慢動一下，沒問題才用正常速度
        let x = self.quiet(&format!("{tag} 停著"), l.kp, 14)?;
        if !ok(self, l, x) {
            return Ok(false);
        }
        let x = self.mv(self.job.p1, 300.min(self.job.rpm), &format!("{tag} 慢速"), l.kp, 10)?.2;
        if !ok(self, l, x) {
            return Ok(false);
        }
        // 低速等速跑一小段（來回各一次），看有沒有振盪
        let dir = (self.job.p2 - self.job.p1).signum();
        let secs = (0.4 * self.job.stroke() / self.job.geo.rpm_to_mms(ROUGH_RPM).abs() - 0.3).clamp(0.3, 0.8);
        for d in [dir, -dir] {
            let x = self.m.steady_run(d, ROUGH_RPM, secs, self.job.lo, self.job.hi)?;
            l.rough = l.rough.max(x);
        }
        let smooth = self.run.levels.iter().filter(|x| x.state == State::Good).map(|x| x.rough).reduce(f64::min);
        let lim = smooth.map(|b| (b, (ROUGH_RATIO * b).max(ROUGH_COUNTS)));
        let slow = self.job.ears.mark();
        let x = self.m.still_noise(6)?;
        self.chart(&format!("{tag} 低速等速"), l.kp, slow, Some(x), Some((ROUGH_RPM as f64, l.rough, vec![])), lim);
        if !ok(self, l, x) || lim.is_some_and(|b| l.rough > b.1) {
            return Ok(false);
        }
        let (mut t, mut e2, mut follow, mut n) = (0.0, 0.0, vec![], 0.0);
        for k in 0..8 {
            let target = if k % 2 == 0 { self.job.p2 } else { self.job.p1 };
            let (r, tr, x) = self.mv(target, self.job.rpm, &format!("{tag} 第 {} 趟", k + 1), l.kp, 6)?;
            if !ok(self, l, x) {
                return Ok(false);
            }
            if k < 2 {
                continue; // 前兩趟讓程式適應新的停止延遲，不列入
            }
            let e = self.job.geo.dmm(r.end - r.target).abs();
            t += r.inpos_s.unwrap_or(r.total_s + 0.5);
            e2 += e * e;
            l.err_max = l.err_max.max(e);
            follow.extend(creep_follow(&tr));
            n += 1.0;
        }
        l.inpos_s = t / n;
        l.err_rms = (e2 / n).sqrt();
        l.follow = (!follow.is_empty()).then(|| follow.iter().sum::<f64>() / follow.len() as f64);
        Ok(true)
    }

    fn save(&self, l: &Level) {
        let st = l.state_text();
        let row = [
            l.kp.to_string(), l.ti.to_string(), st, format!("{:.0}", l.vib), format!("{:.0}", l.rough),
            l.follow.map_or(String::new(), |f| format!("{f:.3}")),
            format!("{:.3}", l.inpos_s), format!("{:.4}", l.err_rms), format!("{:.4}", l.err_max),
            l.ear[0].map_or(String::new(), |r| format!("{r:.2}")), l.ear[1].map_or(String::new(), |r| format!("{r:.2}")), l.why.clone(),
        ];
        let _ = append_csv(&self.run.csv, "PA5,PA6,結果,靜止跳動 counts,低速跳動 counts,低速跟隨率,平均到位時間 s,誤差 RMS mm,最大誤差 mm,麥克風倍數,加速度倍數,說明", &csv_row(&row));
    }

    /// 測過有問題的等級裡最軟的（太軟推不動的不算）
    fn lowest_bad(&self) -> Option<i32> {
        self.run.levels.iter().filter(|l| matches!(l.state, State::Vibrates | State::Worse)).map(|l| l.kp).min()
    }

    /// 一次軟一半，找出不振動的一級。None = 原本的增益其實沒問題，或再軟就推不動了
    fn softer(&mut self, base: &Level) -> Result<Option<Level>, MoveErr> {
        // 低速跳動偏大、要和更軟的一級比較才能判斷的那一級
        let mut doubt = Some(base.clone()).filter(|b| b.state == State::Good);
        let mut r = MARGIN;
        for _ in 0..4 {
            let g = gains(self.run.before, r);
            r *= MARGIN;
            self.retreat(g)?;
            let l = self.level(g)?;
            match l.state {
                State::Good => {}
                State::Fault(_) => break, // 太軟，推不動
                _ => {
                    doubt = None;
                    continue;
                }
            }
            if let Some(d) = doubt.take() {
                if d.rough <= (ROUGH_RATIO * l.rough).max(ROUGH_COUNTS) {
                    // 調軟也沒有比較平順 → 是摩擦粗糙，不是振盪
                    doubt = Some(d);
                    break;
                }
                for x in self.run.levels.iter_mut().filter(|x| x.kp == d.kp) {
                    x.state = State::Vibrates;
                }
            }
            if l.rough <= ROUGH_COUNTS {
                return Ok(Some(l));
            }
            doubt = Some(l);
        }
        if doubt.is_some() {
            self.retreat(doubt.as_ref().map_or(self.run.before, |d| (d.kp, d.ti)))?;
        }
        Ok(doubt.filter(|d| d.kp != self.run.before.0))
    }

    /// 振動或異常：立刻換回安全的增益並等它停下來
    fn retreat(&mut self, g: (i32, i32)) -> Result<(), MoveErr> {
        self.m.safe_stop();
        set_gains(self.m, g)?;
        self.clock.sleep(0.3);
        for _ in 0..5 {
            if self.m.still_noise(8)? <= VIB_COUNTS {
                return Ok(());
            }
        }
        Err(MoveErr::Fault("換回較軟的增益後仍然有振動".into()))
    }

    fn go(&mut self) -> Result<(), MoveErr> {
        let before = (read_pa(self.m, PA_KP)?, read_pa(self.m, PA_TI)?);
        self.run.before = before;
        let base = self.level(before)?;
        if let State::Fault(e) = &base.state {
            return Err(MoveErr::Fault(format!("用原本的增益移動就有問題，沒有調整：{e}")));
        }
        let base_ok = base.state == State::Good;
        // 原本的增益有問題，或低速跳動偏大（可能是振盪，也可能只是摩擦粗糙）：先往軟的方向比較
        let softer = if base_ok && base.rough <= ROUGH_COUNTS { None } else { self.softer(&base)? };
        let base_ok = base_ok && softer.is_none();
        let start = match softer {
            Some(l) => l,
            None if base_ok => base.clone(),
            None => return Err(MoveErr::Fault("找不到不振動的增益，請檢查機構（皮帶、聯軸器、固定螺絲）".into())),
        };
        // 從 start 逐級調硬，找出開始有問題的地方
        let from = (start.kp, start.ti);
        let mut unstable = self.lowest_bad();
        let mut good = vec![start];
        let mut r = RATIO;
        loop {
            let g = gains(from, r);
            let end = unstable.map_or(r > MAX_RISE * 1.01, |u| g.0 as f64 >= u as f64 * 0.99);
            if end || Some(g.0) == good.last().map(|l| l.kp) {
                break;
            }
            let l = self.level(g)?;
            if l.state != State::Good {
                unstable = Some(l.kp);
                let safe = good.last().map_or(from, |l| (l.kp, l.ti));
                // 退回上一級；真的需要的話再退到更軟的
                if self.retreat(safe).is_err() {
                    self.retreat(from)?;
                }
                break;
            }
            good.push(l);
            r *= RATIO;
        }
        let top = unstable.unwrap_or_else(|| good.last().map_or(0, |l| l.kp));
        let limit = top as f64 * MARGIN;
        let usable: Vec<&Level> = good.iter().filter(|l| l.kp as f64 <= limit * 1.005).collect();
        let pick = match choose(&usable) {
            Some(l) => l.clone(),
            None if base_ok => base.clone(), // 原值本來就能正常用：餘量不夠也不擅自調軟
            None => {
                // 量過的等級餘量都不夠：直接測「剛好一半」的那一級
                let g = gains(from, limit / from.0 as f64);
                self.retreat(g)?;
                let l = self.level(g)?;
                if l.state != State::Good {
                    return Err(MoveErr::Fault("找不到有足夠餘量又能正常移動的增益，請檢查機構（皮帶、聯軸器、固定螺絲）".into()));
                }
                l
            }
        };
        self.note(format!("套用 PA5 = {}、PA6 = {}，再確認一次", pick.kp, pick.ti));
        self.m.learned = pick.learned;
        self.retreat((pick.kp, pick.ti))?;
        let mark = self.job.ears.mark();
        for (k, p) in [self.job.p2, self.job.p1].into_iter().enumerate() {
            if self.mv(p, self.job.rpm, &format!("AutoTune 確認 {}", k + 1), pick.kp, 10)?.2 > VIB_COUNTS {
                return Err(MoveErr::Fault("確認時又出現振動".into()));
            }
            let mut l = pick.clone();
            if self.ear(&mut l, mark) {
                return Err(MoveErr::Fault(format!("確認時又出現振動（{}）", l.why)));
            }
        }
        self.run.after = Some((pick.kp, pick.ti));
        let pc = |f: Option<f64>| f.map_or("—".to_string(), |f| format!("{:.0}%", f * 100.0));
        // 是聲音或加速度發現的，就說清楚
        let heard = unstable.and_then(|u| self.run.levels.iter().rev().find(|l| l.kp == u && l.by_ear)).map_or(String::new(), |l| format!("（{}）", l.why));
        let why = match unstable {
            Some(u) if base_ok => format!("PA5 = {u} 開始振動或變差{heard}，選一半以下留餘量"),
            Some(u) => format!("原本的增益有振動，已調軟；PA5 = {u} 就會開始振動{heard}"),
            None => format!("一路試到 PA5 = {top} 都正常，選一半以下留餘量"),
        };
        self.run.ended = Some(if (pick.kp, pick.ti) == before {
            let reason = match unstable {
                Some(u) if before.0 as f64 > limit * 1.005 => format!("PA5 = {u} 就開始振動或變差{heard}，離原值不到一倍，不適合再調硬"),
                Some(u) => format!("再調硬沒有明顯變快（PA5 = {u} 開始振動或變差{heard}）"),
                None => "再調硬沒有明顯變快".into(),
            };
            format!("維持原值 PA5/PA6 = {}/{}：{reason}", before.0, before.1)
        } else {
            format!(
                "PA5 {} → {}、PA6 {} → {}。平均到位時間 {:.2} → {:.2} 秒，低速跟隨率 {} → {}（{why}）",
                before.0, pick.kp, before.1, pick.ti, base.inpos_s, pick.inpos_s, pc(base.follow), pc(pick.follow)
            )
        });
        Ok(())
    }
}

/// 分數 = 到位時間（秒）+ 誤差懲罰（0.01 mm 當 0.05 秒）。差不到 3% 就選比較軟的
fn choose<'a>(v: &[&'a Level]) -> Option<&'a Level> {
    let score = |l: &Level| l.inpos_s + 5.0 * l.err_rms;
    let best = v.iter().map(|l| score(l)).fold(f64::MAX, f64::min);
    v.iter().find(|l| score(l) <= best * 1.03).copied()
}

/// 從取樣紀錄算「剛降到低速的前幾個取樣，實際轉速 ÷ 命令」
fn creep_follow(tr: &[TraceRow]) -> Option<f64> {
    let stop = tr.iter().rposition(|r| r.event.starts_with("stop"))?;
    let st = tr[..stop].iter().rposition(|r| r.event.starts_with("stage"))?;
    let (cmd, t0) = (tr[st].cmd?.abs() as f64, tr[st].t + 0.05);
    let s: Vec<&TraceRow> = tr[st..stop].iter().filter(|r| r.event == "sample" && r.t >= t0).take(4).collect();
    let (a, b) = (s.first()?, s.last()?);
    (s.len() >= 3).then(|| (b.pos - a.pos).abs() as f64 / (b.t - a.t) * 60.0 / CPR / cmd)
}
