//! 振動分析（純計算，不碰硬體）：FFT 頻帶、和基準比較、判斷。
//!
//! 判斷方式：某個頻帶的強度「連續 0.25 秒以上」都超過正常時的好幾倍，才算振動。
//! 正常時的強度依馬達轉速分級，因為轉得快本來就比較吵。
use crate::geo::CPR;
use crate::motion::TraceRow;
use crate::util::write_atomic;
use serde::{Deserialize, Serialize};
use std::path::Path;

pub const BASE_FILE: &str = "vibration_baseline.json";
/// 要持續這麼久才算（說話聲、碰撞聲通常不會固定在同一個頻率這麼久）
const HOLD_S: f64 = 0.25;
/// 轉速分級的上限（rpm）；第 0 級 = 靜止
pub const CLASSES: [f64; 8] = [10.0, 150.0, 400.0, 800.0, 1200.0, 1600.0, 2200.0, f64::MAX];
/// 編碼器靜止跳動：沒有基準時的門檻（counts）
pub const STILL_LIMIT: f64 = 40.0;

pub fn class(rpm: f64) -> usize {
    CLASSES.iter().position(|c| rpm.abs() < *c).unwrap_or(CLASSES.len() - 1)
}

/// 原地 FFT（長度必須是 2 的次方）
pub fn fft(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    assert!(n.is_power_of_two() && im.len() == n);
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let (s, c) = (-2.0 * std::f64::consts::PI / len as f64).sin_cos();
        for start in (0..n).step_by(len) {
            let (mut wr, mut wi) = (1.0, 0.0);
            for k in start..start + len / 2 {
                let m = k + len / 2;
                let (tr, ti) = (re[m] * wr - im[m] * wi, re[m] * wi + im[m] * wr);
                (re[m], im[m]) = (re[k] - tr, im[k] - ti);
                re[k] += tr;
                im[k] += ti;
                (wr, wi) = (wr * c - wi * s, wr * s + wi * c);
            }
        }
        len *= 2;
    }
}

/// 一小段時間（約 0.1 秒）的頻譜
#[derive(Clone, Debug)]
pub struct Frame {
    /// 這段時間附近的最高轉速
    pub rpm: f64,
    /// 每個頻帶的強度（RMS）
    pub band: Vec<f32>,
    /// 每個頻帶裡最強的頻率
    pub hz: Vec<f32>,
    /// 全部頻帶合計（RMS）
    pub level: f32,
}

/// 把連續的取樣切成一段一段算頻譜
pub struct Analyzer {
    pub fs: f64,
    n: usize,
    hop: usize,
    win: Vec<f64>,
    /// 每個頻帶的 FFT 格子範圍
    bins: Vec<(usize, usize)>,
    pub centers: Vec<f32>,
    buf: Vec<[f32; 3]>,
    rpm: f64,
}

impl Analyzer {
    /// lo、hi：要看的頻率範圍
    pub fn new(fs: f64, lo: f64, hi: f64) -> Analyzer {
        let n = ((fs * 0.08).ceil() as usize).next_power_of_two().max(32);
        let df = fs / n as f64;
        let end = ((hi.min(0.45 * fs)) / df) as usize;
        let mut k = ((lo / df).ceil() as usize).max(2);
        let (mut bins, mut centers) = (vec![], vec![]);
        while k < end {
            let e = ((k as f64 * 2f64.powf(1.0 / 6.0)).round() as usize).max(k + 1).min(end);
            bins.push((k, e));
            centers.push(((k + e - 1) as f64 / 2.0 * df) as f32);
            k = e;
        }
        let win = (0..n).map(|i| 0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / n as f64).cos()).collect();
        Analyzer { fs, n, hop: n / 2, win, bins, centers, buf: vec![], rpm: 0.0 }
    }

    /// 相鄰兩段的間隔（秒）
    pub fn hop_s(&self) -> f64 {
        self.hop as f64 / self.fs
    }
    /// 要連續幾段才算持續
    pub fn need(&self) -> usize {
        ((HOLD_S / self.hop_s()).ceil() as usize).max(2)
    }

    pub fn push(&mut self, s: &[[f32; 3]], rpm: f64) -> Vec<Frame> {
        self.rpm = self.rpm.max(rpm.abs());
        self.buf.extend_from_slice(s);
        let mut out = vec![];
        while self.buf.len() >= self.n {
            out.push(self.frame());
            self.buf.drain(..self.hop);
            self.rpm = rpm.abs();
        }
        out
    }

    fn frame(&self) -> Frame {
        let mut p = vec![0.0; self.n / 2];
        let norm = 2.0 / (self.n as f64 * self.win.iter().map(|w| w * w).sum::<f64>());
        for ax in 0..3 {
            let x = &self.buf[..self.n];
            let mean = x.iter().map(|v| v[ax] as f64).sum::<f64>() / self.n as f64;
            let mut re: Vec<f64> = x.iter().zip(&self.win).map(|(v, w)| (v[ax] as f64 - mean) * w).collect();
            if re.iter().all(|v| *v == 0.0) {
                continue; // 麥克風只用第一軸
            }
            let mut im = vec![0.0; self.n];
            fft(&mut re, &mut im);
            for (k, q) in p.iter_mut().enumerate() {
                *q += (re[k] * re[k] + im[k] * im[k]) * norm;
            }
        }
        let df = self.fs / self.n as f64;
        let (mut band, mut hz, mut sum) = (vec![], vec![], 0.0);
        for &(a, b) in &self.bins {
            let e: f64 = p[a..b].iter().sum();
            let top = (a..b).max_by(|x, y| p[*x].total_cmp(&p[*y])).unwrap_or(a);
            sum += e;
            band.push(e.sqrt() as f32);
            hz.push((top as f64 * df) as f32);
        }
        Frame { rpm: self.rpm, band, hz, level: sum.sqrt() as f32 }
    }
}

/// 正常時的頻譜，依轉速分級
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Spectra {
    /// 感測器名稱、取樣率：換了感測器就不能比
    pub name: String,
    pub fs: f64,
    pub class: Vec<Option<Vec<f32>>>,
    /// 強度的下限：比這個小的不管
    pub floor: f32,
}

impl Spectra {
    pub fn new(name: &str, fs: f64, floor: f32, frames: &[Frame]) -> Spectra {
        let class = (0..CLASSES.len())
            .map(|c| {
                let v: Vec<&Frame> = frames.iter().filter(|f| class(f.rpm) == c).collect();
                (v.len() >= 3).then(|| {
                    (0..v[0].band.len())
                        .map(|b| {
                            let mut x: Vec<f32> = v.iter().map(|f| f.band[b]).collect();
                            x.sort_by(f32::total_cmp);
                            x[(x.len() * 9 / 10).min(x.len() - 1)] // 90 百分位：錄基準時偶爾的雜音不影響
                        })
                        .collect()
                })
            })
            .collect();
        Spectra { name: name.into(), fs, class, floor }
    }

    pub fn fits(&self, name: &str, fs: f64) -> bool {
        self.name == name && (self.fs / fs - 1.0).abs() < 0.03
    }

    /// 這個轉速下每個頻帶的正常值。None = 基準裡沒有這麼快的速度，不能判斷
    pub fn normal(&self, rpm: f64) -> Option<Vec<f32>> {
        let c = class(rpm);
        let list: Vec<&Vec<f32>> = if c == 0 {
            self.class[0].iter().collect()
        } else {
            let top = (c..self.class.len()).find(|i| self.class[*i].is_some())?.max(c + 1);
            self.class.iter().take(top + 1).skip(1).flatten().collect()
        };
        let mut out = list.first()?.to_vec();
        for v in &list[1..] {
            out.iter_mut().zip(v.iter()).for_each(|(a, b)| *a = a.max(*b));
        }
        let total = out.iter().map(|x| x * x).sum::<f32>().sqrt();
        let floor = self.floor.max(0.05 * total);
        out.iter_mut().for_each(|x| *x = x.max(floor));
        Some(out)
    }
}

/// 一段期間的量測結果
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Meas {
    /// 平均強度（麥克風：滿刻度 = 1；加速度計：g）
    pub level: f32,
    /// 最明顯的頻率
    pub hz: f32,
    /// 持續 0.25 秒以上的最大倍數（和正常值比）。None = 沒有基準可以比
    pub ratio: Option<f32>,
}

/// 判斷的依據：最明顯那 0.25 秒的頻譜（畫圖用）
#[derive(Clone, Debug, Default)]
pub struct Evid {
    pub rpm: f64,
    /// 每個頻帶「持續」的強度
    pub now: Vec<f32>,
    pub normal: Option<Vec<f32>>,
}

pub fn measure(frames: &[Frame], normal: Option<&Spectra>, need: usize) -> Option<Meas> {
    evidence(frames, normal, need).map(|x| x.0)
}

pub fn evidence(frames: &[Frame], normal: Option<&Spectra>, need: usize) -> Option<(Meas, Evid)> {
    let loud = frames.iter().max_by(|a, b| a.level.total_cmp(&b.level))?;
    let level = (frames.iter().map(|f| f.level * f.level).sum::<f32>() / frames.len() as f32).sqrt();
    let top = (0..loud.band.len()).max_by(|a, b| loud.band[*a].total_cmp(&loud.band[*b]))?;
    let mut m = Meas { level, hz: loud.hz[top], ratio: None };
    // 連續 need 段裡每個頻帶都一直維持的強度
    let hold = |w: &[Frame]| -> Vec<f32> { (0..loud.band.len()).map(|b| w.iter().map(|f| f.band[b]).fold(f32::MAX, f32::min)).collect() };
    let sum = |v: &[f32]| v.iter().map(|x| x * x).sum::<f32>();
    let mut ev = Evid { rpm: loud.rpm, now: loud.band.clone(), normal: None };
    if let Some(w) = frames.windows(need).max_by(|a, b| sum(&hold(a)).total_cmp(&sum(&hold(b)))) {
        ev = Evid { rpm: w[need / 2].rpm, now: hold(w), normal: None };
    }
    let Some(sp) = normal else { return Some((m, ev)) };
    let mut cache: Vec<Option<Option<Vec<f32>>>> = vec![None; CLASSES.len()];
    // 每段、每個頻帶是正常值的幾倍；頻率可能落在兩個頻帶交界，所以連左右一起看
    let r: Vec<Option<Vec<f32>>> = frames
        .iter()
        .map(|f| {
            let a = cache[class(f.rpm)].get_or_insert_with(|| sp.normal(f.rpm)).as_ref()?;
            if a.len() != f.band.len() {
                return None;
            }
            let x: Vec<f32> = f.band.iter().zip(a).map(|(v, a)| v / a).collect();
            Some((0..x.len()).map(|b| x[b.saturating_sub(1)..(b + 2).min(x.len())].iter().copied().fold(0.0, f32::max)).collect())
        })
        .collect();
    let mut best: Option<(f32, usize, usize)> = None;
    for (i, w) in r.windows(need).enumerate() {
        if w.iter().any(Option::is_none) {
            continue;
        }
        for b in 0..loud.band.len() {
            let v = w.iter().flatten().map(|x| x[b]).fold(f32::MAX, f32::min);
            if best.is_none_or(|x| v > x.0) {
                best = Some((v, i + need / 2, b));
            }
        }
    }
    if let Some((v, i, b)) = best {
        m.ratio = Some(v);
        let f = &frames[i];
        let near = (b.saturating_sub(1)..(b + 2).min(f.band.len())).max_by(|x, y| f.band[*x].total_cmp(&f.band[*y]));
        m.hz = f.hz[near.unwrap_or(b)];
        ev = Evid { rpm: f.rpm, now: hold(&frames[i - need / 2..i - need / 2 + need]), normal: sp.normal(f.rpm) };
    }
    Some((m, ev))
}

/// 一次移動的振動量測：編碼器 + 麥克風 + 加速度計
#[derive(Clone, Debug, Default)]
pub struct Vib {
    /// 停下來之後的位置跳動（counts，已扣掉慢慢滑動）
    pub still: Option<f64>,
    /// 等速段：(rpm, 位置跳動 counts RMS)
    pub cruise: Option<(f64, f64)>,
    pub ch: [Option<Meas>; 2],
    /// 判定有振動的原因；空的 = 正常
    pub flags: Vec<String>,
}

/// 錄好的「正常狀態」
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Baseline {
    pub time: String,
    pub gains: (i32, i32),
    pub rpm: i32,
    pub still: f64,
    /// 各轉速分級的等速跳動
    pub cruise: Vec<Option<f64>>,
    pub ch: [Option<Spectra>; 2],
}

impl Baseline {
    pub fn load(dir: &Path) -> Option<Baseline> {
        let b: Baseline = serde_json::from_str(&std::fs::read_to_string(dir.join(BASE_FILE)).ok()?).ok()?;
        let ok = b.cruise.len() == CLASSES.len() && b.ch.iter().flatten().all(|s| s.class.len() == CLASSES.len());
        ok.then_some(b)
    }
    pub fn save(&self, dir: &Path) -> std::io::Result<()> {
        write_atomic(&dir.join(BASE_FILE), serde_json::to_string(self)?.as_bytes())
    }
}

pub fn still_limit(base: Option<&Baseline>, k: f64) -> f64 {
    base.map_or(STILL_LIMIT, |b| (1.6 * k * b.still).clamp(20.0, STILL_LIMIT))
}
/// 這個轉速等速時的 (正常跳動, 門檻)
pub fn cruise_limit(base: Option<&Baseline>, k: f64, rpm: f64) -> Option<(f64, f64)> {
    let n = base?.cruise[class(rpm)]?;
    Some((n, (1.2 * k * n).max(150.0)))
}

/// 編碼器的判斷。等速段受通訊時間誤差影響（1500 rpm 時正常就有約 600 counts），所以只抓得到大的
pub fn judge_encoder(v: &Vib, base: Option<&Baseline>, k: f64) -> Option<String> {
    let lim = still_limit(base, k);
    if let Some(s) = v.still.filter(|s| *s > lim) {
        return Some(format!("編碼器：停止後位置還在跳動 {s:.0} counts（正常 {lim:.0} 以下）"));
    }
    let (rpm, r) = v.cruise?;
    let (n, lim) = cruise_limit(base, k, rpm)?;
    (r > lim).then(|| format!("編碼器：等速時跳動 {r:.0} counts，是正常的 {:.1} 倍", r / n.max(1.0)))
}

pub fn text(name: &str, m: &Meas) -> String {
    let hz = if m.hz >= 1000.0 { format!("{:.2} kHz", m.hz / 1000.0) } else { format!("{:.0} Hz", m.hz) };
    format!("{name}：{hz} 的振動是正常的 {:.1} 倍", m.ratio.unwrap_or(0.0))
}

/// (位置跳動 RMS, 每一筆離直線多遠)：先扣掉直線，再用二次差分，平滑的變化不算
fn jitter(p: &[(f64, f64)]) -> (f64, Vec<(f64, f64)>) {
    let n = p.len() as f64;
    let (mt, mx) = (p.iter().map(|q| q.0).sum::<f64>() / n, p.iter().map(|q| q.1).sum::<f64>() / n);
    let sxx = p.iter().map(|q| (q.0 - mt).powi(2)).sum::<f64>().max(1e-9);
    let v = p.iter().map(|q| (q.0 - mt) * (q.1 - mx)).sum::<f64>() / sxx;
    let r: Vec<f64> = p.iter().map(|q| q.1 - mx - v * (q.0 - mt)).collect();
    let d2: f64 = r.windows(3).map(|w| (w[0] - 2.0 * w[1] + w[2]).powi(2)).sum();
    let w = p.iter().zip(&r).map(|(q, r)| (q.0, *r)).collect();
    ((d2 / (6.0 * (n - 2.0).max(1.0))).sqrt(), w)
}

pub type Cruise = (f64, f64, Vec<(f64, f64)>);
/// 從一次移動的取樣找最快的等速段，回傳 (rpm, 跳動, 波形)。rate = 加減速率 rpm/s
pub fn cruise(tr: &[TraceRow], rate: f64) -> Option<Cruise> {
    let (mut cmd, mut from, mut seg, mut best) = (0.0, f64::MAX, vec![], None::<Cruise>);
    let mut close = |cmd: f64, seg: &mut Vec<(f64, f64)>| {
        if seg.len() >= 6 && best.as_ref().is_none_or(|b| cmd.abs() > b.0) {
            let (a, b) = (seg[0], seg[seg.len() - 1]);
            // 實際速度要接近命令（撞到東西、打滑的不算）
            let rpm = (b.1 - a.1).abs() / (b.0 - a.0).max(1e-3) * 60.0 / CPR;
            if (rpm / cmd.abs() - 1.0).abs() < 0.2 {
                let (j, w) = jitter(seg);
                best = Some((cmd.abs(), j, w));
            }
        }
        seg.clear();
    };
    for r in tr {
        if let Some(c) = r.cmd {
            close(cmd, &mut seg);
            from = r.t + (c as f64 - cmd).abs() / rate.max(1.0) + 0.08;
            cmd = c as f64;
        } else if r.event == "sample" && cmd != 0.0 && r.t > from {
            seg.push((r.t, r.pos as f64));
        }
    }
    close(cmd, &mut seg);
    best
}

/// 頻譜隨時間的變化；太長時自動合併，最多 240 欄
#[derive(Clone, Default)]
pub struct Gram {
    per: usize,
    pub hop_s: f64,
    pub centers: Vec<f32>,
    pub cols: Vec<Vec<f32>>,
    n: usize,
}

impl Gram {
    pub const MAX: usize = 240;
    pub fn new(hop_s: f64, centers: &[f32]) -> Gram {
        Gram { per: 1, hop_s, centers: centers.to_vec(), cols: vec![], n: 0 }
    }
    pub fn add(&mut self, f: &Frame) {
        let up = |a: &mut Vec<f32>, b: &[f32]| a.iter_mut().zip(b).for_each(|(x, y)| *x = x.max(*y));
        match self.cols.last_mut() {
            Some(c) if self.n % self.per != 0 => up(c, &f.band),
            _ => self.cols.push(f.band.clone()),
        }
        self.n += 1;
        if self.cols.len() > Self::MAX {
            let old = std::mem::take(&mut self.cols);
            for p in old.chunks(2) {
                let mut c = p[0].clone();
                if let Some(b) = p.get(1) {
                    up(&mut c, b);
                }
                self.cols.push(c);
            }
            self.per *= 2;
            self.n = self.cols.len() * self.per - if old.len() % 2 == 1 { self.per / 2 } else { 0 };
        }
    }
    pub fn secs(&self) -> f64 {
        self.n as f64 * self.hop_s
    }
}

/// 編碼器的門檻：(停止後, 等速時的 (正常, 門檻))
pub type Limits = (f64, Option<(f64, f64)>);

/// 一次移動（或一次停著聽）的結果和門檻
#[derive(Clone)]
pub struct Mv {
    pub label: String,
    pub vib: Vib,
    pub still_lim: f64,
    /// (正常, 門檻)
    pub cruise_lim: Option<(f64, f64)>,
}

/// 一次檢測（自動測試、Auto-tune、錄基準、即時監測）的全部振動資料：畫圖和報告用
#[derive(Clone, Default)]
pub struct Check {
    pub title: String,
    pub started: String,
    pub kv: Vec<(String, String)>,
    pub sens: f64,
    pub moves: Vec<Mv>,
    pub gram: [Option<Gram>; 2],
    /// 每個感測器最明顯的一次
    pub ev: [Option<(String, Meas, Evid)>; 2],
    /// 編碼器等速跳動最大的一次：(動作, rpm, 波形)
    pub wave: Option<(String, f64, Vec<(f64, f64)>)>,
    pub names: [Option<String>; 2],
}

impl Check {
    pub fn add(&mut self, label: &str, vib: Vib, ev: [Option<(Meas, Evid)>; 2], wave: Option<Cruise>, lim: Limits) {
        for (o, e) in self.ev.iter_mut().zip(ev) {
            let Some((m, e)) = e else { continue };
            // 有基準的優先，再比倍數或音量
            let key = |m: &Meas| (m.ratio.is_some(), m.ratio.unwrap_or(m.level));
            if o.as_ref().is_none_or(|x| key(&m) > key(&x.1)) {
                *o = Some((label.into(), m, e));
            }
        }
        if let Some((rpm, j, w)) = wave {
            let top = self.moves.iter().filter_map(|m| m.vib.cruise).map(|c| c.1).fold(0.0, f64::max);
            if !w.is_empty() && (j > top || self.wave.is_none()) {
                self.wave = Some((label.into(), rpm, w));
            }
        }
        self.moves.push(Mv { label: label.into(), still_lim: lim.0, cruise_lim: lim.1, vib });
    }
    pub fn flagged(&self) -> usize {
        self.moves.iter().filter(|m| !m.vib.flags.is_empty()).count()
    }
    /// 一句話結論
    pub fn verdict(&self) -> String {
        match (self.moves.len(), self.flagged()) {
            (0, _) => "還沒有移動，只有即時的聲音和加速度資料".into(),
            (n, 0) => format!("檢查了 {n} 次，都沒有偵測到振動"),
            (n, k) => format!("檢查了 {n} 次，其中 {k} 次偵測到振動"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Rng(u64);
    impl Rng {
        fn n(&mut self) -> f64 {
            let mut u = || {
                self.0 ^= self.0 << 13;
                self.0 ^= self.0 >> 7;
                self.0 ^= self.0 << 17;
                (self.0 >> 11) as f64 / (1u64 << 53) as f64
            };
            (-2.0 * u().max(1e-12).ln()).sqrt() * (6.283185307 * u()).cos()
        }
    }

    fn sig(r: &mut Rng, fs: f64, secs: f64, noise: f64, tone: f64, hz: f64) -> Vec<[f32; 3]> {
        (0..(fs * secs) as usize)
            .map(|i| [(noise * r.n() + tone * 2f64.sqrt() * (6.283185307 * hz * i as f64 / fs).sin()) as f32, 0.0, 0.0])
            .collect()
    }

    #[test]
    fn spectrum_is_calibrated() {
        for (fs, hz) in [(48000.0, 1234.0), (3200.0, 310.0), (200.0, 40.0)] {
            let mut a = Analyzer::new(fs, 5.0, 16000.0);
            let f = a.push(&sig(&mut Rng(1), fs, 1.0, 0.0, 0.1, hz), 0.0);
            assert!((f.len() as f64 * a.hop_s() - 1.0).abs() < 0.25);
            let m = measure(&f, None, a.need()).unwrap();
            assert!((m.level - 0.1).abs() < 0.004, "{fs} {}", m.level); // RMS 要對
            assert!((m.hz as f64 - hz).abs() <= fs / a.n as f64, "{fs} {}", m.hz);
        }
    }

    #[test]
    fn finds_tone_but_not_noise_or_short_sounds() {
        let fs = 48000.0;
        let mut r = Rng(7);
        let mut a = Analyzer::new(fs, 80.0, 16000.0);
        let mut run = |x: Vec<[f32; 3]>, rpm: f64| a.push(&x, rpm);
        let mut b = run(sig(&mut r, fs, 3.0, 0.001, 0.0, 0.0), 0.0);
        b.extend(run(sig(&mut r, fs, 3.0, 0.01, 0.0, 0.0), 1500.0));
        let sp = Spectra::new("m", fs, 1e-4, &b);
        let need = Analyzer::new(fs, 80.0, 16000.0).need();
        let q = |f: &[Frame]| measure(f, Some(&sp), need).unwrap();
        // 同樣的雜訊 60 秒都不能誤判
        for rpm in [0.0, 1500.0] {
            let n = if rpm > 0.0 { 0.01 } else { 0.001 };
            let m = q(&run(sig(&mut r, fs, 60.0, n, 0.0, 0.0), rpm)[2..]);
            assert!(m.ratio.unwrap() < 1.7, "{m:?}");
        }
        // 總音量只大一點點（肉眼看音量看不出來）的單一頻率要抓得到
        let m = q(&run(sig(&mut r, fs, 1.0, 0.01, 0.01, 3100.0), 1500.0));
        assert!(m.ratio.unwrap() > 3.0 && (m.hz - 3100.0).abs() < 20.0, "{m:?}");
        // 0.12 秒的碰撞聲不算
        let mut x = sig(&mut r, fs, 1.0, 0.001, 0.0, 0.0);
        x.splice(20000..25760, sig(&mut r, fs, 0.12, 0.05, 0.05, 900.0));
        assert!(q(&run(x, 0.0)[2..]).ratio.unwrap() < 2.0);
        // 基準沒錄過的速度不判斷
        assert_eq!(q(&run(sig(&mut r, fs, 1.0, 0.5, 0.0, 0.0), 2900.0)[2..]).ratio, None);
    }

    #[test]
    fn gram_keeps_whole_period() {
        let mut g = Gram::new(0.04, &[100.0]);
        for i in 0..5000 {
            g.add(&Frame { rpm: 0.0, band: vec![if i == 3100 { 9.0 } else { 1.0 }], hz: vec![100.0], level: 1.0 });
        }
        assert!(g.cols.len() <= Gram::MAX && g.cols.len() > 100);
        assert!((g.secs() - 200.0).abs() < 2.0, "{}", g.secs());
        let at = g.cols.iter().position(|c| c[0] == 9.0).unwrap() as f64 / g.cols.len() as f64;
        assert!((at - 0.62).abs() < 0.02, "{at}");
    }

    #[test]
    fn cruise_jitter_from_trace() {
        let row = |t: f64, ev: &str, pos: f64, cmd: Option<i32>| TraceRow { t, event: ev.into(), pos: pos as i64, speed_reg: 0, cmd };
        let build = |amp: f64| {
            let mut v = vec![row(0.0, "start", 0.0, Some(600))];
            for i in 1..40 {
                let t = i as f64 * 0.03;
                let e = amp * if i % 2 == 0 { 1.0 } else { -1.0 };
                v.push(row(t, "sample", (t - 0.0375).max(0.0) * 600.0 / 60.0 * CPR + e, None));
            }
            v.push(row(1.2, "stop", 0.0, Some(0)));
            v
        };
        let (rpm, a, _) = cruise(&build(0.0), 8000.0).unwrap();
        assert!(rpm == 600.0 && a < 2.0, "{a}");
        assert!(cruise(&build(300.0), 8000.0).unwrap().1 > 200.0);
    }
}
