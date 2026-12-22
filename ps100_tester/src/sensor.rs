//! 振動感測器：麥克風、加速度計（USB 序列埠）。只在需要時才開，聲音只在記憶體裡算頻譜，不存檔。
//! 模擬模式不會打開真的裝置，資料由模擬驅動器產生。
use crate::util::Lock;
use crate::vibe::*;
use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::io::Read;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{channel, RecvTimeoutError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub const MIC: usize = 0;
pub const ACC: usize = 1;
pub const NAMES: [&str; 2] = ["麥克風", "加速度計"];
/// 比這個小的強度不管（麥克風：滿刻度 = 1；加速度計：g）
pub const FLOOR: [f32; 2] = [1e-4, 0.004];
const RANGE: [(f64, f64); 2] = [(80.0, 16_000.0), (5.0, 5_000.0)];
const KEEP: usize = 4000;
/// 模擬時的取樣率
pub const SIM_FS: f64 = 2000.0;
/// 加速度計自動找鮑率的順序
pub const ACC_BAUDS: [u32; 6] = [115_200, 921_600, 500_000, 9600, 230_400, 460_800];

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct VibeSet {
    pub mic_on: bool,
    /// 空字串 = Windows 預設的麥克風
    pub mic_dev: String,
    pub acc_on: bool,
    pub acc_port: String,
    /// 上次連得上的鮑率
    pub acc_baud: u32,
    /// 超過正常值幾倍算振動
    pub sens: f64,
    /// 自動測試中連續 3 次移動都有振動就停
    pub stop: bool,
}

impl Default for VibeSet {
    fn default() -> Self {
        VibeSet { mic_on: true, mic_dev: String::new(), acc_on: false, acc_port: String::new(), acc_baud: ACC_BAUDS[0], sens: 2.5, stop: true }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum ChanSt {
    Off,
    Opening,
    On,
    Failed(String),
}

#[derive(Clone, Debug)]
pub struct Info {
    pub name: String,
    pub fs: f64,
    pub need: usize,
    pub hop_s: f64,
    pub centers: Vec<f32>,
}

struct Chan {
    st: Mutex<ChanSt>,
    /// 要提醒使用者的事（例如收到的是完全靜音）
    note: Mutex<String>,
    info: Mutex<Option<Info>>,
    an: Mutex<Option<Analyzer>>,
    frames: Mutex<VecDeque<Frame>>,
    count: AtomicU64,
    quit: Mutex<Option<Arc<AtomicBool>>>,
    thread: Mutex<Option<std::thread::JoinHandle<()>>>,
}

pub struct Sensors {
    ch: [Chan; 2],
    speed: Mutex<VecDeque<(f64, f64)>>,
    cfg: Mutex<VibeSet>,
    pub base: Mutex<Option<Baseline>>,
    sim: AtomicBool,
    drive_port: Mutex<String>,
    holds: Mutex<u32>,
    /// 正在記錄的檢測（自動測試、Auto-tune、即時監測可以同時進行）
    recs: Mutex<Vec<Arc<Mutex<Check>>>>,
    /// 加速度計找到的鮑率
    pub found_baud: Mutex<Option<u32>>,
}

/// 拿著它的期間感測器會開著
pub struct Hold(Arc<Sensors>);
impl Drop for Hold {
    fn drop(&mut self) {
        let mut n = self.0.holds.lk();
        *n -= 1;
        if *n == 0 {
            self.0.close();
        }
    }
}

impl Sensors {
    pub fn new(cfg: VibeSet, sim: bool, base: Option<Baseline>) -> Arc<Sensors> {
        let c = || Chan {
            st: Mutex::new(ChanSt::Off),
            note: Mutex::default(),
            info: Mutex::default(),
            an: Mutex::default(),
            frames: Mutex::default(),
            count: AtomicU64::new(0),
            quit: Mutex::default(),
            thread: Mutex::default(),
        };
        Arc::new(Sensors {
            ch: [c(), c()],
            speed: Mutex::default(),
            cfg: Mutex::new(cfg),
            base: Mutex::new(base),
            sim: AtomicBool::new(sim),
            drive_port: Mutex::default(),
            holds: Mutex::new(0),
            recs: Mutex::default(),
            found_baud: Mutex::default(),
        })
    }
    /// 只用編碼器
    pub fn none() -> Arc<Sensors> {
        Sensors::new(VibeSet { mic_on: false, ..Default::default() }, true, None)
    }

    pub fn cfg(&self) -> VibeSet {
        self.cfg.lk().clone()
    }

    /// 設定有變：開著的話用新設定重開
    pub fn configure(self: &Arc<Self>, cfg: VibeSet, sim: bool, drive_port: &str) {
        *self.drive_port.lk() = drive_port.into();
        let old = std::mem::replace(&mut *self.cfg.lk(), cfg.clone());
        let hw = |c: &VibeSet| (c.mic_on, c.mic_dev.clone(), c.acc_on, c.acc_port.clone());
        let was = self.sim.swap(sim, Ordering::SeqCst);
        if hw(&old) != hw(&cfg) || was != sim {
            let n = self.holds.lk();
            if *n > 0 {
                self.close();
                self.open();
            }
        }
    }

    pub fn hold(self: &Arc<Self>) -> Hold {
        let mut n = self.holds.lk();
        *n += 1;
        if *n == 1 {
            self.open();
        }
        Hold(self.clone())
    }

    fn open(self: &Arc<Self>) {
        let cfg = self.cfg();
        for (i, on) in [(MIC, cfg.mic_on), (ACC, cfg.acc_on)] {
            if !on {
                continue;
            }
            self.ch[i].note.lk().clear();
            if self.sim.load(Ordering::SeqCst) {
                self.start(i, "模擬", SIM_FS, &AtomicBool::new(false));
                continue;
            }
            *self.ch[i].st.lk() = ChanSt::Opening;
            let quit = Arc::new(AtomicBool::new(false));
            *self.ch[i].quit.lk() = Some(quit.clone());
            let (s, c, prev) = (self.clone(), cfg.clone(), self.ch[i].thread.lk().take());
            let r = std::thread::Builder::new().name(format!("sensor{i}")).spawn(move || {
                if let Some(p) = prev {
                    let _ = p.join(); // 等上一次的裝置真的關掉再開
                }
                let r = if i == MIC { mic(&s, &c.mic_dev, &quit) } else { acc(&s, &c, &quit) };
                if let (Err(e), false) = (r, quit.load(Ordering::SeqCst)) {
                    *s.ch[i].st.lk() = ChanSt::Failed(e);
                }
            });
            match r {
                Ok(t) => *self.ch[i].thread.lk() = Some(t),
                Err(e) => *self.ch[i].st.lk() = ChanSt::Failed(e.to_string()),
            }
        }
    }

    fn close(&self) {
        for c in &self.ch {
            if let Some(q) = c.quit.lk().take() {
                q.store(true, Ordering::SeqCst);
            }
            *c.st.lk() = ChanSt::Off;
            *c.an.lk() = None;
        }
    }

    fn start(&self, i: usize, name: &str, fs: f64, quit: &AtomicBool) {
        let c = &self.ch[i];
        let mut st = c.st.lk();
        if quit.load(Ordering::SeqCst) {
            return; // 已經關掉了
        }
        let a = Analyzer::new(fs, RANGE[i].0, RANGE[i].1);
        *c.info.lk() = Some(Info { name: name.into(), fs, need: a.need(), hop_s: a.hop_s(), centers: a.centers.clone() });
        c.frames.lk().clear();
        *c.an.lk() = Some(a);
        *st = ChanSt::On;
    }

    /// 等感測器開好（最多 secs 秒真實時間），回傳打不開的原因
    pub fn wait_ready(&self, secs: f64, stop: impl Fn() -> bool) -> Vec<String> {
        let t = Instant::now();
        while self.ch.iter().any(|c| *c.st.lk() == ChanSt::Opening) && t.elapsed().as_secs_f64() < secs && !stop() {
            std::thread::sleep(Duration::from_millis(20));
        }
        (0..2)
            .filter_map(|i| match &*self.ch[i].st.lk() {
                ChanSt::Failed(e) => Some(format!("{}：{e}", NAMES[i])),
                ChanSt::Opening => Some(format!("{}：還沒有資料", NAMES[i])),
                _ => None,
            })
            .collect()
    }

    pub fn state(&self, i: usize) -> ChanSt {
        self.ch[i].st.lk().clone()
    }
    pub fn note(&self, i: usize) -> String {
        self.ch[i].note.lk().clone()
    }
    pub fn info(&self, i: usize) -> Option<Info> {
        self.ch[i].info.lk().clone()
    }
    pub fn on(&self, i: usize) -> bool {
        *self.ch[i].st.lk() == ChanSt::On
    }

    /// 馬達轉速（保留最近 0.35 秒的最大值：剛停下來時聲音還沒消失）
    pub fn set_speed(&self, t: f64, rpm: f64) {
        let mut q = self.speed.lk();
        q.push_back((t, rpm.abs()));
        while q.front().is_some_and(|x| x.0 < t - 0.35 || x.0 > t) {
            q.pop_front();
        }
    }
    fn rpm(&self) -> f64 {
        self.speed.lk().iter().map(|x| x.1).fold(0.0, f64::max)
    }

    pub fn feed(&self, i: usize, s: &[[f32; 3]]) {
        let rpm = self.rpm();
        let c = &self.ch[i];
        let new = c.an.lk().as_mut().map_or(vec![], |a| a.push(s, rpm));
        if new.is_empty() {
            return;
        }
        if let Some(info) = c.info.lk().as_ref() {
            for r in self.recs.lk().iter() {
                let mut r = r.lk();
                r.names[i] = Some(info.name.clone());
                let g = r.gram[i].get_or_insert_with(|| Gram::new(info.hop_s, &info.centers));
                if g.centers.len() == info.centers.len() {
                    new.iter().for_each(|f| g.add(f));
                }
            }
        }
        let mut q = c.frames.lk();
        c.count.fetch_add(new.len() as u64, Ordering::SeqCst);
        q.extend(new);
        while q.len() > KEEP {
            q.pop_front();
        }
    }

    /// 記住「從現在開始」，之後用 since 取這段期間的資料
    pub fn mark(&self) -> [u64; 2] {
        [0, 1].map(|i| self.ch[i].count.load(Ordering::SeqCst))
    }
    pub fn since(&self, i: usize, mark: [u64; 2]) -> Vec<Frame> {
        let q = self.ch[i].frames.lk();
        let n = (self.ch[i].count.load(Ordering::SeqCst) - mark[i]).min(q.len() as u64) as usize;
        q.iter().skip(q.len() - n).cloned().collect()
    }
    /// mark 之後的最後 n 段
    pub fn tail(&self, i: usize, mark: [u64; 2], n: usize) -> Vec<Frame> {
        let new = (self.ch[i].count.load(Ordering::SeqCst) - mark[i]) as usize;
        self.last(i, n.min(new))
    }
    /// 中斷連線：不知道轉速了
    pub fn no_speed(&self) {
        self.speed.lk().clear();
    }
    pub fn last(&self, i: usize, n: usize) -> Vec<Frame> {
        let q = self.ch[i].frames.lk();
        q.iter().skip(q.len().saturating_sub(n)).cloned().collect()
    }

    /// 存檔的基準裡，現在這個感測器可以用的部分
    pub fn base_for(&self, i: usize) -> Option<Spectra> {
        let info = self.info(i)?;
        self.base.lk().as_ref()?.ch[i].clone().filter(|s| s.fits(&info.name, info.fs))
    }
    pub fn refs(&self) -> [Option<Spectra>; 2] {
        [0, 1].map(|i| self.base_for(i))
    }

    pub fn evidence(&self, mark: [u64; 2], refs: &[Option<Spectra>; 2]) -> [Option<(Meas, Evid)>; 2] {
        [0, 1].map(|i| {
            let need = self.info(i).filter(|_| self.on(i))?.need;
            evidence(&self.since(i, mark), refs[i].as_ref(), need)
        })
    }
    pub fn measure(&self, mark: [u64; 2], refs: &[Option<Spectra>; 2]) -> [Option<Meas>; 2] {
        self.evidence(mark, refs).map(|x| x.map(|x| x.0))
    }

    /// 開始記錄一次檢測
    pub fn record(&self, title: &str, kv: Vec<(String, String)>) -> Arc<Mutex<Check>> {
        let started = crate::util::stamp("%Y-%m-%d %H:%M:%S");
        let r = Arc::new(Mutex::new(Check { title: title.into(), started, kv, sens: self.cfg().sens, ..Default::default() }));
        self.recs.lk().push(r.clone());
        r
    }
    pub fn end_record(&self, r: &Arc<Mutex<Check>>) {
        self.recs.lk().retain(|x| !Arc::ptr_eq(x, r));
    }
    /// 把一次移動的結果加進所有正在記錄的檢測
    /// lim = 編碼器的門檻；None = 用基準算
    pub fn add_move(&self, label: &str, vib: &Vib, ev: &[Option<(Meas, Evid)>; 2], wave: &Option<Cruise>, lim: Option<Limits>) {
        let lim = lim.unwrap_or_else(|| {
            let (b, k) = (self.base.lk(), self.cfg().sens);
            (still_limit(b.as_ref(), k), vib.cruise.and_then(|c| cruise_limit(b.as_ref(), k, c.0)))
        });
        for r in self.recs.lk().iter() {
            r.lk().add(label, vib.clone(), ev.clone(), wave.clone(), lim);
        }
    }
    /// 報告上的說明：用了哪些感測器、和什麼比
    pub fn describe(&self) -> String {
        let mut v = vec!["編碼器".to_string()];
        v.extend((0..2).filter(|i| self.on(*i)).map(|i| format!("{}（{}）", NAMES[i], self.info(i).map_or(String::new(), |x| x.name))));
        let b = self.base.lk().as_ref().map_or("沒有錄基準，只判斷停止後的跳動，其他只記錄".into(), |b| format!("和 {} 錄的基準比較（PA5/PA6 = {}/{}）", b.time, b.gains.0, b.gains.1));
        format!("{}；{b}", v.join("、"))
    }

    /// 把一段期間的資料做成「正常值」
    pub fn learn(&self, mark: [u64; 2]) -> [Option<Spectra>; 2] {
        [0, 1].map(|i| {
            let info = self.info(i).filter(|_| self.on(i))?;
            let s = Spectra::new(&info.name, info.fs, FLOOR[i], &self.since(i, mark));
            s.class.iter().any(Option::is_some).then_some(s)
        })
    }
}

/// 超過 k 倍的感測器說明
pub fn alarms(m: &[Option<Meas>; 2], k: f64) -> Vec<String> {
    (0..2)
        .filter_map(|i| {
            let x = m[i].as_ref()?;
            (x.ratio? as f64 > k).then(|| text(NAMES[i], x))
        })
        .collect()
}

// -------------------------------------------------------------------- 麥克風
pub fn list_mics() -> Vec<String> {
    let host = cpal::default_host();
    let Ok(d) = host.input_devices() else { return vec![] };
    d.filter_map(|d| Some(d.description().ok()?.name().to_string())).collect()
}

/// 有降噪的麥克風會把穩定的機械聲濾掉，不適合
pub fn denoised(name: &str) -> bool {
    let n = name.to_lowercase();
    ["noise", "降噪", "噪音", "krisp", "broadcast"].iter().any(|k| n.contains(k))
}

fn mic(s: &Arc<Sensors>, want: &str, quit: &AtomicBool) -> Result<(), String> {
    let host = cpal::default_host();
    // 「loopback:名稱」= 收喇叭正在播的聲音，只給自動化測試用
    let dev = if let Some(n) = want.strip_prefix("loopback:") {
        host.output_devices().map_err(|e| e.to_string())?.find(|d| d.description().is_ok_and(|x| x.name().contains(n)))
    } else if want.is_empty() {
        // 預設的麥克風如果有降噪，改用第一個沒有降噪的
        let ok = |d: &cpal::Device| d.description().is_ok_and(|x| !denoised(x.name()));
        let def = host.default_input_device();
        def.clone().filter(ok).or_else(|| host.input_devices().ok()?.find(ok)).or(def)
    } else {
        host.input_devices().map_err(|e| e.to_string())?.find(|d| d.description().is_ok_and(|x| x.name() == want))
    };
    let dev = dev.ok_or_else(|| if want.is_empty() { "找不到麥克風".to_string() } else { format!("找不到「{want}」") })?;
    let name = dev.description().map(|d| d.name().to_string()).unwrap_or_default();
    let cfg = if dev.supports_input() { dev.default_input_config() } else { dev.default_output_config() }.map_err(|e| e.to_string())?;
    let (n, fs) = (cfg.channels().max(1) as usize, cfg.sample_rate() as f64);
    let (tx, rx) = channel::<Result<Vec<[f32; 3]>, String>>();
    let etx = tx.clone();
    let err = move |e: cpal::Error| {
        if !matches!(e.kind(), cpal::ErrorKind::Xrun | cpal::ErrorKind::RealtimeDenied) {
            let _ = etx.send(Err(e.to_string()));
        }
    };
    macro_rules! build {
        ($t:ty) => {
            dev.build_input_stream(
                cfg.into(),
                move |d: &[$t], _: &_| {
                    // 陣列麥克風只取第一個聲道
                    let _ = tx.send(Ok(d.chunks(n).map(|c| [<f32 as cpal::Sample>::from_sample(c[0]), 0.0, 0.0]).collect()));
                },
                err,
                None,
            )
        };
    }
    let stream = match cfg.sample_format() {
        cpal::SampleFormat::F32 => build!(f32),
        cpal::SampleFormat::I16 => build!(i16),
        cpal::SampleFormat::I32 => build!(i32),
        f => return Err(format!("不支援的聲音格式 {f}")),
    }
    .map_err(|e| format!("打不開（{e}）。請檢查 Windows 設定 → 隱私權與安全性 → 麥克風，有沒有允許傳統型應用程式"))?;
    stream.play().map_err(|e| e.to_string())?;
    let mut last = Instant::now();
    let (mut on, mut quiet) = (false, 0usize);
    while !quit.load(Ordering::SeqCst) {
        match rx.recv_timeout(Duration::from_millis(100)) {
            Ok(Ok(d)) => {
                last = Instant::now();
                if !on {
                    on = true;
                    s.start(MIC, &name, fs, quit);
                }
                quiet = if d.iter().all(|x| x[0] == 0.0) { quiet + d.len() } else { 0 };
                let mute = quiet as f64 > 2.0 * fs;
                *s.ch[MIC].note.lk() = if mute { "收到的是完全靜音：麥克風被關掉、靜音，或沒有給權限".into() } else { String::new() };
                s.feed(MIC, &d);
            }
            Ok(Err(e)) => return Err(e),
            Err(RecvTimeoutError::Timeout) if last.elapsed().as_secs_f64() > 3.0 => return Err("沒有收到聲音資料".into()),
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => return Err("聲音中斷".into()),
        }
    }
    Ok(())
}

// -------------------------------------------------------------------- 加速度計
/// 解析加速度計的資料，自動分辨兩種格式：
/// 1. 文字：每行「x,y,z」或「時間,x,y,z」；可以有一行「# fs=1600 g=0.0039」說明取樣率和單位（每單位幾 g，沒寫 = 1）
/// 2. 維特智能（WitMotion）標準協議：0x55 0x51 開頭的 11 byte 封包，±16 g
#[derive(Default)]
pub struct AccParser {
    buf: Vec<u8>,
    wit: bool,
    pub fs: Option<f64>,
    scale: Option<f32>,
    pub good: usize,
    pub bad: usize,
}

impl AccParser {
    fn wit_at(b: &[u8]) -> bool {
        b.len() >= 11 && b[0] == 0x55 && (0x50..=0x5A).contains(&b[1]) && b[..10].iter().fold(0u8, |a, x| a.wrapping_add(*x)) == b[10]
    }

    pub fn push(&mut self, bytes: &[u8]) -> Vec<[f32; 3]> {
        self.buf.extend_from_slice(bytes);
        let mut out = vec![];
        if !self.wit {
            // 連續兩個封包都對才算，文字裡不會剛好出現
            if let Some(i) = (0..self.buf.len()).find(|&i| Self::wit_at(&self.buf[i..]) && self.buf.len() >= i + 22 && Self::wit_at(&self.buf[i + 11..])) {
                self.buf.drain(..i);
                self.wit = true;
            }
        }
        let mut at = 0;
        if self.wit {
            while self.buf.len() - at >= 11 {
                let b = &self.buf[at..];
                if !Self::wit_at(b) {
                    at += 1;
                    self.bad += 1;
                    continue;
                }
                if b[1] == 0x51 {
                    let v = |i: usize| i16::from_le_bytes([b[i], b[i + 1]]) as f32 / 32768.0 * 16.0;
                    out.push([v(2), v(4), v(6)]);
                    self.good += 1;
                }
                at += 11;
            }
        } else {
            while let Some(n) = self.buf[at..].iter().position(|c| *c == b'\n') {
                let line = String::from_utf8_lossy(&self.buf[at..at + n]).trim().to_string();
                at += n + 1;
                if let Some(h) = line.strip_prefix('#') {
                    for w in h.split_whitespace() {
                        match w.split_once('=') {
                            Some(("fs", v)) => self.fs = v.parse().ok().filter(|f| (20.0..=50_000.0).contains(f)).or(self.fs),
                            Some(("g", v)) => self.scale = v.parse().ok().filter(|g| *g > 0.0).or(self.scale),
                            _ => {}
                        }
                    }
                    continue;
                }
                let v: Vec<Option<f32>> = line.split([',', ';', ' ', '\t']).filter(|w| !w.is_empty()).map(|w| w.parse().ok()).collect();
                let k = self.scale.unwrap_or(1.0);
                match v[..] {
                    [Some(x), Some(y), Some(z)] | [_, Some(x), Some(y), Some(z)] if [x, y, z].iter().all(|a| (a * k).abs() < 250.0) => {
                        out.push([x * k, y * k, z * k]);
                        self.good += 1;
                    }
                    _ if line.is_empty() => {}
                    _ => self.bad += 1,
                }
            }
            if self.buf.len() - at > 400 {
                at = self.buf.len(); // 鮑率不對時的亂碼
                self.bad += 1;
            }
        }
        self.buf.drain(..at);
        out
    }

    fn clear_ok(&self) -> bool {
        self.good >= 5 && self.good > 5 * self.bad
    }
}

/// 取樣率取兩位有效數字，每次連線才會一致
fn tidy(fs: f64) -> f64 {
    let p = 10f64.powf(fs.log10().floor() - 1.0);
    (fs / p).round() * p
}

fn acc(s: &Arc<Sensors>, c: &VibeSet, quit: &AtomicBool) -> Result<(), String> {
    if c.acc_port.is_empty() {
        return Err("還沒選序列埠".into());
    }
    if c.acc_port == *s.drive_port.lk() {
        return Err(format!("{} 是驅動器在用的序列埠，請選另一個", c.acc_port));
    }
    let port = serialport::new(&c.acc_port, c.acc_baud)
        .timeout(Duration::from_millis(30))
        .dtr_on_open(true)
        .open()
        .map_err(|e| format!("{} 打不開：{e}", c.acc_port))?;
    acc_run(s, c, port, quit)
}

/// 序列埠需要的功能（測試時換成假的）
pub trait AccPort: Read {
    fn baud(&mut self, b: u32) -> Result<(), String>;
}
impl AccPort for Box<dyn serialport::SerialPort> {
    fn baud(&mut self, b: u32) -> Result<(), String> {
        self.set_baud_rate(b).map_err(|e| e.to_string())?;
        let _ = self.clear(serialport::ClearBuffer::Input);
        Ok(())
    }
}

fn acc_run<P: AccPort>(s: &Arc<Sensors>, c: &VibeSet, mut port: P, quit: &AtomicBool) -> Result<(), String> {
    let mut buf = [0u8; 4096];
    let mut read = |port: &mut P, p: &mut AccParser| match port.read(&mut buf) {
        Ok(n) => Ok(p.push(&buf[..n])),
        Err(e) if matches!(e.kind(), std::io::ErrorKind::TimedOut | std::io::ErrorKind::Interrupted) => Ok(vec![]),
        Err(e) => Err(format!("讀取失敗，線可能掉了：{e}")),
    };
    // 找鮑率：第一個等久一點，Arduino 開埠時會重新啟動約 2 秒
    let mut p = AccParser::default();
    let list: Vec<u32> = std::iter::once(c.acc_baud).chain(ACC_BAUDS.into_iter().filter(|b| *b != c.acc_baud)).collect();
    let mut found = None;
    'find: for (k, b) in list.into_iter().enumerate() {
        port.baud(b)?;
        p = AccParser::default();
        let t = Instant::now();
        while t.elapsed().as_secs_f64() < if k == 0 { 3.5 } else { 1.2 } {
            if quit.load(Ordering::SeqCst) {
                return Ok(());
            }
            read(&mut port, &mut p)?;
            if p.clear_ok() {
                found = Some(b);
                break 'find;
            }
        }
    }
    let baud = found.ok_or("收不到看得懂的資料。請確認序列埠，以及輸出格式是每行「x,y,z」或維特智能（WitMotion）格式")?;
    *s.found_baud.lk() = Some(baud);
    // 量取樣率
    let t = Instant::now();
    let mut n = 0;
    while t.elapsed().as_secs_f64() < 2.0 {
        if quit.load(Ordering::SeqCst) {
            return Ok(());
        }
        n += read(&mut port, &mut p)?.len();
    }
    let real = n as f64 / t.elapsed().as_secs_f64();
    if real < 40.0 {
        return Err(format!("取樣太慢（每秒 {real:.0} 筆），看不到振動。請把輸出速率調到 200 Hz 以上"));
    }
    let fs = p.fs.unwrap_or(tidy(real));
    let lost = real < 0.9 * fs;
    *s.ch[ACC].note.lk() = if lost {
        format!("只收到 {real:.0} 筆/秒，少於標示的 {fs:.0}：鮑率太低，頻率會算不準")
    } else if fs < 400.0 {
        format!("取樣率 {fs:.0} Hz，只看得到 {:.0} Hz 以下的振動", 0.45 * fs)
    } else {
        String::new()
    };
    s.start(ACC, &format!("{}（{}）", if p.wit { "WitMotion" } else { "文字格式" }, c.acc_port), fs, quit);
    let mut last = Instant::now();
    while !quit.load(Ordering::SeqCst) {
        let v = read(&mut port, &mut p)?;
        if !v.is_empty() {
            last = Instant::now();
            s.feed(ACC, &v);
        }
        if last.elapsed().as_secs_f64() > 2.0 {
            return Err("沒有資料了（線掉了？）".into());
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_text() {
        let mut p = AccParser::default();
        assert!(p.push(b"54,0.9\r\n# fs=1600 g=0.0039\r\n0,0,256\r\n-10,").len() == 1);
        let v = p.push(b"20,250\n123456,1,2,3\nabc\n");
        assert_eq!(p.fs, Some(1600.0));
        assert!((v[0][0] + 0.039).abs() < 1e-6 && (v[1][2] - 0.0117).abs() < 1e-6 && v.len() == 2);
        assert_eq!((p.good, p.bad), (3, 2));
        let mut p = AccParser::default(); // 沒有說明行：單位就是 g
        assert_eq!(p.push(b"0.01 -0.02 1.00\n"), vec![[0.01, -0.02, 1.0]]);
        let mut p = AccParser::default(); // 鮑率不對的亂碼
        p.push(&(0..2000u32).map(|i| (i.wrapping_mul(2654435761) >> 24) as u8).collect::<Vec<_>>());
        assert!(!p.clear_ok());
    }

    #[test]
    fn parses_witmotion_with_garbage() {
        let pk = |t: u8, x: i16, y: i16, z: i16| {
            let mut b = vec![0x55, t];
            for v in [x, y, z, 2500] {
                b.extend(v.to_le_bytes());
            }
            b.push(b.iter().fold(0u8, |a, x| a.wrapping_add(*x)));
            b
        };
        let mut s = vec![0x51, 7, 0x55, 0x51, 3]; // 從封包中間開始收
        for i in 0..20 {
            s.extend(pk(0x51, 2048, -2048 + i, 0));
            s.extend(pk(0x52, 9, 9, 9)); // 角速度，不要
            if i == 10 {
                s.extend([0x55, 0x00]); // 中間掉資料
            }
        }
        let mut p = AccParser::default();
        let v: Vec<_> = s.chunks(7).flat_map(|c| p.push(c)).collect();
        assert_eq!(v.len(), 20);
        assert!((v[0][0] - 1.0).abs() < 1e-6 && (v[0][1] + 1.0).abs() < 1e-6 && p.clear_ok());
    }

    /// 假的 Arduino：鮑率對才有正常資料，否則是亂碼；1.6 kHz、120 Hz 0.3 g 的振動，6 秒後線掉了
    struct Fake {
        baud: u32,
        t0: Instant,
        sent: usize,
    }
    impl Read for Fake {
        fn read(&mut self, b: &mut [u8]) -> std::io::Result<usize> {
            std::thread::sleep(Duration::from_millis(15));
            if self.t0.elapsed().as_secs_f64() > 6.5 {
                return Err(std::io::ErrorKind::TimedOut.into());
            }
            if self.baud != 921_600 {
                b[..60].iter_mut().enumerate().for_each(|(i, x)| *x = (i * 37 + self.sent) as u8);
                self.sent += 7;
                return Ok(60);
            }
            let to = (self.t0.elapsed().as_secs_f64() * 1600.0) as usize;
            let mut s = String::from("# fs=1600 g=0.0039\n");
            for i in self.sent.max(to.saturating_sub(100))..to {
                let x = 0.3 * 2f64.sqrt() * (6.283185 * 120.0 * i as f64 / 1600.0).sin() / 0.0039;
                s += &format!("{},{},256\n", x.round(), i % 2);
            }
            self.sent = to;
            b[..s.len()].copy_from_slice(s.as_bytes());
            Ok(s.len())
        }
    }
    impl AccPort for Fake {
        fn baud(&mut self, b: u32) -> Result<(), String> {
            self.baud = b;
            Ok(())
        }
    }

    #[test]
    fn accelerometer_finds_baud_and_reports_unplug() {
        let s = Sensors::new(VibeSet::default(), false, None);
        let c = VibeSet { acc_baud: 921_600, ..Default::default() };
        let e = acc_run(&s, &c, Fake { baud: 0, t0: Instant::now(), sent: 0 }, &AtomicBool::new(false));
        assert_eq!(*s.found_baud.lk(), Some(921_600));
        let m = measure(&s.last(ACC, 20), None, 3).unwrap();
        assert!((m.level - 0.3).abs() < 0.02 && (m.hz - 120.0).abs() < 13.0, "{m:?}");
        assert_eq!(s.info(ACC).unwrap().fs, 1600.0);
        assert!(e.unwrap_err().contains("沒有資料") && s.note(ACC).is_empty(), "{}", s.note(ACC));
        // 上次記的鮑率不對時會自己換
        let c = VibeSet { acc_baud: 9600, ..Default::default() };
        let q = AtomicBool::new(false);
        let r = std::thread::scope(|k| {
            k.spawn(|| {
                std::thread::sleep(Duration::from_millis(6200));
                q.store(true, Ordering::SeqCst);
            });
            acc_run(&s, &c, Fake { baud: 0, t0: Instant::now(), sent: 0 }, &q)
        });
        assert!(r.is_ok() && *s.found_baud.lk() == Some(921_600));
    }

    #[test]
    fn hold_opens_and_closes() {
        let s = Sensors::new(VibeSet { acc_on: true, ..Default::default() }, true, None);
        assert!(!s.on(MIC));
        let a = s.hold();
        let b = s.hold();
        assert!(s.on(MIC) && s.on(ACC) && s.wait_ready(1.0, || false).is_empty());
        drop(a);
        assert!(s.on(MIC));
        let m = s.mark();
        s.feed(MIC, &vec![[0.1, 0.0, 0.0]; 2000]);
        assert!(s.since(MIC, m).len() > 5 && s.since(ACC, m).is_empty());
        s.configure(VibeSet { acc_on: false, ..Default::default() }, true, "");
        assert!(s.on(MIC) && !s.on(ACC));
        drop(b);
        assert!(!s.on(MIC));
        assert_eq!((tidy(998.3), tidy(1003.0), tidy(199.6), tidy(3187.0)), (1000.0, 1000.0, 200.0, 3200.0));
    }
}
