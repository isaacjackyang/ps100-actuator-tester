//! 背景執行緒：獨佔序列埠，處理命令、執行測試、待命時監看。
use crate::autotune::{self, read_pa, set_gains, write_pa, TuneJob, TuneRun};
use crate::clock::{Clock, RealClock, SimClock};
use crate::geo::{plan_step, Geo, CPR};
use crate::modbus::{Link, SerialLink};
use crate::motion::*;
use crate::params::*;
use crate::record::{change, Journal};
use crate::sensor::{alarms, ChanSt, Sensors, NAMES};
use crate::sim::{SimCfg, SimLink};
use crate::testrun::{Job, Row, Run};
use crate::util::{append_csv, csv_row, stamp, write_atomic, Lock};
use crate::vibe::{cruise, judge_encoder, Baseline, Check, Vib, CLASSES};
use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex};
use std::time::Duration;

const IDLE_POLL_S: f64 = 0.2;
pub const SNAPSHOT_FILE: &str = "drive_params_last.csv";
pub const BACKUP_FILE: &str = "PS100_params_backup.csv";

#[derive(Clone)]
pub enum Conn {
    Serial { port: String, baud: u32, fmt: String, slave: u8 },
    /// fast = 虛擬時間（測試用），否則照真實時間跑
    Sim { cfg: SimCfg, fast: bool },
}

pub enum Cmd {
    Stop,
    Quit,
    Servo(bool),
    AlarmClear,
    SpeedMode,
    Step { geo: Geo, delta: i64, rpm: i32, lo: Option<i64>, hi: Option<i64>, cap_mm: f64 },
    Goto { geo: Geo, target: i64, rpm: i32, lo: Option<i64>, hi: Option<i64>, name: String },
    Test(Box<Job>),
    AutoTune(Box<TuneJob>),
    /// 錄「正常狀態」：用幾種速度在 A/B 之間來回
    Baseline { geo: Geo, a: i64, b: i64, rpm: i32 },
    SetGains((i32, i32), String),
    ReadParams,
    WriteParams(Vec<(u16, i32)>, String),
    Monitor(bool),
    Tune(Tune),
}

impl Cmd {
    fn moves(&self) -> bool {
        matches!(self, Cmd::Step { .. } | Cmd::Goto { .. } | Cmd::Test(_) | Cmd::AutoTune(_) | Cmd::Baseline { .. })
    }
}

/// 需要介面反應的事件（紀錄文字走 Journal，狀態走 State）
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    Connected { pos: i64, gains: (i32, i32) },
    ConnFailed,
    MoveDone,
    TestDone,
    TuneDone { before: (i32, i32), restored: bool },
}

#[derive(Clone)]
pub struct State {
    pub connected: bool,
    pub comm_ok: bool,
    pub busy: bool,
    pub task: String,
    pub servo: bool,
    pub mode_ok: bool,
    pub pos: Option<i64>,
    /// 位置算出來的轉速
    pub rpm: f64,
    pub max_rpm: i32,
    pub learned: Learned,
    pub params: PaMap,
    pub params_time: String,
    pub monitor: Vec<i16>,
    /// 這次連線寫了幾次速度命令
    pub speed_writes: u64,
}

pub struct Shared {
    pub st: Mutex<State>,
    /// (時間, raw 位置)：即時曲線用
    pub samples: Mutex<VecDeque<(f64, i64)>>,
    pub run: Mutex<Option<Run>>,
    pub tune: Mutex<Option<TuneRun>>,
    /// 最近一次檢測的振動資料和報告檔名
    pub check: Mutex<Option<(Arc<Mutex<Check>>, PathBuf)>>,
    pub journal: Arc<Journal>,
    stop_seq: Arc<AtomicU64>,
    stop_ok: Mutex<bool>,
}

pub struct Controller {
    pub sh: Arc<Shared>,
    pub events: Receiver<Event>,
    tx: Sender<(Cmd, u64)>,
    thread: Option<std::thread::JoinHandle<()>>,
}

const SAMPLES_MAX: usize = 40_000;

impl Controller {
    pub fn start(conn: Conn, tune: Tune, learned: Option<Learned>, journal: Arc<Journal>, ears: Arc<Sensors>) -> Controller {
        let (tx, rx) = channel();
        let (etx, events) = channel();
        let baud = match &conn {
            Conn::Serial { baud, .. } => *baud,
            Conn::Sim { cfg, .. } => cfg.baud,
        };
        let known = learned.is_some();
        let learned = learned.map_or(Learned::initial(baud), |l| l.for_baud(baud));
        let sh = Arc::new(Shared {
            st: Mutex::new(State {
                connected: false,
                comm_ok: true,
                busy: false,
                task: String::new(),
                servo: false,
                mode_ok: true,
                pos: None,
                rpm: 0.0,
                max_rpm: MAX_RPM_SOFT,
                learned,
                params: PaMap::new(),
                params_time: String::new(),
                monitor: vec![],
                speed_writes: 0,
            }),
            samples: Mutex::default(),
            run: Mutex::default(),
            tune: Mutex::default(),
            check: Mutex::default(),
            journal,
            stop_seq: Arc::new(AtomicU64::new(0)),
            stop_ok: Mutex::new(true),
        });
        let s2 = sh.clone();
        let thread = std::thread::Builder::new()
            .name("drive".into())
            .spawn(move || worker(conn, tune, learned, known, s2, ears, rx, etx))
            .expect("建立執行緒失敗");
        Controller { sh, events, tx, thread: Some(thread) }
    }

    pub fn state(&self) -> State {
        self.sh.st.lk().clone()
    }

    pub fn post(&self, c: Cmd) {
        if c.moves() {
            self.sh.st.lk().busy = true;
        }
        let _ = self.tx.send((c, self.sh.stop_seq.load(Ordering::SeqCst)));
    }

    /// 停止：進行中和還在排隊的移動全部作廢
    pub fn stop(&self) {
        let n = self.sh.stop_seq.fetch_add(1, Ordering::SeqCst) + 1;
        let _ = self.tx.send((Cmd::Stop, n));
    }

    /// 背景執行緒已經結束（連線失敗）
    pub fn finished(&self) -> bool {
        self.thread.as_ref().is_none_or(|t| t.is_finished())
    }

    /// 停止馬達並中斷連線。回傳 false = 沒能確認停止命令
    pub fn shutdown(&mut self) -> bool {
        let Some(t) = self.thread.take() else { return true };
        let n = self.sh.stop_seq.fetch_add(1, Ordering::SeqCst) + 1;
        let _ = self.tx.send((Cmd::Quit, n));
        let _ = t.join();
        *self.sh.stop_ok.lk()
    }
}

/// 視窗關閉、程式出錯時也一定會先停馬達
impl Drop for Controller {
    fn drop(&mut self) {
        self.shutdown();
    }
}

struct Worker {
    m: Motion,
    clock: Arc<dyn Clock>,
    sh: Arc<Shared>,
    etx: Sender<Event>,
    quiet_until: f64,
    polls: u32,
    monitor: bool,
    move_no: u32,
    last_idle: Option<Sample>,
    ears: Arc<Sensors>,
}

#[allow(clippy::too_many_arguments)]
fn worker(conn: Conn, tune: Tune, learned: Learned, known: bool, sh: Arc<Shared>, ears: Arc<Sensors>, rx: Receiver<(Cmd, u64)>, etx: Sender<Event>) {
    let fast = matches!(conn, Conn::Sim { fast: true, .. });
    let clock: Arc<dyn Clock> = if fast { Arc::new(SimClock::new()) } else { Arc::new(RealClock::new()) };
    let poll = if fast { 0.002 } else { IDLE_POLL_S };
    let j = sh.journal.clone();
    let link: Result<Box<dyn Link>, String> = match conn {
        Conn::Serial { port, baud, fmt, slave } => {
            SerialLink::open(&port, baud, &fmt, slave, clock.clone()).map(|l| Box::new(l) as Box<dyn Link>).map_err(|e| e.to_string())
        }
        Conn::Sim { cfg, .. } => {
            let mut l = SimLink::new(cfg, clock.clone());
            l.ears = Some(ears.clone());
            // 模擬驅動器的 EEPROM：接著用上次模擬時的參數
            for (n, v) in load_csv(&j.dir.join(SNAPSHOT_FILE)).unwrap_or_default() {
                if n < PA_COUNT && !is_runtime(n) {
                    l.pa[n as usize] = v as i16;
                }
            }
            Ok(Box::new(l))
        }
    };
    let link = match link {
        Ok(l) => l,
        Err(e) => {
            j.error(format!("連線失敗：{e}"));
            let _ = etx.send(Event::ConnFailed);
            return;
        }
    };
    let mut m = Motion::new(link, clock.clone(), sh.stop_seq.clone(), learned);
    m.tune = tune.clamped();
    let (s2, e2) = (sh.clone(), ears.clone());
    let mut prev: Option<Sample> = None;
    m.on_sample = Box::new(move |s| {
        let mut st = s2.st.lk();
        st.pos = Some(s.pos);
        if let Some(p) = prev.filter(|p| s.t - p.t > 0.005) {
            st.rpm = (s.pos - p.pos) as f64 / (s.t - p.t) * 60.0 / CPR;
            e2.set_speed(s.t, st.rpm);
        }
        prev = Some(s);
        drop(st);
        let mut q = s2.samples.lk();
        q.push_back((s.t, s.pos));
        if q.len() > SAMPLES_MAX {
            q.pop_front();
        }
    });
    let mut w = Worker { m, clock, sh, etx, quiet_until: 0.0, polls: 0, monitor: false, move_no: 0, last_idle: None, ears };
    if let Err(e) = w.connect(known) {
        j.error(format!("驅動器沒有回應：{e}"));
        w.m.safe_stop();
        let _ = w.etx.send(Event::ConnFailed);
        return;
    }
    loop {
        let got = match rx.recv_timeout(Duration::from_secs_f64(poll)) {
            Ok(c) => Some(c),
            Err(RecvTimeoutError::Timeout) => None,
            Err(RecvTimeoutError::Disconnected) => Some((Cmd::Quit, 0)), // 介面不見了 → 停馬達、結束
        };
        if let Some((Cmd::Quit, _)) = got {
            break;
        }
        // 程式有錯也要先停馬達
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| match got {
            Some((c, seq)) => w.handle(c, seq),
            None => w.idle(),
        }));
        if r.is_err() {
            w.m.safe_stop();
            w.set(|s| (s.busy, s.task) = (false, String::new()));
            j.error("程式內部錯誤，已送出停止命令。詳細內容在 logs/crash.txt");
        }
    }
    *w.sh.stop_ok.lk() = w.m.safe_stop();
    w.ears.no_speed();
    w.set(|s| (s.connected, s.busy) = (false, false));
}

impl Worker {
    fn j(&self) -> Arc<Journal> {
        self.sh.journal.clone()
    }
    fn set(&self, f: impl FnOnce(&mut State)) {
        f(&mut self.sh.st.lk())
    }
    fn dir(&self) -> PathBuf {
        self.sh.journal.dir.clone()
    }

    fn connect(&mut self, known: bool) -> Result<(), MoveErr> {
        let j = self.j();
        let mut v = std::collections::HashMap::new();
        for n in [PA_MODE, PA_SPEED_SRC, PA_MAX_SPEED, PA_SPEED1, PA_ACC, PA_DEC, PA_SERVO_EN, autotune::PA_KP, autotune::PA_TI] {
            v.insert(n, read_pa(&mut self.m, n)?);
        }
        if v[&PA_SPEED1] != 0 {
            if !self.m.safe_stop() {
                return Err(MoveErr::Comm("無法把速度命令 PA24 歸 0".into()));
            }
            j.warn(format!("連線時速度命令 PA24 = {}，已先歸 0", v[&PA_SPEED1]));
        }
        let s = self.m.sample(3)?;
        self.apply(&v);
        self.set(|st| {
            st.connected = true;
            st.servo = v[&PA_SERVO_EN] == 1;
        });
        let l = self.m.learned;
        j.info(format!(
            "已連線。加/減速 PA40/PA41 = {}/{} ms，最高速 PA23 = {} rpm，剛性 PA5/PA6 = {}/{}。{}",
            v[&PA_ACC], v[&PA_DEC], v[&PA_MAX_SPEED], v[&5], v[&6],
            if known { format!("沿用上次量到的驅動器特性：{}", l.text()) } else { "還沒量過驅動器特性，前幾次移動會用保守的估計，邊走邊量".into() }
        ));
        if !self.sh.st.lk().mode_ok {
            j.error(format!("驅動器不是 485 速度模式（PA4={}、PA22={}），請按「設為 485 速度模式」後斷電重開。", v[&PA_MODE], v[&PA_SPEED_SRC]));
        }
        if v[&PA_SERVO_EN] != 1 {
            j.warn("伺服目前是 OFF（PA53=0），要移動請先按「伺服 ON」。");
        }
        self.read_params();
        let _ = self.etx.send(Event::Connected { pos: s.pos, gains: (v[&5], v[&6]) });
        Ok(())
    }

    /// 依讀到的參數更新加減速、最高速、模式
    fn apply(&mut self, v: &std::collections::HashMap<u16, i32>) {
        if let Some(x) = v.get(&PA_ACC) {
            self.m.acc_ms = (*x).max(1) as f64;
        }
        if let Some(x) = v.get(&PA_DEC) {
            self.m.dec_ms = (*x).max(1) as f64;
        }
        let l = self.m.learned;
        self.set(|s| {
            s.learned = l;
            if let Some(x) = v.get(&PA_MAX_SPEED) {
                s.max_rpm = (*x).clamp(1, MAX_RPM_SOFT);
            }
            if let (Some(a), Some(b)) = (v.get(&PA_MODE), v.get(&PA_SPEED_SRC)) {
                s.mode_ok = *a == 1 && *b == 1;
            }
        });
    }

    fn handle(&mut self, c: Cmd, seq: u64) {
        let j = self.j();
        if c.moves() {
            self.motion(c, seq);
            return;
        }
        match c {
            Cmd::Stop => {
                let ok = self.m.safe_stop();
                self.quiet_until = self.clock.now() + 1.0;
                if ok {
                    j.info("已停止");
                } else {
                    self.set(|s| s.comm_ok = false);
                    j.error("停止命令失敗！請立即按急停或斷電！");
                }
            }
            Cmd::Servo(on) => {
                let r = if self.m.safe_stop() {
                    self.write_params(&[(PA_SERVO_EN, on as i32)], &format!("按「伺服 {}」", if on { "ON" } else { "OFF" }))
                } else {
                    Err("無法把速度命令歸 0".into())
                };
                match r {
                    Ok(()) => {
                        self.set(|s| s.servo = on);
                        j.info(if on { "伺服 ON（PA53=1）" } else { "伺服 OFF（PA53=0，改回外部 DI1 使能）" });
                    }
                    Err(e) => j.error(format!("切換伺服失敗：{e}")),
                }
            }
            Cmd::AlarmClear => match self.m.link.write(PA_ALARM_CLR, 1) {
                Ok(_) => j.info("已送出清除警報（PA61=1）"),
                Err(e) => j.error(format!("清除警報失敗：{e}")),
            },
            Cmd::SpeedMode => {
                let r = if self.m.safe_stop() {
                    self.write_params(&[(PA_SPEED_SRC, 1), (PA_MODE, 1)], "設為 485 速度模式")
                } else {
                    Err("無法把速度命令歸 0".into())
                };
                match r {
                    Ok(()) => j.warn("已寫入 PA24=0、PA22=1、PA4=1。請把驅動器斷電重開，再重新連線。"),
                    Err(e) => j.error(format!("設定速度模式失敗：{e}")),
                }
            }
            Cmd::SetGains(g, why) => {
                match self.change_gains(g, &why) {
                    Ok(()) => j.info(format!("剛性已改成 PA5 = {}、PA6 = {}（{why}）", g.0, g.1)),
                    Err(e) => j.error(format!("寫剛性參數失敗：{e}")),
                }
            }
            Cmd::ReadParams => self.read_params(),
            Cmd::WriteParams(list, why) => {
                self.m.safe_stop();
                let names: Vec<_> = list.iter().map(|(n, v)| format!("{} = {v}", label(*n))).collect();
                match self.write_params(&list, &why) {
                    Ok(()) => j.info(format!("已寫入並讀回確認：{}", names.join("、"))),
                    Err(e) => j.error(format!("寫參數失敗：{e}")),
                }
            }
            Cmd::Monitor(on) => {
                self.monitor = on;
                if !on {
                    self.set(|s| s.monitor.clear());
                }
            }
            Cmd::Tune(t) => self.m.tune = t.clamped(),
            _ => {}
        }
    }

    // ---------------------------------------------------------------- 參數
    fn read_params(&mut self) {
        let j = self.j();
        let mut cur = PaMap::new();
        for base in (0..PA_COUNT).step_by(16) {
            if let Ok(r) = self.m.link.read(base, 16) {
                cur.extend(r.vals.iter().enumerate().map(|(i, v)| (base + i as u16, *v as i32)));
                continue;
            }
            for n in base..base + 16 {
                if let Ok(v) = read_pa(&mut self.m, n) {
                    cur.insert(n, v);
                }
            }
        }
        if cur.len() < 100 {
            j.warn(format!("驅動器參數只讀到 {} 個，這次不比對", cur.len()));
            return;
        }
        self.apply(&cur.iter().map(|(k, v)| (*k, *v)).collect());
        // 和上次（第一次則和備份檔）比較，不同的記進參數變更紀錄
        let (snap, backup) = (self.dir().join(SNAPSHOT_FILE), self.dir().join(BACKUP_FILE));
        let (prev, src) = match load_csv(&snap) {
            Some(p) => (Some(p), "上次連線"),
            None => (load_csv(&backup), "備份檔"),
        };
        let rows: Vec<_> = match &prev {
            None => vec![change("驅動器", "全部參數", "", format!("{} 個", cur.len()), format!("第一次記錄，存成比對基準 {SNAPSHOT_FILE}"))],
            Some(p) => diff(p, &cur)
                .into_iter()
                .map(|(n, o, v)| change("驅動器", label(n), o, v, format!("讀取時發現和{src}不同（在面板、其他程式或之前改的）")))
                .collect(),
        };
        if prev.is_some() && !rows.is_empty() {
            let s: Vec<_> = rows.iter().take(8).map(|r| format!("{} {}→{}", r.item, r.old, r.new)).collect();
            let more = if rows.len() > 8 { "…" } else { "" };
            j.warn(format!("驅動器參數和{src}相比有 {} 個不同：{}{more}（已記入參數變更紀錄）", rows.len(), s.join("、")));
        }
        j.record(&rows);
        if let Err(e) = save_csv(&snap, &cur) {
            j.warn(format!("驅動器參數存檔失敗：{e}"));
        }
        self.set(|s| (s.params, s.params_time) = (cur, stamp("%H:%M:%S")));
    }

    /// 寫參數、讀回確認、記進參數變更紀錄
    fn write_params(&mut self, list: &[(u16, i32)], why: &str) -> Result<(), String> {
        for &(n, v) in list {
            let old = read_pa(&mut self.m, n).map_err(|e| e.to_string())?;
            if old == v {
                continue;
            }
            write_pa(&mut self.m, n, v).map_err(|e| e.to_string())?;
            self.wrote(n, old, v, why);
        }
        Ok(())
    }

    fn wrote(&mut self, n: u16, old: i32, v: i32, why: &str) {
        self.j().record(&[change("驅動器", label(n), old, v, format!("本程式寫入（{why}）"))]);
        let snap = self.dir().join(SNAPSHOT_FILE);
        if let Some(mut m) = load_csv(&snap) {
            m.insert(n, v);
            let _ = save_csv(&snap, &m);
        }
        self.set(|s| {
            s.params.insert(n, v);
        });
        let all = self.sh.st.lk().params.iter().map(|(k, v)| (*k, *v)).collect();
        self.apply(&all);
    }

    fn change_gains(&mut self, g: (i32, i32), why: &str) -> Result<(), MoveErr> {
        let old = (read_pa(&mut self.m, 5)?, read_pa(&mut self.m, 6)?);
        let r = set_gains(&mut self.m, g);
        for (n, o) in [(5u16, old.0), (6, old.1)] {
            // 就算中途失敗，也以驅動器裡實際的值為準
            if let Ok(v) = read_pa(&mut self.m, n) {
                if v != o {
                    self.wrote(n, o, v, why);
                }
            }
        }
        r
    }

    // ---------------------------------------------------------------- 待命
    fn idle(&mut self) {
        let j = self.j();
        let r = (|| -> Result<(), MoveErr> {
            let s = self.m.sample(2)?;
            self.polls += 1;
            if self.polls % 5 == 0 {
                let cmd = read_pa(&mut self.m, PA_SPEED1)?;
                let on = read_pa(&mut self.m, PA_SERVO_EN)? == 1;
                self.set(|st| st.servo = on);
                if cmd != 0 {
                    self.m.safe_stop();
                    j.warn(format!("待命中發現速度命令 PA24 = {cmd}（被其他程式改了？），已歸 0"));
                }
            }
            if self.monitor && self.polls % 2 == 0 {
                if let Ok(r) = self.m.link.read(MON_BASE, MON_LEN) {
                    self.set(|st| st.monitor = r.vals);
                }
            }
            let servo = self.sh.st.lk().servo;
            if let Some(p) = self.last_idle.replace(s) {
                let rpm = (s.pos - p.pos) as f64 / (s.t - p.t).max(0.01) * 60.0 / CPR;
                if servo && rpm.abs() > 5.0 && s.t - p.t < 1.0 && self.clock.now() > self.quiet_until {
                    self.m.safe_stop();
                    self.quiet_until = self.clock.now() + 2.0;
                    j.warn(format!("待命中偵測到馬達在轉（約 {rpm:.0} rpm），已送停止"));
                }
            }
            Ok(())
        })();
        let ok = r.is_ok();
        let was = std::mem::replace(&mut self.sh.st.lk().comm_ok, ok);
        match r {
            Ok(()) if !was => j.info("通訊恢復"),
            Err(e) if was => j.error(format!("通訊中斷：{e}")),
            _ => {}
        }
    }

    // ---------------------------------------------------------------- 移動
    fn motion(&mut self, c: Cmd, seq: u64) {
        let j = self.j();
        self.m.arm(seq);
        let testing = matches!(c, Cmd::Test(_));
        let r = self.ready().and_then(|()| match c {
            Cmd::Step { geo, delta, rpm, lo, hi, cap_mm } => {
                self.m.tol = self.m.tune.tol_counts(geo.cpm);
                let cur = self.m.sample(3)?.pos;
                let (target, note) = plan_step(&geo, cur, delta, lo, hi, cap_mm, self.m.tol).map_err(MoveErr::Fault)?;
                if let Some(n) = note {
                    j.warn(n);
                }
                let name = format!("移動 {:+.3} mm", geo.dmm(target - cur));
                self.one(&geo, target, rpm, lo, hi, &name, true).map(|_| ())
            }
            Cmd::Goto { geo, target, rpm, lo, hi, name } => {
                self.one(&geo, target, rpm, lo, hi, &format!("到 {name}"), true).map(|_| ())
            }
            Cmd::Test(job) => self.test(*job),
            Cmd::AutoTune(job) => self.autotune(*job),
            Cmd::Baseline { geo, a, b, rpm } => self.baseline(&geo, a, b, rpm),
            _ => Ok(()),
        });
        match r {
            Ok(()) => {}
            Err(MoveErr::Aborted) => j.warn("已中止移動"),
            Err(MoveErr::Fault(e)) => j.error(e),
            Err(MoveErr::Comm(e)) => {
                self.set(|s| s.comm_ok = false);
                j.error(e);
            }
        }
        self.quiet_until = self.clock.now() + 1.0;
        self.last_idle = None;
        let (l, n) = (self.m.learned, self.m.speed_writes);
        self.set(|s| {
            (s.busy, s.learned, s.rpm, s.speed_writes) = (false, l, 0.0, n);
            s.task.clear();
        });
        if testing {
            let _ = self.etx.send(Event::TestDone);
        }
        let _ = self.etx.send(Event::MoveDone);
    }

    fn ready(&mut self) -> Result<(), MoveErr> {
        if self.m.aborted() {
            return Err(MoveErr::Aborted); // 停止鍵比這個命令晚按
        }
        if !self.sh.st.lk().mode_ok {
            return Err(MoveErr::Fault("驅動器不是 485 速度模式，不能移動".into()));
        }
        let on = read_pa(&mut self.m, PA_SERVO_EN)? == 1;
        self.set(|s| s.servo = on);
        if !on {
            return Err(MoveErr::Fault("伺服沒有 ON，不能移動".into()));
        }
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn one(&mut self, g: &Geo, target: i64, rpm: i32, lo: Option<i64>, hi: Option<i64>, name: &str, say: bool) -> Result<(MoveResult, Vib), MoveErr> {
        self.set(|s| s.task = name.to_string());
        self.m.tol = self.m.tune.tol_counts(g.cpm);
        self.m.trace = Some(vec![]);
        let t0 = self.clock.now();
        let mark = self.ears.mark();
        let r = self.m.move_to(target, rpm, lo, hi);
        let tr = self.m.trace.take().unwrap_or_default();
        let res = match &r {
            Ok(x) => format!("final {:+.4} mm err {:+.4} mm corrections {}", g.mm(x.end), g.dmm(x.end - x.target), x.corrections),
            Err(e) => e.to_string(),
        };
        self.trace(g, name, target, rpm, lo, hi, t0, &tr, &res);
        let x = r?;
        if say {
            let err = g.dmm(x.end - x.target);
            let t = format!(
                "{name}：實際移動 {:+.3} mm → 位置 {:+.3} mm，誤差 {err:+.3} mm{}，{:.2} 秒{}",
                g.dmm(x.end - x.start),
                g.mm(x.end),
                if x.corrections > 0 { format!("（修正 {} 次）", x.corrections) } else { String::new() },
                x.total_s,
                x.inpos_s.map_or(String::new(), |t| format!("（到位 {t:.2} 秒）"))
            );
            if (x.end - x.target).abs() <= self.m.tol { self.j().info(t) } else { self.j().warn(t) }
        }
        // 停下來之後再看一下位置還有沒有在跳
        let still = self.m.still_noise(8).ok();
        let wave = cruise(&tr, 1e6 / self.m.acc_ms * self.m.learned.k);
        let ev = self.ears.evidence(mark, &self.ears.refs());
        let mut v = Vib { still, cruise: wave.as_ref().map(|w| (w.0, w.1)), ch: ev.clone().map(|e| e.map(|e| e.0)), flags: vec![] };
        let k = self.ears.cfg().sens;
        v.flags.extend(judge_encoder(&v, self.ears.base.lk().as_ref(), k));
        v.flags.extend(alarms(&v.ch, k));
        if say && !v.flags.is_empty() {
            self.j().warn(format!("{name}：偵測到振動。{}", v.flags.join("；")));
        }
        self.ears.add_move(name, &v, &ev, &wave, None);
        Ok((x, v))
    }

    /// 感測器打不開時說一聲，然後用剩下的繼續
    fn ears_ready(&self) {
        for e in self.ears.wait_ready(12.0, || self.m.aborted()) {
            self.j().warn(format!("{e}（這次不使用）"));
        }
    }

    /// 存檢測圖表。html = 報告的檔名；page = 要不要另外寫一頁 HTML（自動測試的報告本來就有）
    fn save_charts(&self, c: &Arc<Mutex<Check>>, html: PathBuf, page: bool) {
        self.ears.end_record(c);
        *self.sh.check.lk() = Some((c.clone(), html.clone()));
        let c = c.lk();
        match save_check(&c, &html, page) {
            Ok(n) => self.j().info(format!("檢測圖表：{}（{}）", html.file_name().unwrap_or_default().to_string_lossy(), n.join("、"))),
            Err(e) => self.j().warn(format!("檢測圖表寫不進去：{e}")),
        }
    }

    fn baseline(&mut self, g: &Geo, a: i64, b: i64, rpm: i32) -> Result<(), MoveErr> {
        let j = self.j();
        let _hold = self.ears.hold();
        self.ears_ready();
        let (lo, hi) = g.bounds(Some(a), Some(b));
        let gains = (read_pa(&mut self.m, 5)?, read_pa(&mut self.m, 6)?);
        j.info("開始錄振動基準：請讓周圍保持平常的安靜，不要說話");
        let chk = self.ears.record("錄基準", vec![("感測器".into(), self.ears.describe())]);
        let r = (|| {
            self.set(|s| s.task = "錄基準：靜止".into());
            let mark = self.ears.mark();
            let mut still = self.m.still_noise(70)?;
            let mut cr = vec![None::<f64>; CLASSES.len()];
            self.one(g, b, rpm.min(600), lo, hi, "就位", false)?;
            for (f, n) in [(0.15, 1), (0.4, 1), (0.7, 2), (1.0, 3)] {
                let v = ((rpm as f64 * f).round() as i32).max(MIN_RPM);
                for i in 0..2 * n {
                    let (p, d) = if i % 2 == 0 { (a, "到 A") } else { (b, "到 B") };
                    let (_, x) = self.one(g, p, v, lo, hi, &format!("錄基準 {v} rpm {d}"), false)?;
                    still = still.max(x.still.unwrap_or(0.0)).max(self.m.still_noise(16)?);
                    if let Some((q, w)) = x.cruise {
                        let c = &mut cr[crate::vibe::class(q)];
                        *c = Some(c.unwrap_or(0.0).max(w));
                    }
                }
            }
            Ok(Baseline { time: stamp("%Y-%m-%d %H:%M"), gains, rpm, still, cruise: cr, ch: self.ears.learn(mark) })
        })();
        self.ears.end_record(&chk);
        let new: Baseline = r?;
        let old = self.ears.base.lk().replace(new.clone());
        if let Err(e) = new.save(&self.dir()) {
            j.warn(format!("基準存不進去：{e}"));
        }
        let used: Vec<_> = (0..2).filter(|i| new.ch[*i].is_some()).map(|i| NAMES[i]).collect();
        let text = format!("PA5/PA6 = {}/{}，最高 {rpm} rpm，編碼器{}", gains.0, gains.1, used.iter().map(|n| format!("、{n}")).collect::<String>());
        j.record(&[change("程式設定", "振動基準", old.map_or("（未錄）".into(), |o| o.time), new.time.clone(), text.clone())]);
        j.info(format!("振動基準錄好了：{text}"));
        Ok(())
    }

    /// 每次移動的取樣寫進 logs/trace_日期.csv（格式和 Python 版相同）
    #[allow(clippy::too_many_arguments)]
    fn trace(&mut self, g: &Geo, name: &str, target: i64, rpm: i32, lo: Option<i64>, hi: Option<i64>, t0: f64, tr: &[TraceRow], res: &str) {
        self.move_no += 1;
        let id = format!("{}-{}", stamp("%H%M%S"), self.move_no);
        let mm = |r: Option<i64>| r.map_or(String::new(), |r| format!("{:.4}", g.mm(r)));
        let head = format!(
            "# {name} | target {} mm | {rpm} rpm | lo {} hi {} | lead {} mm/rev | PA40/41 {}/{} | {} | {res}",
            mm(Some(target)), mm(lo), mm(hi), g.mm_per_rev, self.m.acc_ms, self.m.dec_ms, self.m.learned.text()
        );
        let mut s = csv_row(&[id.as_str(), "0", &head]);
        for r in tr {
            s += &csv_row(&[
                id.clone(),
                format!("{:.4}", r.t - t0),
                r.event.clone(),
                format!("{:.4}", g.mm(r.pos)),
                format!("{:.4}", g.dmm(target - r.pos)),
                r.speed_reg.to_string(),
                r.cmd.map_or(String::new(), |c| c.to_string()),
            ]);
        }
        let p = self.sh.journal.logs_dir().join(stamp("trace_%Y%m%d.csv"));
        let _ = append_csv(&p, "move,t_s,event,pos_mm,to_go_mm,speed_rpm,cmd_rpm", &s);
    }

    fn test(&mut self, job: Job) -> Result<(), MoveErr> {
        let j = self.j();
        let _hold = self.ears.hold();
        self.ears_ready();
        let mut job = job;
        job.conditions.push(("振動偵測".into(), self.ears.describe()));
        let mut run = Run::new(job.clone(), &reports_dir(&self.dir()));
        let chk = self.ears.record(job.kind.name(), job.conditions.clone());
        let html = run.html.clone();
        run.check = Some(chk.clone());
        j.info(format!("開始自動測試「{}」，共 {} 次移動", job.kind.name(), run.total));
        *self.sh.run.lk() = Some(run);
        let sh = self.sh.clone();
        let with = |f: &mut dyn FnMut(&mut Run)| {
            if let Some(r) = sh.run.lk().as_mut() {
                f(r)
            }
        };
        let (lo, hi) = job.geo.bounds(Some(job.a), Some(job.b));
        let t0 = self.clock.now();
        let mut csv_err = false;
        let (mut streak, mut told, mut dead) = (0, 0, [false; 2]);
        let r = (|| {
            for i in 0..job.len() {
                let it = job.item(i);
                with(&mut |r| r.now = it.label.clone());
                let (x, vib) = self.one(&job.geo, it.target, it.rpm, lo, hi, &it.label, false)?;
                let after = self.clock.now();
                let mut row = Row::new(&job, i, &it, &x, after - t0);
                if vib.flags.is_empty() {
                    streak = 0;
                } else {
                    streak += 1;
                    told += 1;
                    if told <= 20 {
                        j.warn(format!("{}：偵測到振動。{}{}", row.label, vib.flags.join("；"), if told == 20 { "（之後的只寫進 CSV）" } else { "" }));
                    }
                }
                row.vib = vib;
                for (k, d) in dead.iter_mut().enumerate() {
                    if let (false, ChanSt::Failed(e)) = (*d, self.ears.state(k)) {
                        *d = true;
                        j.warn(format!("{}中斷：{e}。測試繼續，後面沒有這個感測器的資料", NAMES[k]));
                    }
                }
                if !row.ok && it.group.is_some() {
                    j.warn(format!("{}：誤差 {:+.4} mm 超過 ±{} mm", row.label, row.err_mm, job.pass_mm));
                }
                with(&mut |r| {
                    if let (Err(e), false) = (r.push(row.clone()), csv_err) {
                        csv_err = true;
                        j.warn(format!("測試資料寫不進去：{e}"));
                    }
                });
                if streak >= 3 && self.ears.cfg().stop {
                    return Err(MoveErr::Fault("連續 3 次移動都偵測到振動，已停止測試（可以在「振動檢測」頁關掉這個功能）".into()));
                }
                self.wait(job.dwell_s - 0.3)?; // 看振動時已經停了約 0.3 秒
            }
            Ok(())
        })();
        let why = match &r {
            Ok(()) => String::new(),
            Err(MoveErr::Aborted) => "使用者停止".to_string(),
            Err(e) => e.to_string(),
        };
        with(&mut |r| {
            r.ended = Some(why.clone());
            let (pass, text) = r.verdict();
            let head = if pass { "合格" } else if why.is_empty() { "不合格" } else { "未完成" };
            let t = format!("「{}」{head}：{text}", job.kind.name());
            if pass { j.info(t) } else { j.warn(t) }
            match r.write_html() {
                Ok(()) => j.info(format!("報告：{}", r.html.file_name().unwrap_or_default().to_string_lossy())),
                Err(e) => j.warn(format!("報告寫不進去：{e}")),
            }
        });
        self.save_charts(&chk, html, false);
        r
    }

    fn wait(&self, s: f64) -> Result<(), MoveErr> {
        let end = self.clock.now() + s;
        while self.clock.now() < end {
            if self.m.aborted() {
                return Err(MoveErr::Aborted);
            }
            self.clock.sleep((end - self.clock.now()).min(0.05));
        }
        Ok(())
    }

    fn autotune(&mut self, mut job: TuneJob) -> Result<(), MoveErr> {
        let j = self.j();
        let _hold = self.ears.hold();
        self.ears_ready();
        job.ears = self.ears.clone();
        let job = &job;
        self.m.tol = self.m.tune.tol_counts(job.geo.cpm);
        let csv = reports_dir(&self.dir()).join(stamp("%Y%m%d_%H%M%S_剛性AutoTune.csv"));
        let before = (read_pa(&mut self.m, 5)?, read_pa(&mut self.m, 6)?);
        let mut run = TuneRun {
            started: stamp("%Y-%m-%d %H:%M:%S"),
            before,
            after: None,
            levels: vec![],
            now: String::new(),
            ended: None,
            ok: false,
            csv,
        };
        *self.sh.tune.lk() = Some(run.clone());
        j.info(format!("開始 Auto-tune 剛性，原值 PA5/PA6 = {}/{}，在 {:+.1}～{:+.1} mm 之間來回", before.0, before.1, job.geo.mm(job.p1), job.geo.mm(job.p2)));
        let html = run.csv.with_extension("html");
        let chk = self.ears.record("剛性 Auto-tune", vec![("振動偵測".into(), self.ears.describe())]);
        let (clock, sh) = (self.clock.clone(), self.sh.clone());
        let mut traces: Vec<(String, i64, Vec<TraceRow>, String)> = vec![];
        let r = autotune::autotune(&mut self.m, clock.clone(), job, &mut run, &mut |t, label, res, tr| {
            *sh.tune.lk() = Some(t.clone());
            sh.st.lk().task = format!("Auto-tune：{}", t.now);
            if !label.is_empty() {
                let txt = res.map_or("沒有完成".into(), |x| format!("err {:+.4} mm corrections {}", job.geo.dmm(x.end - x.target), x.corrections));
                traces.push((label.into(), res.map_or(0, |x| x.target), tr, txt));
            }
        });
        *self.sh.tune.lk() = Some(run.clone());
        {
            let mut c = chk.lk();
            c.kv.push(("結果".into(), run.ended.clone().unwrap_or_default()));
            for l in &run.levels {
                let mut t = l.state_text();
                if l.inpos_s > 0.0 {
                    t += &format!("，到位 {:.2} 秒，誤差 RMS {:.4} mm", l.inpos_s, l.err_rms);
                }
                if !l.why.is_empty() {
                    t += &format!("（{}）", l.why);
                }
                c.kv.push((format!("PA5 = {}、PA6 = {}", l.kp, l.ti), t));
            }
        }
        self.save_charts(&chk, html, true);
        for (label, target, tr, txt) in traces {
            let t0 = tr.first().map_or(0.0, |r| r.t);
            self.trace(&job.geo, &label, target, job.rpm, job.lo, job.hi, t0, &tr, &txt);
        }
        // 以驅動器裡實際的值為準來記錄
        let now = (read_pa(&mut self.m, 5), read_pa(&mut self.m, 6));
        let restored = match now {
            (Ok(kp), Ok(ti)) => {
                for (n, o, v) in [(5, before.0, kp), (6, before.1, ti)] {
                    if o != v {
                        self.wrote(n, o, v, "一鍵 Auto-tune 剛性");
                    }
                }
                run.ok || (kp, ti) == before
            }
            _ => {
                j.record(&[change("驅動器", "PA5/PA6（剛性）", format!("{}/{}", before.0, before.1), "不明", "Auto-tune 中途通訊中斷，沒能還原，下次連線會再比對")]);
                false
            }
        };
        let text = run.ended.clone().unwrap_or_default();
        if run.ok {
            j.info(format!("Auto-tune 完成：{text}"));
        }
        let _ = self.etx.send(Event::TuneDone { before, restored });
        match r {
            Err(MoveErr::Aborted) => {
                j.warn(format!("Auto-tune 停止：{text}"));
                Ok(())
            }
            Err(MoveErr::Fault(_)) => Err(MoveErr::Fault(format!("Auto-tune 沒有完成：{text}"))),
            r => r,
        }
    }
}

/// 寫 HTML、每個感測器的 PNG 和頻譜 CSV；回傳有圖的感測器
pub fn save_check(c: &Check, html: &Path, page: bool) -> Result<Vec<&'static str>, String> {
    if page {
        write_atomic(html, crate::chart::page(c).as_bytes()).map_err(|e| e.to_string())?;
    }
    crate::chart::save_csv(c, html).map_err(|e| e.to_string())?;
    crate::chart::save_pngs(c, html)
}

pub fn reports_dir(dir: &Path) -> PathBuf {
    dir.join("reports")
}
