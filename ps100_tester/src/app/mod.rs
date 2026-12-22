//! 視窗介面：狀態、事件、對話框、停止與關閉。各分頁在 tabs.rs。
mod dialogs;
mod tab_vibe;
mod tabs;
mod tabs2;
mod widgets;

use crate::autotune::{TuneJob, PA_KP, PA_TI};
use crate::controller::*;
use crate::geo::{Geo, CPR, MIN_SPAN_MM};
use crate::motion::{Learned, MIN_RPM};
use crate::params::*;
use crate::record::{change, Journal, Level};
use crate::sensor::{list_mics, Sensors, ACC, MIC};
use crate::settings::Settings;
use crate::sim::SimCfg;
use crate::testrun::{Job, Kind};
use crate::util::{num, stamp, Lock};
use crate::vibe::{Baseline, Check};
use dialogs::Dialog;
use eframe::egui::{self, Color32, Key, Modifiers, RichText};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

pub const VERSION: &str = concat!("Rust ", env!("CARGO_PKG_VERSION"));
const RED: Color32 = Color32::from_rgb(198, 40, 40);
const ORANGE: Color32 = Color32::from_rgb(176, 88, 0);
const GREEN: Color32 = Color32::from_rgb(27, 120, 55);
const BLUE: Color32 = Color32::from_rgb(23, 105, 176);
const GRAY: Color32 = Color32::from_rgb(96, 108, 122);
const LEFT_W: f32 = 464.0;

/// 每次移動大約寫幾次速度命令（PA24）；超過 MANY_WRITES 的測試要先確認
const WRITES_PER_MOVE: usize = 5;
const MANY_WRITES: usize = 10_000;

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Tab {
    Manual,
    Test,
    Tune,
    Vibe,
    Params,
    Monitor,
    Record,
}

impl Tab {
    const ALL: [(Tab, &'static str); 7] = [
        (Tab::Manual, "手動操作"),
        (Tab::Test, "自動測試"),
        (Tab::Tune, "剛性 Auto-tune"),
        (Tab::Vibe, "振動檢測"),
        (Tab::Params, "驅動器參數"),
        (Tab::Monitor, "監看與警報"),
        (Tab::Record, "變更紀錄"),
    ];
}

/// 模擬情境
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Scene {
    Normal,
    Vibrates,
    Friction,
    Squeal,
    BadComm,
}

impl Scene {
    const ALL: [(Scene, &'static str); 5] = [
        (Scene::Normal, "一般（和實機相近）"),
        (Scene::Vibrates, "調硬就容易振動"),
        (Scene::Friction, "摩擦大又不均勻"),
        (Scene::Squeal, "調硬會尖叫（編碼器看不到）"),
        (Scene::BadComm, "通訊偶爾掉包"),
    ];
    fn cfg(self, start: i64, baud: u32) -> SimCfg {
        let c = SimCfg { start_pos: start, baud, travel: (start - 40 * CPR as i64, start + 40 * CPR as i64), ..Default::default() };
        match self {
            Scene::Normal => c,
            Scene::Vibrates => SimCfg { loop_delay: 0.002, ..c },
            Scene::Friction => SimCfg { fc: 20000.0, ripple: 0.3, ..c },
            Scene::Squeal => SimCfg { squeal_kp: Some(300.0), ..c },
            Scene::BadComm => SimCfg { fail_rate: 0.01, ..c },
        }
    }
}

pub struct App {
    base: PathBuf,
    sim: bool,
    /// 模擬用虛擬時間（只有自動化測試會開）
    pub fast_sim: bool,
    pub scene: Scene,
    pub j: Arc<Journal>,
    pub set: Settings,
    saved: Settings,
    pub ctl: Option<Controller>,
    /// 最近一次連線的資料（中斷連線後還看得到測試結果和曲線）
    sh: Option<Arc<Shared>>,
    mon_on: bool,
    /// 這次連線已經加進累計的速度命令次數
    writes_seen: u64,
    pub kind: Kind,
    st: State,
    pub tab: Tab,
    dialog: Option<Dialog>,
    ports: Vec<(String, String)>,
    pub ears: Arc<Sensors>,
    pub live: Option<tab_vibe::Live>,
    last_live: Option<Arc<Mutex<Check>>>,
    mics: Vec<String>,
    goto_mm: f64,
    calib: (f64, f64),
    pa_filter: String,
    pa_diff_only: bool,
    pa_edit: Option<(u16, i32)>,
    backup: PaMap,
    files: Vec<PathBuf>,
    restore_file: Option<PathBuf>,
    rec: Vec<Vec<String>>,
    rec_time: Option<std::time::SystemTime>,
    closing: bool,
    save_failed: bool,
}

fn no_state() -> State {
    State {
        connected: false,
        comm_ok: true,
        busy: false,
        task: String::new(),
        servo: false,
        mode_ok: true,
        pos: None,
        rpm: 0.0,
        max_rpm: crate::motion::MAX_RPM_SOFT,
        learned: Learned::initial(9600),
        params: PaMap::new(),
        params_time: String::new(),
        monitor: vec![],
        speed_writes: 0,
    }
}

/// 中文字型（Windows 內建），載入失敗就用預設字型
pub fn setup_style(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::default();
    for f in ["msjh.ttc", "mingliu.ttc", "msyh.ttc"] {
        let win = std::env::var_os("WINDIR").map_or(PathBuf::from("C:/Windows"), PathBuf::from);
        if let Ok(b) = std::fs::read(win.join("Fonts").join(f)) {
            fonts.font_data.insert("zh".into(), Arc::new(egui::FontData::from_owned(b)));
            fonts.families.entry(egui::FontFamily::Proportional).or_default().insert(0, "zh".into());
            fonts.families.entry(egui::FontFamily::Monospace).or_default().push("zh".into());
            break;
        }
    }
    ctx.set_fonts(fonts);
    ctx.set_theme(egui::Theme::Light);
    ctx.all_styles_mut(|s| {
        use egui::{FontId, TextStyle::*};
        s.text_styles = [
            (Small, FontId::proportional(12.5)),
            (Body, FontId::proportional(15.0)),
            (Button, FontId::proportional(15.0)),
            (Heading, FontId::proportional(18.0)),
            (Monospace, FontId::monospace(14.0)),
        ]
        .into();
        s.spacing.item_spacing = egui::vec2(8.0, 7.0);
        s.spacing.button_padding = egui::vec2(10.0, 5.0);
        s.spacing.interact_size.y = 26.0;
    });
    ctx.style_mut_of(egui::Theme::Light, |s| {
        s.visuals.widgets.noninteractive.fg_stroke.color = Color32::from_rgb(28, 36, 48);
        s.visuals.widgets.inactive.fg_stroke.color = Color32::from_rgb(28, 36, 48);
    });
}

impl App {
    pub fn new(ctx: &egui::Context, base: &Path, sim: bool) -> App {
        setup_style(ctx);
        let j = Arc::new(Journal::new(base));
        let mut a = App {
            base: base.to_path_buf(),
            sim,
            fast_sim: false,
            scene: Scene::Normal,
            j,
            set: Settings::default(),
            saved: Settings::default(),
            ctl: None,
            sh: None,
            mon_on: false,
            writes_seen: 0,
            kind: Kind::Repeat,
            st: no_state(),
            tab: Tab::Manual,
            dialog: None,
            ports: vec![],
            ears: Sensors::none(),
            live: None,
            last_live: None,
            mics: list_mics(),
            goto_mm: 0.0,
            calib: (100.0, 100.0),
            pa_filter: String::new(),
            pa_diff_only: false,
            pa_edit: None,
            backup: PaMap::new(),
            files: vec![],
            restore_file: None,
            rec: vec![],
            rec_time: None,
            closing: false,
            save_failed: false,
        };
        a.open_data();
        a.refresh_ports();
        a
    }

    pub fn dir(&self) -> PathBuf {
        self.j.dir.clone()
    }

    /// 開啟資料夾：模擬時全部放在 sim 子資料夾，不和真的紀錄混在一起
    fn open_data(&mut self) {
        let dir = if self.sim { self.base.join("sim") } else { self.base.clone() };
        self.j = Arc::new(Journal::new(&dir));
        let fresh = !dir.join(crate::settings::FILE).exists();
        let (mut s, msg) = Settings::load(if self.sim && fresh { &self.base } else { &dir });
        let old_version = std::mem::replace(&mut s.program_version, VERSION.into());
        if let Some(m) = msg {
            self.j.warn(m);
        }
        self.j.info(format!("程式啟動（{VERSION}）{}", if self.sim { "【模擬模式：不會動到真的驅動器】" } else { "" }));
        if old_version != VERSION && !self.sim {
            self.j.record(&[change("程式", "版本", old_version, VERSION, "改用 Rust 版測試程式")]);
        }
        self.saved = s.clone();
        self.set = s;
        if let Err(e) = self.set.save(&dir) {
            self.save_failed = true;
            self.j.error(format!("設定存不進 {}：{e}", dir.display()));
        }
        self.st = no_state();
        self.rec_time = None;
        self.refresh_files();
        self.stop_live();
        self.last_live = None;
        self.sh = None;
        *self.ears.base.lk() = Baseline::load(&dir);
        self.setup_ears();
    }

    fn setup_ears(&self) {
        self.ears.configure(self.set.vibe.clone(), self.sim, if self.sim { "" } else { &self.set.port });
    }

    fn refresh_ports(&mut self) {
        self.ports = crate::modbus::list_ports();
        if self.set.port.is_empty() {
            if let Some(p) = self.ports.first() {
                self.set.port = p.0.clone();
            }
        }
    }

    /// 可以拿來比對、還原的參數檔
    fn refresh_files(&mut self) {
        let mut v = vec![self.base.join(BACKUP_FILE)];
        if let Ok(d) = std::fs::read_dir(self.dir().join("backups")) {
            let mut b: Vec<_> = d.flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|x| x == "csv")).collect();
            b.sort();
            b.reverse();
            v.extend(b);
        }
        v.retain(|p| p.exists());
        if self.restore_file.as_ref().is_none_or(|p| !v.contains(p)) {
            self.restore_file = v.first().cloned();
        }
        self.backup = self.restore_file.as_ref().and_then(|p| load_csv(p)).unwrap_or_default();
        self.files = v;
    }

    pub fn state(&self) -> &State {
        &self.st
    }
    pub fn dialog_open(&self) -> bool {
        self.dialog.is_some()
    }

    fn msg(&mut self, title: &str, text: impl Into<String>) {
        self.dialog = Some(Dialog::Msg(title.into(), text.into()));
    }

    pub fn post(&mut self, c: Cmd) {
        if let Some(x) = &self.ctl {
            x.post(c);
            self.st = x.state(); // 馬上變成「忙碌」，按鈕不會被連按兩次
        }
    }

    // ---------------------------------------------------------------- 連線
    pub fn connect(&mut self) {
        let s = &self.set;
        let conn = if self.sim {
            Conn::Sim { cfg: self.scene.cfg(s.last_raw.unwrap_or(0), s.baud), fast: self.fast_sim }
        } else {
            if s.port.trim().is_empty() {
                return self.msg("沒有選序列埠", "請先選 USB 轉 RS-485 的序列埠。");
            }
            Conn::Serial { port: s.port.clone(), baud: s.baud, fmt: s.fmt.clone(), slave: s.slave }
        };
        self.j.info(match &conn {
            Conn::Serial { port, baud, fmt, slave } => format!("連線 {port}（{baud} {fmt}，站號 {slave}）…"),
            _ => "連線到模擬驅動器…".into(),
        });
        let c = Controller::start(conn, s.tune, s.learned, self.j.clone(), self.ears.clone());
        self.sh = Some(c.sh.clone());
        self.mon_on = false;
        self.writes_seen = 0;
        self.ctl = Some(c);
    }

    /// 停馬達並中斷連線。false = 沒能確認停止
    fn disconnect(&mut self) -> bool {
        let Some(mut c) = self.ctl.take() else { return true };
        let ok = c.shutdown();
        self.events(&c);
        let st = c.state();
        if st.pos.is_some() {
            self.set.last_raw = st.pos;
        }
        self.keep_learned(st.learned);
        self.st = no_state();
        self.pa_edit = None;
        self.save();
        if st.pos.is_some() {
            self.j.info("已中斷連線");
        }
        ok
    }

    pub fn stop(&mut self) {
        if let Some(c) = &self.ctl {
            c.stop();
        }
    }

    fn keep_learned(&mut self, l: Learned) {
        if l.n > 0 && l.valid() {
            self.set.learned = Some(l);
        }
    }

    fn events(&mut self, c: &Controller) {
        while let Ok(e) = c.events.try_recv() {
            match e {
                Event::Connected { pos, gains } => self.on_connected(pos, gains),
                Event::MoveDone => {
                    let st = c.state();
                    self.set.last_raw = st.pos.or(self.set.last_raw);
                    self.set.speed_writes += st.speed_writes.saturating_sub(self.writes_seen);
                    self.writes_seen = st.speed_writes;
                    self.keep_learned(st.learned);
                }
                Event::TuneDone { before, restored } => {
                    self.set.gains_before = Some(before);
                    self.set.gains_pending = !restored;
                }
                Event::TestDone | Event::ConnFailed => {}
            }
        }
    }

    fn gains(&self, st: &State) -> Option<(i32, i32)> {
        Some((*st.params.get(&PA_KP)?, *st.params.get(&PA_TI)?))
    }

    fn on_connected(&mut self, pos: i64, gains: (i32, i32)) {
        if self.set.gains_pending {
            if self.set.gains_before.is_none_or(|b| b == gains) {
                self.set.gains_pending = false;
            } else {
                self.dialog = Some(Dialog::RestoreGains(gains));
            }
        }
        let Ok(g) = self.set.geo() else { return };
        let s = &mut self.set;
        if let (Some(a), Some(b)) = (s.a_raw, s.b_raw) {
            if g.mm(a) - g.mm(b) < MIN_SPAN_MM {
                (s.a_raw, s.b_raw) = (None, None);
                self.j.warn("存檔裡的 A/B 點順序不對（A 應在 ＋ 端、B 在 − 端），已清除，請重新設定。");
            }
        }
        let has = s.a_raw.is_some() || s.b_raw.is_some();
        let same = s.last_raw.is_some_and(|l| (pos - l).abs() as f64 <= (0.2 * g.cpm).max(2000.0));
        if same && has {
            // 確認之前先不讓它動（對話框開著時移動按鈕都是關的）
            self.dialog = Some(Dialog::KeepAb { pos, then: self.dialog.take().map(Box::new) });
        } else if !same {
            if has {
                let d = s.last_raw.map_or(String::new(), |l| format!("（差 {:.2} mm）", g.dmm(pos - l).abs()));
                self.j.warn("位置基準已改變，上次的 A/B 點已清除，請重新設定。");
                let then = self.dialog.take();
                self.msg(
                    "位置基準已改變",
                    format!("目前位置和上次關閉程式時不同{d}，可能驅動器重新上電過，或致動器被手動推動過。\n\n上次的 A/B 點已經不準，已清除，請重新設定。"),
                );
                if then.is_some() {
                    self.dialog = then;
                }
            }
            let s = &mut self.set;
            (s.a_raw, s.b_raw, s.zero_raw) = (None, None, Some(pos));
        }
        self.set.zero_raw.get_or_insert(pos);
        self.set.last_raw = Some(pos);
    }

    // ---------------------------------------------------------------- 設定
    /// 有變就存檔，並把使用者改的設定記進參數變更紀錄
    fn save(&mut self) {
        if let Some(l) = self.set.learned {
            let old = self.set.learned_rec;
            if old.is_none_or(|o| l.changed_much(&o)) {
                self.j.record(&[change(
                    "驅動器特性（自動量測）",
                    "加減速率倍率 / 延遲",
                    old.map_or(String::new(), |o| o.text()),
                    l.text(),
                    "程式每次移動自動量測，變化較大時才記錄",
                )]);
                self.set.learned_rec = Some(l);
            }
        }
        if self.set == self.saved {
            return;
        }
        let rows: Vec<_> = self
            .saved
            .tracked()
            .into_iter()
            .zip(self.set.tracked())
            .filter(|(o, n)| o.1 != n.1)
            .map(|(o, n)| change("程式設定", n.0, o.1, n.1, n.2))
            .collect();
        self.j.record(&rows);
        if self.set.tune != self.saved.tune {
            self.post(Cmd::Tune(self.set.tune));
        }
        self.setup_ears();
        self.saved = self.set.clone();
        match self.set.save(&self.dir()) {
            Ok(()) => self.save_failed = false,
            Err(e) if !self.save_failed => {
                self.save_failed = true;
                self.j.error(format!("設定存檔失敗：{e}"));
            }
            Err(_) => {}
        }
    }

    fn set_point(&mut self, is_a: bool, raw: i64) {
        let name = if is_a { "A 點" } else { "B 點" };
        let g = match self.set.geo() {
            Ok(g) => g,
            Err(e) => return self.msg("設定錯誤", e),
        };
        let a = if is_a { Some(raw) } else { self.set.a_raw };
        let b = if is_a { self.set.b_raw } else { Some(raw) };
        if let (Some(a), Some(b)) = (a, b) {
            if g.mm(a) - g.mm(b) < MIN_SPAN_MM {
                return self.msg(
                    "A/B 點設定錯誤",
                    format!(
                        "A 點是 ＋ 端、B 點是 − 端，A 必須比 B 大至少 {MIN_SPAN_MM} mm。\n這樣設定會變成 A = {:+.3} mm、B = {:+.3} mm。\n\n\
                         如果是 ＋／− 方向弄反了：先清除另一點，或切換「方向反轉」。",
                        g.mm(a),
                        g.mm(b)
                    ),
                );
            }
        }
        (self.set.a_raw, self.set.b_raw) = (a, b);
        self.j.info(format!("{name} 設為 {:+.3} mm", g.mm(raw)));
    }

    fn set_invert(&mut self, on: bool) {
        let s = &mut self.set;
        s.invert = on;
        std::mem::swap(&mut s.a_raw, &mut s.b_raw);
        let swapped = s.a_raw.is_some() || s.b_raw.is_some();
        self.j.warn(format!(
            "方向{}：＋／− 按鈕的實際方向對調了。{}",
            if on { "已反轉" } else { "恢復原本" },
            if swapped { "A、B 點已互換（A 仍是 ＋ 端），可動範圍不變。" } else { "" }
        ));
    }

    // ---------------------------------------------------------------- 移動
    /// 現在不能移動的原因
    fn blocked(&self) -> Option<&'static str> {
        let s = &self.st;
        if !s.connected {
            Some("尚未連線")
        } else if !s.comm_ok {
            Some("通訊中斷")
        } else if !s.mode_ok {
            Some("驅動器不是 485 速度模式")
        } else if s.busy {
            Some("移動中")
        } else if !s.servo {
            Some("伺服沒有 ON")
        } else if s.pos.is_none() {
            Some("還沒讀到位置")
        } else {
            None
        }
    }

    /// 速度 → 轉速，超出範圍時回傳說明
    fn rpm_of(&self, g: &Geo, mms: f64) -> Result<i32, String> {
        let r = g.mms_to_rpm(mms).round();
        let mm = |rpm: i32| num((g.rpm_to_mms(rpm as f64).abs() * 10.0).round() / 10.0);
        if r < MIN_RPM as f64 {
            Err(format!("速度太慢：最低 {} mm/s（{MIN_RPM} rpm）", mm(MIN_RPM)))
        } else if r > self.st.max_rpm as f64 {
            Err(format!("速度太快：最高 {} mm/s（{} rpm，PA23 的限制）", mm(self.st.max_rpm), self.st.max_rpm))
        } else {
            Ok(r as i32)
        }
    }

    fn plan(&self) -> Result<(Geo, i32, Option<i64>, Option<i64>), String> {
        let g = self.set.geo()?;
        let rpm = self.rpm_of(&g, self.set.speed_mm_s)?;
        let (lo, hi) = g.bounds(self.set.a_raw, self.set.b_raw);
        Ok((g, rpm, lo, hi))
    }

    fn step(&mut self, sign: f64) {
        match self.plan() {
            Ok((geo, rpm, lo, hi)) => {
                let delta = geo.raw(sign * self.set.step_mm) - geo.zero;
                self.post(Cmd::Step { geo, delta, rpm, lo, hi, cap_mm: self.set.cap_mm });
            }
            Err(e) => self.msg("不能移動", e),
        }
    }

    fn goto(&mut self, target: i64, name: String) {
        match self.plan() {
            Ok((geo, rpm, lo, hi)) => self.post(Cmd::Goto { geo, target, rpm, lo, hi, name }),
            Err(e) => self.msg("不能移動", e),
        }
    }

    /// 依畫面上的條件產生自動測試
    fn build_job(&self) -> Result<Job, String> {
        let (g, rpm, _, _) = self.plan()?;
        let (Some(a), Some(b)) = (self.set.a_raw, self.set.b_raw) else {
            return Err("請先到「手動操作」設定 A 點和 B 點".into());
        };
        let t = &self.set.test;
        let span = g.mm(a) - g.mm(b);
        let (mut runs, mut points, mut rpms) = (t.cycles, vec![], vec![]);
        let mut extra = vec![];
        match self.kind {
            Kind::Cycle => extra.push(("來回次數".to_string(), t.cycles.to_string())),
            Kind::Repeat => {
                runs = t.runs;
                points = Job::even_points(a, b, t.points);
                extra.push(("位置點數".into(), format!("{} 點，每點每個方向停 {} 次", t.points, t.runs)));
            }
            Kind::Step => {
                runs = t.step_runs;
                if t.step_mm > span {
                    return Err(format!("每步 {} mm 比 A～B 的行程（{span:.1} mm）還長", num(t.step_mm)));
                }
                points = Job::step_points(&g, a, b, t.step_mm);
                if points.len() > 5000 {
                    return Err("每步太小，步數超過 5000，請加大每步的距離".into());
                }
                extra.push(("每步距離".into(), format!("{} mm × {} 步，來回 {} 次", num(t.step_mm), points.len() - 1, t.step_runs)));
            }
            Kind::Sweep => {
                runs = t.sweep_runs;
                let n = t.sweep_n.max(2);
                for i in 0..n {
                    let v = t.sweep_from + (t.sweep_to - t.sweep_from) * i as f64 / (n - 1) as f64;
                    rpms.push(self.rpm_of(&g, v)?);
                }
                rpms.dedup();
                extra.push(("速度範圍".into(), format!("{}～{} mm/s，{} 段，每段來回 {} 次", num(t.sweep_from), num(t.sweep_to), rpms.len(), t.sweep_runs)));
            }
        }
        if points.windows(2).any(|w| (w[1] - w[0]).abs() <= self.set.tune.tol_counts(g.cpm)) {
            return Err("點和點之間的距離比定位容許誤差還小，請減少點數或加大每步距離".into());
        }
        let p = |n: u16| self.st.params.get(&n).map_or("?".to_string(), |v| v.to_string());
        let mut c: Vec<(String, String)> = vec![];
        if self.sim {
            c.push(("資料來源".into(), format!("模擬驅動器（{}），不是實機！", Scene::ALL.iter().find(|s| s.0 == self.scene).map_or("", |s| s.1))));
        }
        c.extend([
            ("A 點 / B 點".to_string(), format!("{:+.3} / {:+.3} mm（行程 {span:.3} mm）", g.mm(a), g.mm(b))),
            ("螺桿導程".into(), format!("{} mm/圈，皮帶輪比 {}{}", num(self.set.lead_mm), num(self.set.ratio), if self.set.invert { "，方向反轉" } else { "" })),
            ("設定速度".into(), format!("{} mm/s（{rpm} rpm）", num(self.set.speed_mm_s))),
            ("停留時間".into(), format!("{} 秒", num(t.dwell_s))),
        ]);
        c.extend(extra);
        c.extend([
            ("定位容許誤差".into(), format!("{} mm，最多修正 {} 次", num(self.set.tune.tol_mm), self.set.tune.max_corr)),
            ("驅動器參數".into(), format!("PA5/PA6 = {}/{}，PA40/PA41 = {}/{} ms", p(5), p(6), p(40), p(41))),
            ("通訊".into(), format!("{} {}", self.set.baud, self.set.fmt)),
            ("程式版本".into(), VERSION.into()),
        ]);
        Ok(Job { kind: self.kind, geo: g, a, b, rpm, dwell_s: t.dwell_s, pass_mm: t.pass_mm, runs, points, rpms, note: t.note.clone(), conditions: c })
    }

    fn start_test(&mut self, confirmed: bool) {
        match self.build_job() {
            Ok(j) if !confirmed && j.len() * WRITES_PER_MOVE > MANY_WRITES => self.dialog = Some(Dialog::LongTest(j.len())),
            Ok(j) => self.post(Cmd::Test(Box::new(j))),
            Err(e) => self.msg("不能開始測試", e),
        }
    }

    fn tune_job(&self) -> Result<TuneJob, String> {
        let (g, rpm, _, _) = self.plan()?;
        let (Some(a), Some(b)) = (self.set.a_raw, self.set.b_raw) else {
            return Err("請先到「手動操作」設定 A 點和 B 點".into());
        };
        TuneJob::new(g, a, b, rpm)
    }

    fn start_tune(&mut self) {
        match self.tune_job() {
            Ok(job) => {
                // 先把原值存進設定檔：就算中途當機，下次連線也能提醒還原
                self.set.gains_before = self.gains(&self.st);
                self.set.gains_pending = true;
                self.save();
                self.post(Cmd::AutoTune(Box::new(job)));
            }
            Err(e) => self.msg("不能 Auto-tune", e),
        }
    }

    fn start_baseline(&mut self) {
        match (self.plan(), self.set.a_raw, self.set.b_raw) {
            (Ok((geo, rpm, _, _)), Some(a), Some(b)) => self.post(Cmd::Baseline { geo, a, b, rpm }),
            (Err(e), _, _) => self.msg("不能錄基準", e),
            _ => self.msg("不能錄基準", "請先到「手動操作」設定 A 點和 B 點"),
        }
    }

    /// 這次會用到的感測器
    fn ear_names(&self) -> String {
        let v = &self.set.vibe;
        ["編碼器"].into_iter().chain(v.mic_on.then_some("麥克風")).chain(v.acc_on.then_some("加速度計")).collect::<Vec<_>>().join("、")
    }

    fn backup_params(&mut self) {
        let p = self.dir().join("backups").join(stamp("PS100_params_%Y%m%d_%H%M%S.csv"));
        let r = std::fs::create_dir_all(p.parent().unwrap_or(&self.base)).and_then(|()| save_csv(&p, &self.st.params));
        match r {
            Ok(()) => self.j.info(format!("驅動器參數已備份到 backups/{}", p.file_name().unwrap_or_default().to_string_lossy())),
            Err(e) => self.j.error(format!("備份失敗：{e}")),
        }
        self.refresh_files();
    }
}

pub fn open_path(p: &Path) {
    let _ = std::process::Command::new("explorer").arg(p).spawn();
}

impl eframe::App for App {
    /// 視窗縮小時也會跑：事件、停止鍵、關閉
    fn logic(&mut self, ctx: &egui::Context, _: &mut eframe::Frame) {
        // Esc 一律停止；沒在打字時空白鍵也停止（並吃掉，不會誤按到有焦點的按鈕）
        let typing = ctx.egui_wants_keyboard_input();
        let space = !typing && ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Space));
        if ctx.input(|i| i.key_pressed(Key::Escape)) || space {
            self.stop();
        }
        if let Some(c) = self.ctl.take() {
            self.st = c.state();
            let was = self.dialog.is_some();
            self.events(&c);
            let dead = !self.st.connected && c.finished();
            self.ctl = Some(c);
            if dead {
                self.disconnect();
                if !was {
                    self.msg("連線失敗", "驅動器沒有回應。請檢查：\n• 驅動器有沒有上電\n• 序列埠、鮑率、格式、站號對不對\n• 有沒有其他程式（Python 版也算）占用序列埠\n\n詳細原因在下面的紀錄。");
                }
            }
        }
        // 驅動器裡的值已經等於調整前的值（還原成功，或還沒開始調就被擋下來）
        if self.set.gains_pending && self.st.connected && !self.st.busy && self.dialog.is_none() && self.gains(&self.st) == self.set.gains_before {
            self.set.gains_pending = false;
        }
        if let Some(b) = self.ears.found_baud.lk().take() {
            self.set.vibe.acc_baud = b;
        }
        if !typing {
            self.save();
        }
        if ctx.input(|i| i.viewport().close_requested()) && !self.closing {
            let ok = self.disconnect();
            self.stop_live();
            self.closing = true;
            if !ok {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                self.dialog = Some(Dialog::CloseFail);
            }
        }
        ctx.request_repaint_after_secs(if self.ctl.is_some() || self.live.is_some() { 0.05 } else { 0.5 });
    }

    fn ui(&mut self, ui: &mut egui::Ui, _: &mut eframe::Frame) {
        egui::Panel::top("top").show(ui, |ui| {
            ui.add_space(4.0);
            self.top_bar(ui);
            ui.add_space(4.0);
        });
        egui::Panel::bottom("log").resizable(true).default_size(150.0).min_size(70.0).show(ui, |ui| self.log_view(ui));
        egui::CentralPanel::default().show(ui, |ui| {
            // 對話框開著時分頁不能操作，但上面的停止鍵永遠可以按
            ui.add_enabled_ui(self.dialog.is_none(), |ui| {
                ui.horizontal(|ui| {
                    for (t, n) in Tab::ALL {
                        if ui.selectable_label(self.tab == t, RichText::new(n).size(16.0)).clicked() {
                            self.tab = t;
                        }
                    }
                });
                ui.separator();
                match self.tab {
                    Tab::Manual => self.tab_manual(ui),
                    Tab::Test => self.tab_test(ui),
                    Tab::Tune => self.tab_tune(ui),
                    Tab::Vibe => self.tab_vibe(ui),
                    Tab::Params => self.tab_params(ui),
                    Tab::Monitor => self.tab_monitor(ui),
                    Tab::Record => self.tab_record(ui),
                }
            });
        });
        self.show_dialog(ui.ctx());
        let want = self.tab == Tab::Monitor;
        if self.st.connected && want != self.mon_on {
            self.mon_on = want;
            self.post(Cmd::Monitor(want));
        }
    }

    fn on_exit(&mut self, _: Option<&eframe::glow::Context>) {
        self.disconnect();
        self.stop_live();
    }
}

impl App {
    fn log_view(&self, ui: &mut egui::Ui) {
        ui.add_space(2.0);
        egui::ScrollArea::vertical().auto_shrink([false, false]).stick_to_bottom(true).show(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 2.0;
            self.j.with_lines(|l| {
                for x in &l[l.len().saturating_sub(200)..] {
                    let c = match x.level {
                        Level::Info => ui.visuals().text_color(),
                        Level::Warn => ORANGE,
                        Level::Error => RED,
                    };
                    ui.label(RichText::new(format!("{}  {}", x.time, x.text)).size(13.5).color(c));
                }
            });
        });
    }
}

/// 給測試用：最近一次的測試、Auto-tune 有沒有在跑
impl App {
    pub fn last_run(&self) -> Option<crate::testrun::Run> {
        self.sh.as_ref()?.run.lk().clone()
    }
    pub fn last_tune(&self) -> Option<crate::autotune::TuneRun> {
        self.sh.as_ref()?.tune.lk().clone()
    }
}
