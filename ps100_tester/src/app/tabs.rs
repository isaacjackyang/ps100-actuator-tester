//! 各分頁的內容：上方狀態列、手動操作、自動測試、剛性 Auto-tune。參數、監看、紀錄在 tabs2.rs。
use super::widgets::*;
use super::*;
use crate::autotune::{State as LevelState, TuneRun};
use crate::modbus::{BAUDS, FORMATS};
use crate::testrun::Run;
use eframe::egui::{vec2, ComboBox, Grid, ScrollArea, Ui};
use egui_plot::{HLine, Line, Plot, PlotPoints, Points};

const PLOT_S: f64 = 20.0;

impl App {
    // ---------------------------------------------------------------- 上方：連線、狀態、停止
    pub(super) fn top_bar(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            let stop = egui::Button::new(RichText::new("停止\nEsc / 空白鍵").size(20.0).strong().color(Color32::WHITE)).fill(RED);
            if sized(ui, true, stop, vec2(170.0, 84.0)).clicked() {
                self.stop();
            }
            ui.vertical(|ui| {
                ui.horizontal(|ui| self.conn_row(ui));
                ui.horizontal(|ui| self.status_row(ui));
            });
        });
    }

    fn conn_row(&mut self, ui: &mut Ui) {
        let off = self.ctl.is_none();
        let free = self.dialog.is_none();
        ui.add_enabled_ui(off && free, |ui| {
            let mut sim = self.sim;
            if ui.checkbox(&mut sim, "模擬").on_hover_text("不接驅動器，用程式模擬。資料另外存在 sim 資料夾").changed() {
                self.save();
                self.sim = sim;
                self.open_data();
            }
            if self.sim {
                let name = Scene::ALL.iter().find(|s| s.0 == self.scene).map_or("", |s| s.1);
                let l = ui.label("情境");
                ComboBox::from_id_salt("scene").width(190.0).selected_text(name).show_ui(ui, |ui| {
                    for (s, n) in Scene::ALL {
                        ui.selectable_value(&mut self.scene, s, n);
                    }
                }).response.labelled_by(l.id);
            } else {
                let port = if self.set.port.is_empty() { "選序列埠".into() } else { self.set.port.clone() };
                let l = ui.label("序列埠");
                ComboBox::from_id_salt("port").width(110.0).selected_text(port).show_ui(ui, |ui| {
                    for (p, d) in self.ports.clone() {
                        ui.selectable_value(&mut self.set.port, p.clone(), format!("{p}  {d}"));
                    }
                }).response.labelled_by(l.id);
                if ui.button("重新整理").clicked() {
                    self.refresh_ports();
                }
            }
            let l = ui.label("鮑率");
            ComboBox::from_id_salt("baud").width(80.0).selected_text(self.set.baud.to_string()).show_ui(ui, |ui| {
                for b in BAUDS {
                    ui.selectable_value(&mut self.set.baud, b, b.to_string());
                }
            }).response.labelled_by(l.id);
            let l = ui.label("格式");
            ComboBox::from_id_salt("fmt").width(60.0).selected_text(self.set.fmt.clone()).show_ui(ui, |ui| {
                for f in FORMATS {
                    ui.selectable_value(&mut self.set.fmt, f.to_string(), f);
                }
            }).response.labelled_by(l.id);
            let l = ui.label("站號");
            ui.add(egui::DragValue::new(&mut self.set.slave).range(1..=254).speed(0.0).update_while_editing(false)).labelled_by(l.id);
        });
        ui.add_enabled_ui(free, |ui| {
            if off {
                if big(ui, true, "連線", BLUE, vec2(90.0, 30.0)) {
                    self.connect();
                }
            } else if sized(ui, true, egui::Button::new("中斷連線"), vec2(90.0, 30.0)).clicked() && !self.disconnect() {
                self.msg("注意", "中斷連線時沒能確認停止命令，請確認馬達已經停止！");
            }
        });
        if self.sim {
            chip(ui, "模擬模式", ORANGE);
        }
        for (i, t) in [(MIC, "麥克風收音中"), (ACC, "加速度計")] {
            if self.ears.on(i) {
                chip(ui, t, BLUE);
            }
        }
    }

    fn status_row(&mut self, ui: &mut Ui) {
        let s = self.st.clone();
        let g = self.set.geo().ok();
        let pos = match (s.pos, &g) {
            (Some(p), Some(g)) if s.connected => format!("{:+.3} mm", g.mm(p)),
            _ => "—".into(),
        };
        ui.add_sized([190.0, 34.0], egui::Label::new(RichText::new(pos).size(28.0).strong()));
        if let (true, Some(g)) = (s.connected, &g) {
            ui.add_sized([110.0, 30.0], egui::Label::new(RichText::new(format!("{:.1} mm/s", g.rpm_to_mms(s.rpm))).size(16.0).color(GRAY)));
        }
        if self.ctl.is_none() {
            chip(ui, "未連線", GRAY);
        } else if !s.connected {
            chip(ui, "連線中…", ORANGE);
        } else if !s.comm_ok {
            chip(ui, "通訊中斷", RED);
        } else {
            chip(ui, "已連線", GREEN);
            if !s.mode_ok {
                chip(ui, "不是 485 速度模式", RED);
            }
            chip(ui, if s.servo { "伺服 ON" } else { "伺服 OFF" }, if s.servo { GREEN } else { ORANGE });
        }
        let idle = s.connected && !s.busy && self.dialog.is_none();
        ui.add_enabled_ui(idle, |ui| {
            if s.servo {
                if ui.button("關閉伺服").clicked() {
                    self.dialog = Some(Dialog::ServoOff);
                }
            } else if ui.button("開啟伺服").clicked() {
                self.post(Cmd::Servo(true));
            }
            if ui.button("清除警報").clicked() {
                self.post(Cmd::AlarmClear);
            }
            if s.connected && !s.mode_ok && ui.button("設為 485 速度模式").clicked() {
                self.dialog = Some(Dialog::SpeedMode);
            }
        });
        if s.busy {
            ui.spinner();
            ui.label(if s.task.is_empty() { "執行中" } else { &s.task });
        }
    }

    // ---------------------------------------------------------------- 手動操作
    pub(super) fn tab_manual(&mut self, ui: &mut Ui) {
        egui::Panel::left("manual").exact_size(LEFT_W).resizable(false).show(ui, |ui| {
            ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| self.manual_controls(ui));
        });
        egui::CentralPanel::default().show(ui, |ui| self.live_plot(ui));
    }

    fn manual_controls(&mut self, ui: &mut Ui) {
        let why = self.blocked();
        let go = why.is_none();
        let step = num(self.set.step_mm);
        // 先記下來，等下面的欄位都處理完再動：剛打好的數字才會算進去
        let mut press = 0.0;
        ui.horizontal(|ui| {
            if big(ui, go, format!("− {step} mm"), BLUE, vec2(190.0, 58.0)) {
                press = -1.0;
            }
            if big(ui, go, format!("＋ {step} mm"), BLUE, vec2(190.0, 58.0)) {
                press = 1.0;
            }
        });
        ui.horizontal(|ui| {
            ui.label("單步");
            for v in [0.1, 1.0, 5.0, 10.0, 50.0, 100.0] {
                if ui.selectable_label(self.set.step_mm == v, num(v)).clicked() {
                    self.set.step_mm = v;
                }
            }
        });
        Grid::new("motion").num_columns(2).show(ui, |ui| {
            num_field(ui, "單步距離", "按一次 ＋／− 移動多少", &mut self.set.step_mm, 0.01..=2000.0, "mm");
            num_field(ui, "移動速度", "＋／−、到 A/B 點、測試都用這個速度", &mut self.set.speed_mm_s, 0.1..=2000.0, "mm/s");
            if let Ok(g) = self.set.geo() {
                ui.label("");
                match self.rpm_of(&g, self.set.speed_mm_s) {
                    Ok(r) => dim(ui, format!("= {r} rpm")),
                    Err(e) => {
                        ui.colored_label(RED, e);
                    }
                }
                ui.end_row();
            }
        });
        if let Some(w) = why {
            if w != "移動中" {
                ui.colored_label(ORANGE, format!("現在不能移動：{w}"));
            }
        }
        if press != 0.0 {
            self.step(press);
        }
        ui.separator();

        let g = self.set.geo().ok();
        let txt = |r: Option<i64>| match (r, &g) {
            (Some(r), Some(g)) => format!("{:+.3} mm", g.mm(r)),
            _ => "未設定".into(),
        };
        let here = self.st.pos.filter(|_| self.st.connected && !self.st.busy);
        ui.label(RichText::new("A/B 點（軟體極限）").strong());
        for (is_a, name, r) in [(true, "A 點（＋端）", self.set.a_raw), (false, "B 點（−端）", self.set.b_raw)] {
            ui.horizontal(|ui| {
                ui.add_sized([92.0, 26.0], egui::Label::new(name));
                ui.add_sized([100.0, 26.0], egui::Label::new(RichText::new(txt(r)).strong()));
                let k = if is_a { "A" } else { "B" };
                if ui.add_enabled(here.is_some(), egui::Button::new(format!("設 {k} 在這裡"))).clicked() {
                    if let Some(p) = here {
                        self.set_point(is_a, p);
                    }
                }
                if ui.add_enabled(go && r.is_some(), egui::Button::new(format!("到 {k} 點"))).clicked() {
                    if let Some(r) = r {
                        self.goto(r, format!("{k} 點"));
                    }
                }
                if ui.add_enabled(r.is_some() && !self.st.busy, egui::Button::new(format!("清除 {k}"))).clicked() {
                    *(if is_a { &mut self.set.a_raw } else { &mut self.set.b_raw }) = None;
                    self.j.warn(format!("{k} 點已清除"));
                }
            });
        }
        if ui.add_enabled(here.is_some(), egui::Button::new("目前位置設為 0")).on_hover_text("只改顯示的數字，A/B 點的實際位置不變").clicked() {
            self.set.zero_raw = here;
            self.j.info("目前位置設為 0（A/B 點的實際位置不變，只是顯示的數字跟著改）");
        }
        ui.horizontal(|ui| {
            Grid::new("goto").num_columns(2).show(ui, |ui| {
                num_field(ui, "到指定位置", "以目前的 0 點為準", &mut self.goto_mm, -1e5..=1e5, "mm");
            });
            let both = self.set.a_raw.is_some() && self.set.b_raw.is_some();
            let b = ui.add_enabled(go && both, egui::Button::new("移動")).on_disabled_hover_text("要先設好 A 點和 B 點");
            if let (true, Some(g)) = (b.clicked(), &g) {
                let (t, name) = (g.raw(self.goto_mm), format!("{:+.3} mm", self.goto_mm));
                let (lo, hi) = g.bounds(self.set.a_raw, self.set.b_raw);
                if lo.is_some_and(|l| t < l) || hi.is_some_and(|h| t > h) {
                    self.msg("不能移動", format!("{name} 超出 A/B 點範圍"));
                } else {
                    self.goto(t, name);
                }
            }
        });
        ui.separator();
        let busy = self.st.busy;
        ui.add_enabled_ui(!busy, |ui| self.mech_setup(ui));
    }

    fn mech_setup(&mut self, ui: &mut Ui) {
        ui.label(RichText::new("機構").strong());
        Grid::new("mech").num_columns(2).show(ui, |ui| {
            num_field(ui, "螺桿導程", "螺桿轉一圈，滑台走多少", &mut self.set.lead_mm, 0.1..=1000.0, "mm/圈");
            num_field(ui, "皮帶輪比", "馬達轉幾圈，螺桿轉一圈（直接連接 = 1）", &mut self.set.ratio, 0.01..=100.0, ": 1");
            num_field(ui, "未設極限時單步上限", "那個方向還沒設 A/B 點時，一次最多走多少", &mut self.set.cap_mm, 0.1..=500.0, "mm");
        });
        let mut inv = self.set.invert;
        if ui.checkbox(&mut inv, "方向反轉").on_hover_text("＋ 按下去往反方向跑時切換").changed() {
            self.set_invert(inv);
        }
        ui.collapsing("導程校正（量實際走了多少）", |ui| {
            dim(ui, "用 ＋／− 走一段距離，用尺或百分表量滑台真正走了多少，再算出正確的導程。");
            Grid::new("cal").num_columns(2).show(ui, |ui| {
                num_field(ui, "程式顯示走了", "", &mut self.calib.0, 0.1..=5000.0, "mm");
                num_field(ui, "實際量到", "", &mut self.calib.1, 0.1..=5000.0, "mm");
            });
            let new = self.set.lead_mm * self.calib.1 / self.calib.0;
            if ui.button(format!("把導程改成 {} mm", num(new))).clicked() {
                self.set.lead_mm = (new * 1e4).round() / 1e4;
                self.calib = (100.0, 100.0);
            }
        });
        ui.collapsing("定位細部設定", |ui| {
            Grid::new("fine").num_columns(2).show(ui, |ui| {
                let t = &mut self.set.tune;
                num_field(ui, "定位容許誤差", "停下來的誤差超過這個就再修正一次", &mut t.tol_mm, 0.005..=1.0, "mm");
                int_field(ui, "最多修正次數", "", &mut t.max_corr, 0..=5, "次");
                num_field(ui, "低速段轉速", "停止前的慢速段；慢一點較準，快一點較省時間", &mut t.creep_rpm, 15.0..=40.0, "rpm");
                num_field(ui, "起步轉速", "從靜止推動機構用的最低轉速", &mut t.start_rpm, 30.0..=100.0, "rpm");
            });
            dim(ui, format!("量到的驅動器特性：{}", self.st.learned.text()));
        });
    }

    fn live_plot(&mut self, ui: &mut Ui) {
        let Ok(g) = self.set.geo() else { return };
        let mut pos: Vec<[f64; 2]> = vec![];
        let mut vel: Vec<[f64; 2]> = vec![];
        if let Some(sh) = &self.sh {
            let q = sh.samples.lk();
            if let Some(&(t1, _)) = q.back() {
                let mut last: Option<(f64, i64)> = None;
                let from = q.partition_point(|s| s.0 < t1 - PLOT_S);
                for &(t, p) in q.iter().skip(from) {
                    if let Some((t0, p0)) = last {
                        if t - t0 < 0.01 {
                            continue;
                        }
                        vel.push([t - t1, g.dmm(p - p0) / (t - t0)]);
                    }
                    pos.push([t - t1, g.mm(p)]);
                    last = Some((t, p));
                }
            }
        }
        let h = ((ui.available_height() - 70.0) / 2.0).max(100.0);
        let id = egui::Id::unique("live");
        ui.label("位置 (mm)，最近 20 秒");
        let (a, b) = (self.set.a_raw, self.set.b_raw);
        Plot::new("pos").height(h).link_axis(id, [true, false]).include_x(-PLOT_S).include_x(0.0).allow_scroll(false).y_grid_spacer(y_grid()).show(ui, |p| {
            p.line(Line::new("位置 mm", PlotPoints::from(pos)).color(BLUE).width(2.0));
            for (r, n) in [(a, "A 點"), (b, "B 點")] {
                if let Some(r) = r {
                    p.hline(HLine::new(n, g.mm(r)).color(RED).width(1.5));
                }
            }
        });
        ui.label("速度 (mm/s)");
        Plot::new("vel").height(h).link_axis(id, [true, false]).include_x(-PLOT_S).include_x(0.0).include_y(-10.0).include_y(10.0).allow_scroll(false).y_grid_spacer(y_grid()).show(ui, |p| {
            p.line(Line::new("速度 mm/s", PlotPoints::from(vel)).color(GREEN).width(2.0))
        });
    }

    // ---------------------------------------------------------------- 自動測試
    pub(super) fn tab_test(&mut self, ui: &mut Ui) {
        let sh = self.sh.clone();
        let running = self.st.busy && sh.as_ref().is_some_and(|s| s.run.lk().as_ref().is_some_and(|r| r.ended.is_none()));
        egui::Panel::left("test").exact_size(LEFT_W).resizable(false).show(ui, |ui| {
            ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                ui.add_enabled_ui(!running, |ui| self.test_setup(ui));
                if running {
                    return;
                }
                let (job, why) = (self.build_job(), self.blocked());
                let start = big(ui, why.is_none() && job.is_ok(), "開始測試", GREEN, vec2(200.0, 46.0));
                match (&job, why) {
                    (Err(e), _) => {
                        ui.colored_label(ORANGE, e);
                    }
                    (_, Some(w)) => {
                        ui.colored_label(ORANGE, format!("現在不能開始：{w}"));
                    }
                    (Ok(j), _) => {
                        dim(ui, format!("共 {} 次移動；第一次是移動到 B 點，不列入統計", j.len()));
                        let (n, sum) = ((j.len() * WRITES_PER_MOVE) as i64, self.set.speed_writes as i64);
                        dim(ui, format!("大約寫 {} 次速度命令 PA24（累計 {} 次；可能會用到 EEPROM 壽命）", crate::util::commas(n), crate::util::commas(sum)));
                        let b = if self.ears.base.lk().is_some() { "" } else { "；還沒錄基準，只判斷停止後的跳動" };
                        dim(ui, format!("振動偵測：{}{b}", self.ear_names()));
                    }
                }
                if start {
                    self.start_test(false);
                }
            });
        });
        egui::CentralPanel::default().show(ui, |ui| {
            let guard = sh.as_ref().map(|s| s.run.lk());
            match guard.as_ref().and_then(|g| g.as_ref()) {
                Some(r) => run_view(ui, r),
                None => dim(ui, "還沒有測試結果。測試條件設好後按「開始測試」，每一筆會即時寫進 reports 資料夾，結束後自動產生報告。"),
            }
        });
    }

    fn test_setup(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            for k in Kind::ALL {
                if ui.selectable_label(self.kind == k, RichText::new(k.name()).size(16.0)).clicked() {
                    self.kind = k;
                }
            }
        });
        dim(ui, self.kind.help());
        ui.separator();
        let t = &mut self.set.test;
        Grid::new("tp").num_columns(2).show(ui, |ui| {
            match self.kind {
                Kind::Cycle => {
                    int_field(ui, "來回次數", "A→B→A 算一次", &mut t.cycles, 1..=100_000, "次");
                }
                Kind::Repeat => {
                    int_field(ui, "位置點數", "A～B 之間平均分布，含兩端", &mut t.points, 2..=50, "點");
                    int_field(ui, "每點次數", "每個方向各停幾次", &mut t.runs, 2..=1000, "次");
                }
                Kind::Sweep => {
                    num_field(ui, "最低速度", "", &mut t.sweep_from, 0.1..=2000.0, "mm/s");
                    num_field(ui, "最高速度", "", &mut t.sweep_to, 0.1..=2000.0, "mm/s");
                    int_field(ui, "速度段數", "", &mut t.sweep_n, 2..=30, "段");
                    int_field(ui, "每段來回", "", &mut t.sweep_runs, 1..=1000, "次");
                }
                Kind::Step => {
                    num_field(ui, "每步距離", "", &mut t.step_mm, 0.05..=1000.0, "mm");
                    int_field(ui, "來回次數", "B→A→B 算一次", &mut t.step_runs, 1..=1000, "次");
                }
            }
            num_field(ui, "每次停留", "到位後等多久再走下一步", &mut t.dwell_s, 0.0..=3600.0, "秒");
            num_field(ui, "合格標準 ±", "誤差超過這個就算不合格", &mut t.pass_mm, 0.001..=10.0, "mm");
            if self.kind != Kind::Sweep {
                num_field(ui, "移動速度", "和「手動操作」是同一個設定", &mut self.set.speed_mm_s, 0.1..=2000.0, "mm/s");
            }
            let l = ui.label("備註");
            ui.add(egui::TextEdit::singleline(&mut t.note).desired_width(250.0).hint_text("寫進報告，例如：負載 5 kg")).labelled_by(l.id);
            ui.end_row();
        });
    }

    // ---------------------------------------------------------------- 剛性 Auto-tune
    pub(super) fn tab_tune(&mut self, ui: &mut Ui) {
        let t = self.last_tune();
        egui::Panel::left("tune").exact_size(LEFT_W).resizable(false).show(ui, |ui| self.tune_setup(ui));
        egui::CentralPanel::default().show(ui, |ui| match &t {
            Some(t) => tune_view(ui, t),
            None => dim(ui, "調整時，每一級的量測結果會列在這裡。"),
        });
    }

    fn tune_setup(&mut self, ui: &mut Ui) {
        let (kp, ti) = self.gains(&self.st).unwrap_or((0, 0));
        ui.label(RichText::new("自動調整剛性").size(18.0).strong());
        ui.label("在 A/B 點之間自動來回，把速度環逐級調硬（PA5 比例增益↑、PA6 積分時間↓），出現振動或定位變差就停，再選有一倍餘量、定位最快的一級。");
        Grid::new("g").num_columns(2).show(ui, |ui| {
            ui.label("目前 PA5 / PA6");
            ui.label(RichText::new(if kp == 0 { "—".into() } else { format!("{kp} Hz / {ti} ms") }).size(18.0).strong());
            ui.end_row();
            if let Some(b) = self.set.gains_before {
                ui.label("上次調整前");
                ui.label(format!("{} Hz / {} ms", b.0, b.1));
                ui.end_row();
            }
        });
        let (job, why) = (self.tune_job(), self.blocked());
        if big(ui, why.is_none() && job.is_ok() && kp > 0, "一鍵 Auto-tune", GREEN, vec2(260.0, 56.0)) {
            self.dialog = Some(Dialog::AutoTune);
        }
        match (&job, why) {
            (_, Some("移動中")) => {}
            (Err(e), _) => {
                ui.colored_label(ORANGE, e);
            }
            (_, Some(w)) => {
                ui.colored_label(ORANGE, format!("現在不能開始：{w}"));
            }
            (Ok(j), _) => dim(ui, format!("會在 {:+.1}～{:+.1} mm 之間來回（{:.0} mm）", j.geo.mm(j.p1), j.geo.mm(j.p2), j.stroke())),
        }
        ui.add_space(8.0);
        if let Some(b) = self.set.gains_before.filter(|b| *b != (kp, ti)) {
            let idle = self.st.connected && !self.st.busy;
            if sized(ui, idle, egui::Button::new(format!("還原成調整前的值（{}/{}）", b.0, b.1)), vec2(260.0, 34.0)).clicked() {
                self.post(Cmd::SetGains(b, "還原 Auto-tune 前的值".into()));
            }
        }
        ui.add_space(8.0);
        dim(ui, "調完之後，建議到「自動測試」跑一次重複精度確認。換負載、換皮帶或改機構後要重調。");
        dim(ui, format!("用來判斷振動的感測器：{}（在「振動檢測」頁設定）。聲音和加速度是和原本的增益比較，不用先錄基準。", self.ear_names()));
        dim(ui, "偵測不一定百分之百：聽到異音請按停止，並還原。");
    }
}

/// 縱軸刻度：大約 5 格，取 1、2、5 的倍數
fn y_grid() -> impl Fn(egui_plot::GridInput) -> Vec<egui_plot::GridMark> {
    egui_plot::uniform_grid_spacer(|i| {
        let x = ((i.bounds.1 - i.bounds.0) / 5.0).max(1e-9);
        let p = 10f64.powf(x.log10().floor());
        let s = p * [1.0, 2.0, 5.0, 10.0].into_iter().find(|m| x <= m * p * 1.001).unwrap_or(10.0);
        [s, s, s]
    })
}

fn run_view(ui: &mut Ui, r: &Run) {
    let (pass, text) = r.verdict();
    ui.horizontal(|ui| {
        ui.label(RichText::new(format!("{}　{}", r.job.kind.name(), r.started)).size(16.0).strong());
        match (&r.ended, pass) {
            (None, _) => chip(ui, "測試中", BLUE),
            (_, true) => chip(ui, "合格", GREEN),
            (Some(e), _) if e.is_empty() => chip(ui, "不合格", RED),
            _ => chip(ui, "未完成", ORANGE),
        }
        if r.ended.is_some() {
            if ui.add_enabled(r.html.exists(), egui::Button::new("開啟報告")).clicked() {
                open_path(&r.html);
            }
            if ui.button("開啟資料夾").clicked() {
                if let Some(d) = r.html.parent() {
                    open_path(d);
                }
            }
        }
    });
    if r.ended.is_none() {
        let left = r.rows.last().map_or(String::new(), |l| {
            let s = l.at_s / r.rows.len() as f64 * (r.total - r.rows.len()) as f64;
            if s >= 7200.0 { format!("，約剩 {:.1} 小時", s / 3600.0) } else if s >= 90.0 { format!("，約剩 {:.0} 分鐘", s / 60.0) } else { format!("，約剩 {s:.0} 秒") }
        });
        ui.add(egui::ProgressBar::new(r.rows.len() as f32 / r.total as f32).text(format!("{} / {}{left}", r.rows.len(), r.total)));
        dim(ui, r.now.clone());
    } else {
        ui.label(text);
    }
    let pts = |ok: bool| -> Vec<[f64; 2]> {
        let c = r.counted();
        let step = c.len().div_ceil(4000).max(1);
        c.iter().enumerate().filter(|(i, x)| x.ok == ok && (!ok || i % step == 0)).map(|(i, x)| [i as f64 + 1.0, x.err_mm]).collect()
    };
    let lim = r.job.pass_mm;
    ui.label("每次移動的誤差 (mm)，紅線 = 合格標準");
    let h = (ui.available_height() * 0.42).max(120.0);
    Plot::new("err").height(h).include_y(lim * 1.2).include_y(-lim * 1.2).include_x(0.0).allow_scroll(false).y_grid_spacer(y_grid()).show(ui, |p| {
        for v in [lim, -lim] {
            p.hline(HLine::new("合格標準", v).color(RED).width(1.5));
        }
        p.points(Points::new("合格", PlotPoints::from(pts(true))).radius(3.0).color(BLUE));
        p.points(Points::new("不合格", PlotPoints::from(pts(false))).radius(4.0).color(RED));
    });
    ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| {
        Grid::new("stat").num_columns(12).striped(true).spacing(vec2(12.0, 5.0)).show(ui, |ui| {
            for h in ["分組", "次數", "平均誤差", "±3σ", "最大誤差", "時間 s", "到位 s", "最高 mm/s", "修正", "振動", "不合格", ""] {
                ui.label(RichText::new(h).strong());
            }
            ui.end_row();
            for s in r.overall().iter().chain(r.groups().iter()) {
                ui.label(&s.name);
                for t in [
                    s.n.to_string(),
                    format!("{:+.4}", s.mean),
                    format!("{:.4}", 3.0 * s.sd),
                    format!("{:.4}", s.worst),
                    format!("{:.2}", s.t_mean),
                    s.in_mean.map_or("—".into(), |t| format!("{t:.2}")),
                    format!("{:.1}", s.peak),
                    s.corrections.to_string(),
                    s.vib.to_string(),
                ] {
                    cell(ui, t);
                }
                let n = RichText::new(s.ng.to_string());
                cell(ui, if s.ng > 0 { n.color(RED).strong() } else { n });
                ui.label(""); // 最後一欄會吃掉剩下的寬度，留空
                ui.end_row();
            }
        });
    });
}

fn tune_view(ui: &mut Ui, t: &TuneRun) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(&t.started).strong());
        match (&t.ended, t.ok) {
            (None, _) => chip(ui, "調整中", BLUE),
            (_, true) => chip(ui, "完成", GREEN),
            _ => chip(ui, "沒有完成", RED),
        }
        let html = t.csv.with_extension("html");
        if t.ended.is_some() && ui.add_enabled(html.exists(), egui::Button::new("開啟檢測圖表")).clicked() {
            open_path(&html);
        }
    });
    ui.label(t.ended.as_ref().unwrap_or(&t.now));
    ui.add_space(6.0);
    ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| {
        Grid::new("lv").num_columns(12).striped(true).spacing(vec2(13.0, 7.0)).show(ui, |ui| {
            for (h, tip) in [
                ("PA5", ""),
                ("PA6", ""),
                ("結果", ""),
                ("到位 s", "從開始移動到進入容許誤差，平均"),
                ("誤差 mm", "停下來的誤差，RMS"),
                ("最大 mm", "停下來的誤差，最大的一次"),
                ("跟隨率", "減速到低速時，實際速度有沒有跟上命令；越接近 100% 越硬"),
                ("低速跳動", "低速等速跑時的位置跳動（counts）；變大代表開始振盪"),
                ("靜止跳動", "停著不動時的位置跳動（counts）"),
                ("聲音", "麥克風：最明顯的頻率是正常的幾倍（和原本的增益比）"),
                ("加速度", "加速度計：最明顯的頻率是正常的幾倍（和原本的增益比）"),
                ("", ""),
            ] {
                let l = ui.label(RichText::new(h).strong());
                if !tip.is_empty() {
                    l.on_hover_text(tip);
                }
            }
            ui.end_row();
            for l in &t.levels {
                let picked = t.after == Some((l.kp, l.ti));
                let b = |s: String| if picked { RichText::new(s).strong().color(GREEN) } else { RichText::new(s) };
                cell(ui, b(l.kp.to_string()));
                cell(ui, b(l.ti.to_string()));
                match &l.state {
                    LevelState::Running => ui.label("測試中…"),
                    LevelState::Good => ui.label(b(if picked { "選這個".into() } else { "正常".into() })),
                    LevelState::Vibrates => {
                        let r = ui.colored_label(RED, "振動");
                        if l.why.is_empty() { r } else { r.on_hover_text(&l.why) }
                    }
                    LevelState::Worse => ui.colored_label(ORANGE, "定位變差"),
                    LevelState::Fault(e) => ui.colored_label(RED, "異常").on_hover_text(e),
                    LevelState::Retested => ui.label("雜音，重測正常").on_hover_text(&l.why),
                };
                let n = l.inpos_s > 0.0;
                cell(ui, b(if n { format!("{:.2}", l.inpos_s) } else { "—".into() }));
                cell(ui, b(if n { format!("{:.4}", l.err_rms) } else { "—".into() }));
                cell(ui, b(if n { format!("{:.4}", l.err_max) } else { "—".into() }));
                cell(ui, b(l.follow.map_or("—".into(), |f| format!("{:.0}%", f * 100.0))));
                cell(ui, b(format!("{:.0}", l.rough)));
                cell(ui, b(format!("{:.0}", l.vib)));
                for e in l.ear {
                    cell(ui, b(e.map_or("—".into(), |r| format!("{r:.1} 倍"))));
                }
                ui.label("");
                ui.end_row();
            }
        });
    });
}
