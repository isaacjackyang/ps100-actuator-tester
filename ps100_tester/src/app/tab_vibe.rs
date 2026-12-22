//! 分頁：振動檢測（感測器設定、即時頻譜、錄基準、輸出圖表）
use super::widgets::*;
use super::*;
use crate::chart::SENSORS;
use crate::sensor::*;
use crate::vibe::{measure, Baseline, Check, Mv};
use eframe::egui::{vec2, ComboBox, Grid, ScrollArea, Ui};
use egui_plot::{Line, LineStyle, Plot, PlotPoints};
use std::sync::Mutex;

const NOW: Color32 = Color32::from_rgb(37, 125, 224);
const NORMAL: Color32 = Color32::from_rgb(156, 156, 156);

/// 圖例：一小段線加名稱
fn key(ui: &mut Ui, name: &str, c: Color32, dashed: bool) {
    dim(ui, name);
    let (r, _) = ui.allocate_exact_size(vec2(20.0, 12.0), egui::Sense::hover());
    let y = r.center().y;
    for (a, b) in if dashed { vec![(0.0, 8.0), (12.0, 20.0)] } else { vec![(0.0, 20.0)] } {
        ui.painter().line_segment([egui::pos2(r.left() + a, y), egui::pos2(r.left() + b, y)], egui::Stroke::new(2.0, c));
    }
}

/// 即時監測：開著感測器並記錄
pub struct Live {
    pub check: Arc<Mutex<Check>>,
    _hold: Hold,
}

impl App {
    pub(super) fn start_live(&mut self) {
        let hold = self.ears.hold();
        let check = self.ears.record("即時監測", vec![]);
        self.live = Some(Live { check, _hold: hold });
        self.j.info("開始振動監測");
    }
    pub(super) fn stop_live(&mut self) {
        if let Some(l) = self.live.take() {
            self.ears.end_record(&l.check);
            self.last_live = Some(l.check.clone());
            self.j.info("停止振動監測");
        }
    }

    /// 可以輸出圖表的資料：監測中的優先，其次是最近一次測試或監測
    fn chart_source(&self) -> Option<(Arc<Mutex<Check>>, Option<PathBuf>)> {
        if let Some(l) = &self.live {
            return Some((l.check.clone(), None));
        }
        let test = self.sh.as_ref().and_then(|s| s.check.lk().clone());
        match (&self.last_live, test) {
            (Some(l), Some(t)) if l.lk().started > t.0.lk().started => Some((l.clone(), None)),
            (_, Some(t)) => Some((t.0, Some(t.1))),
            (Some(l), None) => Some((l.clone(), None)),
            _ => None,
        }
    }

    /// 輸出圖表並打開
    pub(super) fn export_charts(&mut self) {
        let Some((c, html)) = self.chart_source() else { return };
        let mut c = c.lk().clone();
        let fresh = html.is_none();
        let html = html.unwrap_or_else(|| reports_dir(&self.dir()).join(stamp("%Y%m%d_%H%M%S_振動監測.html")));
        if fresh {
            c.kv.push(("感測器".into(), self.ears.describe()));
        }
        // 測試的報告已經有了就不要蓋掉
        match save_check(&c, &html, fresh || !html.exists()) {
            Ok(n) if n.is_empty() => self.msg("還沒有資料", "請先開始監測，或跑一次自動測試。"),
            Ok(n) => {
                self.j.info(format!("檢測圖表已輸出：{}（{}）", html.file_name().unwrap_or_default().to_string_lossy(), n.join("、")));
                if !self.fast_sim {
                    open_path(&html);
                }
            }
            Err(e) => self.msg("圖表輸出失敗", e),
        }
    }

    pub(super) fn tab_vibe(&mut self, ui: &mut Ui) {
        egui::Panel::left("vibe").exact_size(LEFT_W).resizable(false).show(ui, |ui| {
            ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| self.vibe_setup(ui));
        });
        egui::CentralPanel::default().show(ui, |ui| {
            ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| self.vibe_view(ui));
        });
    }

    fn sensor_state(&self, ui: &mut Ui, i: usize) {
        match self.ears.state(i) {
            ChanSt::Off => dim(ui, "關閉中（測試、Auto-tune 或監測時會自動打開）"),
            ChanSt::Opening => dim(ui, "打開中…"),
            ChanSt::On => {
                let t = self.ears.info(i).map_or(String::new(), |x| format!("使用中：{}，{:.0} Hz", x.name, x.fs));
                ui.colored_label(GREEN, t);
            }
            ChanSt::Failed(e) => {
                ui.colored_label(RED, e);
            }
        }
        let n = self.ears.note(i);
        if !n.is_empty() && self.ears.on(i) {
            ui.colored_label(ORANGE, n);
        }
    }

    fn vibe_setup(&mut self, ui: &mut Ui) {
        let busy = self.st.busy;
        ui.horizontal(|ui| {
            let on = self.live.is_some();
            if big(ui, true, if on { "停止監測" } else { "開始監測" }, if on { ORANGE } else { GREEN }, vec2(150.0, 44.0)) {
                if on { self.stop_live() } else { self.start_live() }
            }
            if big(ui, self.chart_source().is_some(), "輸出檢測圖表", BLUE, vec2(180.0, 44.0)) {
                self.export_charts();
            }
        });
        dim(ui, "圖表會存成一頁 HTML 報告，加上每個感測器一張 PNG。自動測試和 Auto-tune 結束時也會自動輸出。");
        ui.separator();
        let v = &mut self.set.vibe;
        ui.label(RichText::new("編碼器").strong());
        dim(ui, "一直開著，不用設定。看停止後和等速時的位置有沒有在跳。");
        ui.add_space(4.0);
        ui.add_enabled_ui(!busy, |ui| {
            ui.checkbox(&mut v.mic_on, RichText::new("麥克風").strong());
            ui.horizontal(|ui| {
                let l = ui.label("裝置");
                let name = if v.mic_dev.is_empty() { "自動選".to_string() } else { v.mic_dev.clone() };
                ComboBox::from_id_salt("mic").width(330.0).selected_text(name).show_ui(ui, |ui| {
                    ui.selectable_value(&mut v.mic_dev, String::new(), "自動選（避開有降噪的）");
                    for m in &self.mics {
                        ui.selectable_value(&mut v.mic_dev, m.clone(), m);
                    }
                }).response.labelled_by(l.id);
            });
        });
        if denoised(&self.set.vibe.mic_dev) {
            ui.colored_label(ORANGE, "這個麥克風有降噪，會把穩定的機械聲濾掉，不適合用來偵測。");
        }
        self.sensor_state(ui, MIC);
        dim(ui, "放在馬達旁邊、固定不動。Windows 的「音訊增強」請關掉，不然可能會濾掉機械聲。聲音不會存檔。");
        let v = &mut self.set.vibe;
        ui.add_space(4.0);
        ui.add_enabled_ui(!busy, |ui| {
            ui.checkbox(&mut v.acc_on, RichText::new("加速度計").strong());
            ui.horizontal(|ui| {
                let l = ui.label("序列埠");
                let name = if v.acc_port.is_empty() { "選序列埠".to_string() } else { v.acc_port.clone() };
                ComboBox::from_id_salt("acc").width(110.0).selected_text(name).show_ui(ui, |ui| {
                    for (p, d) in &self.ports {
                        ui.selectable_value(&mut v.acc_port, p.clone(), format!("{p}  {d}"));
                    }
                }).response.labelled_by(l.id);
                dim(ui, "鮑率、格式會自動偵測");
            });
        });
        self.sensor_state(ui, ACC);
        if ui.button("重新找裝置").clicked() {
            self.refresh_ports();
            self.mics = list_mics();
        }
        ui.separator();
        ui.label(RichText::new("正常狀態的基準").strong());
        let base = self.ears.base.lk().clone();
        match &base {
            None => {
                ui.colored_label(ORANGE, "還沒錄。沒有基準時，手動和自動測試只判斷停止後的跳動，聲音、加速度和等速跳動只記錄、不判斷（Auto-tune 不受影響）。");
            }
            Some(b) => {
                ui.label(format!("{} 錄的，PA5/PA6 = {}/{}，最高 {} rpm", b.time, b.gains.0, b.gains.1, b.rpm));
                for e in self.base_problems(b) {
                    ui.colored_label(ORANGE, e);
                }
            }
        }
        let why = self.blocked().or((self.set.a_raw.is_none() || self.set.b_raw.is_none()).then_some("要先設好 A 點和 B 點"));
        ui.horizontal(|ui| {
            if ui.add_enabled(why.is_none(), egui::Button::new("錄基準（會移動）")).clicked() {
                self.dialog = Some(Dialog::Baseline);
            }
            if let Some(w) = why.filter(|w| *w != "移動中") {
                ui.colored_label(ORANGE, w);
            }
        });
        Grid::new("vs").num_columns(2).show(ui, |ui| {
            num_field(ui, "振動門檻", "某個頻率持續超過正常的幾倍才算振動。太常誤判就調大", &mut self.set.vibe.sens, 1.5..=10.0, "倍");
        });
        ui.checkbox(&mut self.set.vibe.stop, "自動測試中連續 3 次都有振動就停止");
    }

    /// 基準和現在的狀況不合的地方
    fn base_problems(&self, b: &Baseline) -> Vec<String> {
        let mut v = vec![];
        if let Some(g) = self.gains(&self.st).filter(|g| *g != b.gains) {
            v.push(format!("現在的 PA5/PA6 是 {}/{}，和錄的時候不同，聲音會不一樣，建議重錄。", g.0, g.1));
        }
        for i in [MIC, ACC] {
            if self.ears.on(i) && self.ears.base_for(i).is_none() {
                v.push(format!("基準裡沒有現在這個{}的資料，要重錄才能判斷。", NAMES[i]));
            }
        }
        if self.set.geo().is_ok_and(|g| g.mms_to_rpm(self.set.speed_mm_s) > b.rpm as f64 * 1.1) {
            v.push("現在的速度比錄的時候快，超過的部分不會判斷。".into());
        }
        v
    }

    fn vibe_view(&mut self, ui: &mut Ui) {
        let src = self.chart_source().map(|x| x.0);
        let moves: Vec<Mv> = src.as_ref().map_or(vec![], |c| {
            let c = c.lk();
            c.moves[c.moves.len().saturating_sub(12)..].to_vec()
        });
        if let Some(c) = &src {
            let c = c.lk();
            ui.horizontal(|ui| {
                ui.label(RichText::new(format!("{}　{}", c.title, c.started)).strong());
                if c.flagged() > 0 { chip(ui, "有振動", RED) } else if !c.moves.is_empty() { chip(ui, "沒有偵測到振動", GREEN) }
            });
            ui.label(c.verdict());
        } else {
            dim(ui, "按「開始監測」看即時頻譜。監測時手動移動也會一起檢查和記錄。");
        }
        for i in [MIC, ACC] {
            if self.ears.on(i) {
                self.live_spectrum(ui, i);
            }
        }
        if moves.is_empty() {
            return;
        }
        ui.label(RichText::new("最近的移動").strong());
        Grid::new("mv").num_columns(6).striped(true).spacing(vec2(14.0, 5.0)).show(ui, |ui| {
            for h in ["動作", "停止跳動", "等速跳動", SENSORS[1], SENSORS[2], "結果"] {
                ui.label(RichText::new(h).strong());
            }
            ui.end_row();
            for m in moves.iter().rev() {
                ui.label(&m.label);
                cell(ui, m.vib.still.map_or("—".into(), |s| format!("{s:.0}")));
                cell(ui, m.vib.cruise.map_or("—".into(), |c| format!("{:.0}", c.1)));
                for x in &m.vib.ch {
                    cell(ui, x.map_or("—".into(), |x| x.ratio.map_or("無基準".into(), |r| format!("{r:.1} 倍"))));
                }
                if m.vib.flags.is_empty() {
                    ui.label("正常");
                } else {
                    ui.colored_label(RED, "振動").on_hover_text(m.vib.flags.join("\n"));
                }
                ui.end_row();
            }
        });
        dim(ui, "跳動的單位是 counts（131072 = 馬達一圈）。");
    }

    fn live_spectrum(&self, ui: &mut Ui, i: usize) {
        let Some(info) = self.ears.info(i) else { return };
        let f = self.ears.last(i, info.need);
        let Some(now) = f.last() else { return };
        let base = self.ears.base_for(i);
        let m = measure(&f, base.as_ref(), info.need).unwrap_or_default();
        let db = |v: f32| 20.0 * (v.max(1e-7) as f64).log10();
        ui.horizontal(|ui| {
            ui.label(RichText::new(NAMES[i]).strong());
            let lv = if i == MIC { format!("{:.0} dB", db(m.level)) } else { format!("{:.3} g", m.level) };
            ui.label(format!("強度 {lv}，最強 {:.0} Hz", now.hz.get((0..now.band.len()).max_by(|a, b| now.band[*a].total_cmp(&now.band[*b])).unwrap_or(0)).copied().unwrap_or(0.0)));
            if let Some(r) = m.ratio {
                let bad = r as f64 > self.set.vibe.sens;
                ui.label(RichText::new(format!("正常的 {r:.1} 倍{}", if bad { "（振動）" } else { "" })).color(if bad { RED } else { GREEN }).strong());
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                // 圖例放在圖外面，才不會蓋到曲線
                if m.ratio.is_some() {
                    key(ui, "門檻", GRAY, true);
                    key(ui, "正常", NORMAL, false);
                }
                key(ui, "現在", NOW, false);
            });
        });
        let pts = |v: &[f32], k: f64| PlotPoints::from(v.iter().zip(&info.centers).map(|(v, f)| [(*f as f64).log10(), db(*v) + k]).collect::<Vec<_>>());
        let normal = base.as_ref().and_then(|b| b.normal(now.rpm));
        let (lo, hi) = ((info.centers[0] as f64).log10(), (info.centers[info.centers.len() - 1] as f64).log10());
        Plot::new(("spec", i))
            .height(190.0)
            .allow_scroll(false)
            .allow_drag(false)
            .allow_zoom(false)
            .include_x(lo)
            .include_x(hi)
            .include_y(if i == MIC { -90.0 } else { -60.0 })
            .include_y(if i == MIC { -20.0 } else { 0.0 })
            .x_grid_spacer(|g| {
                (0..6).flat_map(|d| [1.0, 2.0, 5.0].map(|m| (m * 10f64.powi(d)).log10())).filter(|x| (g.bounds.0..=g.bounds.1).contains(x)).map(|value| egui_plot::GridMark { value, step_size: 0.25 }).collect()
            })
            .y_grid_spacer(move |g| {
                // 麥克風每 10 dB、加速度每 10 倍（20 dB）一條
                let d = if i == MIC { 10.0 } else { 20.0 };
                let n = |v: f64| (v / d) as i32;
                (n(g.bounds.0) - 1..=n(g.bounds.1) + 1).map(|k| k as f64 * d).filter(|v| (g.bounds.0..=g.bounds.1).contains(v)).map(|value| egui_plot::GridMark { value, step_size: d }).collect()
            })
            .x_axis_formatter(|m, _| {
                let f = 10f64.powf(m.value);
                if f >= 999.0 { format!("{} kHz", num((f / 100.0).round() / 10.0)) } else { format!("{f:.0} Hz") }
            })
            .y_axis_formatter(move |m, _| if i == MIC { format!("{:.0} dB", m.value) } else { format!("{} g", num(10f64.powf(m.value / 20.0))) })
            .label_formatter(move |pos| match pos {
                egui_plot::HoverPosition::NearDataPoint { plot_name, position, .. } => {
                    let v = if i == MIC { format!("{:.0} dB", position.y) } else { format!("{:.4} g", 10f64.powf(position.y / 20.0)) };
                    Some(format!("{plot_name}\n{:.0} Hz\n{v}", 10f64.powf(position.x)))
                }
                _ => None,
            })
            .show(ui, |p| {
                if let Some(n) = &normal {
                    p.line(Line::new("正常", pts(n, 0.0)).color(NORMAL).width(2.0));
                    p.line(Line::new("門檻", pts(n, 20.0 * self.set.vibe.sens.log10())).color(GRAY).width(1.5).style(LineStyle::dashed_loose()));
                }
                p.line(Line::new("現在", pts(&now.band, 0.0)).color(NOW).width(2.0));
            });
    }
}
