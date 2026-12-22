//! 分頁：驅動器參數、監看與警報、變更紀錄
use super::widgets::*;
use super::*;
use eframe::egui::{vec2, ComboBox, Grid, ScrollArea, Ui};

fn file_name(p: &Path) -> String {
    p.file_name().unwrap_or_default().to_string_lossy().into_owned()
}

impl App {
    pub(super) fn tab_params(&mut self, ui: &mut Ui) {
        let idle = self.st.connected && !self.st.busy;
        let have = !self.st.params.is_empty();
        ui.horizontal(|ui| {
            if ui.add_enabled(idle, egui::Button::new("重新讀取")).clicked() {
                self.post(Cmd::ReadParams);
            }
            if ui.add_enabled(have, egui::Button::new("備份現在的參數")).clicked() {
                self.backup_params();
            }
            ui.separator();
            let l = ui.label("比對檔案");
            let cur = self.restore_file.clone();
            let name = cur.as_deref().map_or("（沒有備份檔）".into(), file_name);
            ComboBox::from_id_salt("bk").width(270.0).selected_text(&name).show_ui(ui, |ui| {
                for f in self.files.clone() {
                    if ui.selectable_label(cur.as_ref() == Some(&f), file_name(&f)).clicked() {
                        self.restore_file = Some(f);
                        self.refresh_files();
                    }
                }
            }).response.labelled_by(l.id);
            // (編號, 現在, 檔案)；鎖定的參數不還原
            let list: Vec<_> = diff(&self.st.params, &self.backup).into_iter().filter(|(n, _, b)| check_write(*n, *b).is_ok()).collect();
            let b = egui::Button::new(format!("還原成檔案的值（{} 個不同）", list.len()));
            if ui.add_enabled(idle && have && !list.is_empty(), b).clicked() {
                self.dialog = Some(Dialog::Restore(name, list));
            }
        });
        ui.horizontal(|ui| {
            let l = ui.label("搜尋");
            ui.add(egui::TextEdit::singleline(&mut self.pa_filter).desired_width(180.0).hint_text("編號或名稱")).labelled_by(l.id);
            ui.checkbox(&mut self.pa_diff_only, "只看和檔案或原廠不同的");
            if have {
                dim(ui, format!("{} 讀取", self.st.params_time));
            }
        });
        self.pa_editor(ui, idle);
        ui.separator();
        if !have {
            return dim(ui, "連線後會自動讀取驅動器的全部參數。");
        }
        let f = self.pa_filter.trim().to_lowercase();
        ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| {
            Grid::new("pa").num_columns(7).striped(true).spacing(vec2(18.0, 5.0)).show(ui, |ui| {
                for h in ["參數", "現在", "檔案", "原廠", "範圍", "", "說明"] {
                    ui.label(RichText::new(h).strong());
                }
                ui.end_row();
                for (&n, &v) in &self.st.params {
                    let q = info(n);
                    let (bk, fac) = (self.backup.get(&n).copied(), q.and_then(|q| q.factory));
                    let ne = |x: Option<i32>| !is_runtime(n) && x.is_some_and(|x| x != v);
                    let lab = label(n);
                    let hide = (self.pa_diff_only && !ne(bk) && !ne(fac)) || !lab.to_lowercase().contains(&f) || (q.is_none() && f.is_empty());
                    if hide {
                        continue;
                    }
                    ui.label(&lab);
                    let t = RichText::new(v.to_string()).strong();
                    ui.label(if ne(bk) { t.color(ORANGE) } else { t });
                    ui.label(bk.map_or(String::new(), |b| b.to_string()));
                    ui.label(fac.map_or(String::new(), |b| b.to_string()));
                    ui.label(q.filter(|q| q.min != q.max).map_or(String::new(), |q| format!("{}～{}", q.min, q.max)));
                    match q.map(|q| q.edit) {
                        Some(Edit::Lock(w)) => {
                            ui.label(RichText::new("鎖定").color(GRAY)).on_hover_text(w);
                        }
                        Some(e) => {
                            let b = ui.add_enabled(idle, egui::Button::new(format!("改 PA{n}")).small());
                            let b = if let Edit::Warn(w) = e { b.on_hover_text(w) } else { b };
                            if b.clicked() {
                                self.pa_edit = Some((n, v));
                            }
                        }
                        None => {
                            ui.label("");
                        }
                    }
                    ui.label(RichText::new(q.map_or("手冊沒有列", |q| q.note)).color(GRAY).size(13.0));
                    ui.end_row();
                }
            });
        });
    }

    fn pa_editor(&mut self, ui: &mut Ui, idle: bool) {
        let Some((n, mut v)) = self.pa_edit else { return };
        let Some(q) = info(n) else { return };
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.horizontal(|ui| {
                let l = ui.label(RichText::new(format!("修改 {}", label(n))).strong());
                let d = egui::DragValue::new(&mut v).range(q.min..=q.max).speed(0.0).update_while_editing(false).min_size(vec2(90.0, 26.0));
                ui.add(d).labelled_by(l.id);
                self.pa_edit = Some((n, v));
                dim(ui, format!("範圍 {}～{}", q.min, q.max));
                let changed = self.st.params.get(&n).is_some_and(|c| *c != v);
                if ui.add_enabled(idle && changed, egui::Button::new("寫入…")).clicked() {
                    match check_write(n, v) {
                        Ok(()) => self.dialog = Some(Dialog::WriteParam(n, v)),
                        Err(e) => self.msg("不能寫入", e),
                    }
                }
                if ui.button("取消").clicked() {
                    self.pa_edit = None;
                }
            });
        });
    }

    pub(super) fn tab_monitor(&mut self, ui: &mut Ui) {
        ui.columns(2, |c| {
            c[0].label(RichText::new("監看暫存器（0x1000 起）").strong());
            if self.st.busy {
                dim(&mut c[0], "移動中暫停更新，把通訊留給定位用。");
            }
            ScrollArea::vertical().id_salt("mon").auto_shrink([false, false]).show(&mut c[0], |ui| {
                if self.st.monitor.is_empty() {
                    dim(ui, "連線後每 0.4 秒更新一次。");
                }
                Grid::new("mon").num_columns(4).striped(true).spacing(vec2(20.0, 5.0)).show(ui, |ui| {
                    for (i, v) in self.st.monitor.iter().enumerate() {
                        ui.monospace(format!("0x{:04X}", MON_BASE as usize + i));
                        ui.label(monitor_label(i as u16));
                        ui.label(RichText::new(v.to_string()).strong());
                        ui.monospace(RichText::new(format!("0x{:04X}", *v as u16)).color(GRAY));
                        ui.end_row();
                    }
                });
            });
            c[1].label(RichText::new("警報代碼（看驅動器面板顯示的號碼）").strong());
            ScrollArea::both().id_salt("alm").auto_shrink([false, false]).show(&mut c[1], |ui| {
                Grid::new("alm").num_columns(3).striped(true).spacing(vec2(16.0, 5.0)).show(ui, |ui| {
                    for (n, name, why) in ALARMS {
                        ui.label(RichText::new(n.to_string()).strong());
                        ui.label(*name);
                        ui.label(RichText::new(*why).color(GRAY).size(13.0));
                        ui.end_row();
                    }
                });
            });
        });
    }

    pub(super) fn tab_record(&mut self, ui: &mut Ui) {
        let p = self.j.record_path();
        let time = std::fs::metadata(&p).and_then(|m| m.modified()).ok();
        if time != self.rec_time {
            self.rec_time = time;
            self.rec = std::fs::read_to_string(&p).map(|t| crate::util::parse_csv(&t)).unwrap_or_default();
            if !self.rec.is_empty() {
                self.rec.remove(0);
            }
        }
        ui.horizontal(|ui| {
            if ui.add_enabled(p.exists(), egui::Button::new("開啟紀錄檔（Excel）")).clicked() {
                open_path(&p);
            }
            for (n, d) in [("測試報告資料夾", reports_dir(&self.dir())), ("操作紀錄資料夾", self.j.logs_dir())] {
                if ui.add_enabled(d.exists(), egui::Button::new(n)).clicked() {
                    open_path(&d);
                }
            }
            dim(ui, format!("改過的驅動器參數和程式設定會自動記在這裡，共 {} 筆，最新的在最上面", self.rec.len()));
        });
        ui.separator();
        ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| {
            Grid::new("rec").num_columns(6).striped(true).spacing(vec2(18.0, 5.0)).show(ui, |ui| {
                for h in ["時間", "類別", "項目", "舊值", "新值", "說明"] {
                    ui.label(RichText::new(h).strong());
                }
                ui.end_row();
                for r in self.rec.iter().rev().take(300) {
                    for (i, c) in r.iter().take(6).enumerate() {
                        let t = RichText::new(c.as_str());
                        ui.label(if i == 4 { t.strong() } else { t });
                    }
                    ui.end_row();
                }
            });
        });
    }
}
