//! 對話框。用一般視窗而不是全螢幕遮罩：開著的時候停止鍵還是按得到。
use super::*;

pub enum Dialog {
    Msg(String, String),
    ServoOff,
    SpeedMode,
    KeepAb { pos: i64, then: Option<Box<Dialog>> },
    AutoTune,
    Baseline,
    /// 移動次數很多的測試
    LongTest(usize),
    /// 上次 Auto-tune 沒有正常結束：現在的值
    RestoreGains((i32, i32)),
    WriteParam(u16, i32),
    Restore(String, Vec<(u16, i32, i32)>),
    CloseFail,
}

impl App {
    /// (標題, 內容, 「確定」的字, 「取消」的字)
    fn dialog_text(&self, d: &Dialog) -> (String, String, &'static str, Option<&'static str>) {
        match d {
            Dialog::Msg(t, m) => (t.clone(), m.clone(), "知道了", None),
            Dialog::ServoOff => (
                "伺服 OFF".into(),
                "伺服 OFF 後馬達沒有扭力，可以用手推動。\n如果是垂直軸或有外力，負載可能會滑落！\n（被推動過之後，A/B 點可能不準）\n\n確定要 OFF？".into(),
                "伺服 OFF",
                Some("取消"),
            ),
            Dialog::SpeedMode => (
                "設為 485 速度模式".into(),
                "會寫入 PA24=0、PA22=1、PA4=1。\n寫完要把驅動器斷電重開才會生效。".into(),
                "寫入",
                Some("取消"),
            ),
            Dialog::KeepAb { .. } => (
                "沿用上次的 A/B 點？".into(),
                "目前位置和上次關閉程式時相同。\n\n只有在「驅動器沒有斷電過」而且「致動器沒有被手動推動過」時，上次的 A/B 點才是對的。".into(),
                "沿用上次的 A/B 點",
                Some("清除，重新設定"),
            ),
            Dialog::AutoTune => {
                let range = match self.tune_job() {
                    Ok(j) => format!("{:+.1}～{:+.1} mm", j.geo.mm(j.p1), j.geo.mm(j.p2)),
                    Err(e) => e,
                };
                let (kp, ti) = self.gains(&self.st).unwrap_or((0, 0));
                (
                    "開始 Auto-tune 剛性？".into(),
                    format!(
                        "致動器會在 {range} 之間自動來回，約 1～2 分鐘。\n\
                         一邊動一邊把剛性調硬（PA5↑、PA6↓），目前是 PA5/PA6 = {kp}/{ti}。\n\n\
                         • 請確認這段範圍內沒有人、沒有東西會被撞到，急停按鈕在手邊\n\
                         • 負載請裝成實際使用的狀態，調出來的值才適用\n\
                         • 過程中可能短暫出現振動或噪音，程式偵測到會立刻退回\n\
                         • 判斷振動用的感測器：{}。偵測不一定百分之百，聽到不正常的尖叫聲或大聲振動時，請馬上按停止（Esc）\n\n\
                         按停止或發生錯誤時會自動還原成原本的值。",
                        self.ear_names()
                    ),
                    "開始 Auto-tune",
                    Some("取消"),
                )
            }
            Dialog::Baseline => {
                let secs = match (self.set.geo(), self.set.a_raw, self.set.b_raw) {
                    (Ok(g), Some(a), Some(b)) => {
                        let (d, v) = (g.mm(a) - g.mm(b), self.set.speed_mm_s.max(0.1));
                        [(0.15, 2.0), (0.4, 2.0), (0.7, 4.0), (1.0, 6.0)].iter().map(|(f, n)| n * (d / (v * f) + 1.2)).sum::<f64>() + 6.0
                    }
                    _ => 0.0,
                };
                (
                    "錄正常狀態的基準？".into(),
                    format!(
                        "致動器會用設定速度的 15%、40%、70%、100% 在 A、B 之間來回，約 {secs:.0} 秒，記住正常時的聲音和跳動。\n\n\
                         • 使用的感測器：{}\n\
                         • 請在機器運轉正常、沒有異音的時候錄\n\
                         • 錄的時候周圍保持平常的安靜，不要說話\n\
                         • 麥克風和加速度計之後不要再移動位置，移動了就要重錄\n\
                         • 請確認 A～B 之間沒有人、沒有東西會被撞到",
                        self.ear_names()
                    ),
                    "開始錄",
                    Some("取消"),
                )
            }
            Dialog::LongTest(n) => (
                "這個測試很長，確定要開始？".into(),
                format!(
                    "共 {n} 次移動，大約會寫 {} 次速度命令（PA24），這台到目前累計 {} 次。\n\n\
                     用通訊寫進這台驅動器的參數斷電後還會保留，所以速度命令可能每次都寫進 EEPROM。\
                     EEPROM 有寫入壽命：一般元件約 10 萬～100 萬次，這台的確切數字手冊沒有寫。\n\n\
                     建議先用幾百次的測試看趨勢；真的要跑上萬次，請先問原廠 PA24 會不會寫進 EEPROM。",
                    crate::util::commas((n * WRITES_PER_MOVE) as i64),
                    crate::util::commas(self.set.speed_writes as i64)
                ),
                "還是要開始",
                Some("取消"),
            ),
            Dialog::RestoreGains((kp, ti)) => {
                let b = self.set.gains_before.unwrap_or((*kp, *ti));
                (
                    "上次 Auto-tune 沒有正常結束".into(),
                    format!("上次調到一半時通訊中斷或程式被關掉，驅動器現在是 PA5/PA6 = {kp}/{ti}，調整前是 {}/{}。\n\n建議還原成調整前的值。", b.0, b.1),
                    "還原",
                    Some("保留現在的值"),
                )
            }
            Dialog::WriteParam(n, v) => {
                let old = self.st.params.get(n).map_or("?".into(), |v| v.to_string());
                let warn = match info(*n).map(|q| q.edit) {
                    Some(Edit::Warn(w)) => format!("\n\n注意：{w}"),
                    _ => String::new(),
                };
                ("寫入驅動器參數？".into(), format!("{}\n\n{old} → {v}\n\n會存進驅動器（斷電也保留），並記入參數變更紀錄。{warn}", label(*n)), "寫入", Some("取消"))
            }
            Dialog::Restore(name, list) => {
                let mut t = format!("把下面 {} 個參數改回「{name}」的值：\n\n", list.len());
                for (n, o, v) in list.iter().take(14) {
                    t += &format!("{}：{o} → {v}\n", label(*n));
                }
                if list.len() > 14 {
                    t += &format!("…還有 {} 個\n", list.len() - 14);
                }
                t += "\n（密碼、速度命令、伺服使能等由程式控制的參數不會動。有些參數要斷電重開才生效）";
                ("還原驅動器參數？".into(), t, "全部還原", Some("取消"))
            }
            Dialog::CloseFail => (
                "沒能確認馬達已經停止！".into(),
                "停止命令沒有得到驅動器的回應。\n\n請先看馬達是不是真的停了；還在轉的話，立刻按急停或斷電。".into(),
                "已確認停止，關閉程式",
                None,
            ),
        }
    }

    pub(super) fn show_dialog(&mut self, ctx: &egui::Context) {
        let Some(d) = self.dialog.take() else { return };
        let (title, text, yes, no) = self.dialog_text(&d);
        let danger = matches!(d, Dialog::ServoOff | Dialog::CloseFail);
        let mut ans = None;
        egui::Window::new(RichText::new(title).size(18.0).strong())
            .id(egui::Id::unique("dialog"))
            .collapsible(false)
            .resizable(false)
            .order(egui::Order::Foreground)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 20.0])
            .fixed_size([520.0, 0.0])
            .show(ctx, |ui| {
                ui.add_space(4.0);
                ui.label(text);
                ui.add_space(10.0);
                ui.horizontal(|ui| {
                    if widgets::big(ui, true, yes, if danger { RED } else { BLUE }, egui::vec2(170.0, 36.0)) {
                        ans = Some(true);
                    }
                    if let Some(n) = no {
                        if widgets::sized(ui, true, egui::Button::new(RichText::new(n).size(16.0)), egui::vec2(130.0, 36.0)).clicked() {
                            ans = Some(false);
                        }
                    }
                });
            });
        // Esc：能取消的就取消（A/B 點、還原增益一定要選）
        let must = matches!(d, Dialog::KeepAb { .. } | Dialog::RestoreGains(_) | Dialog::CloseFail);
        if ans.is_none() && !must && ctx.input(|i| i.key_pressed(Key::Escape)) {
            ans = Some(false);
        }
        match ans {
            None => self.dialog = Some(d),
            Some(y) => self.answer(ctx, d, y),
        }
    }

    fn answer(&mut self, ctx: &egui::Context, d: Dialog, yes: bool) {
        match d {
            Dialog::KeepAb { pos, then } => {
                if yes {
                    self.j.info("沿用上次的 A/B 點");
                } else {
                    let s = &mut self.set;
                    (s.a_raw, s.b_raw, s.zero_raw) = (None, None, Some(pos));
                    self.j.warn("已清除上次的 A/B 點");
                }
                self.dialog = then.map(|d| *d);
            }
            Dialog::RestoreGains(_) => {
                // 選還原時，等讀回確認真的改回去了才取消這個記號
                match self.set.gains_before {
                    Some(b) if yes => self.post(Cmd::SetGains(b, "還原 Auto-tune 前的值".into())),
                    _ => self.set.gains_pending = false,
                }
            }
            Dialog::CloseFail => ctx.send_viewport_cmd(egui::ViewportCommand::Close),
            _ if !yes => {}
            Dialog::ServoOff => self.post(Cmd::Servo(false)),
            Dialog::SpeedMode => self.post(Cmd::SpeedMode),
            Dialog::AutoTune => self.start_tune(),
            Dialog::Baseline => self.start_baseline(),
            Dialog::LongTest(_) => self.start_test(true),
            Dialog::WriteParam(n, v) => {
                self.pa_edit = None;
                self.post(Cmd::WriteParams(vec![(n, v)], "參數頁修改".into()));
            }
            Dialog::Restore(name, list) => {
                self.post(Cmd::WriteParams(list.into_iter().map(|(n, _, v)| (n, v)).collect(), format!("還原 {name}")));
            }
            Dialog::Msg(..) => {}
        }
    }
}
