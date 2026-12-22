//! 共用元件
use super::*;
use eframe::egui::{Button, DragValue, Response, Ui, Vec2};
use std::ops::RangeInclusive;

/// 數字欄：點一下就能輸入，邊打邊生效（移動按鈕上的數字會跟著變）；不能用拖曳改，避免誤觸
pub fn num_field(ui: &mut Ui, name: &str, hint: &str, v: &mut f64, range: RangeInclusive<f64>, unit: &str) -> Response {
    let l = ui.label(name).on_hover_text(hint);
    let r = ui
        .add(DragValue::new(v).range(range).speed(0.0).custom_formatter(|v, _| num(v)).suffix(format!(" {unit}")).min_size(Vec2::new(110.0, 26.0)))
        .on_hover_text(hint)
        .labelled_by(l.id);
    ui.end_row();
    r
}

pub fn int_field(ui: &mut Ui, name: &str, hint: &str, v: &mut u32, range: RangeInclusive<u32>, unit: &str) -> Response {
    let mut f = *v as f64;
    let r = num_field(ui, name, hint, &mut f, *range.start() as f64..=*range.end() as f64, unit);
    *v = f.round() as u32;
    r
}

pub fn big(ui: &mut Ui, on: bool, text: impl Into<String>, color: Color32, size: Vec2) -> bool {
    let t = RichText::new(text).size(18.0).strong();
    let b = if on { Button::new(t.color(Color32::WHITE)).fill(color) } else { Button::new(t) };
    sized(ui, on, b, size).clicked()
}

/// 固定大小、文字置中的按鈕
pub fn sized(ui: &mut Ui, on: bool, b: Button, size: Vec2) -> Response {
    ui.add_enabled_ui(on, |ui| ui.add_sized(size, b)).inner
}

pub fn chip(ui: &mut Ui, text: &str, color: Color32) {
    egui::Frame::new().fill(color).corner_radius(4).inner_margin(egui::Margin::symmetric(8, 2)).show(ui, |ui| {
        ui.label(RichText::new(text).color(Color32::WHITE).size(14.0));
    });
}

pub fn dim(ui: &mut Ui, text: impl Into<String>) {
    ui.label(RichText::new(text).color(GRAY).size(13.0));
}

/// 靠右對齊的數字
pub fn cell(ui: &mut Ui, text: impl Into<RichText>) {
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.label(text.into()));
}
