//! 振動檢測圖表：每個感測器一份 SVG，可以放進 HTML 報告，也可以轉成 PNG。
//! 每張圖只有一個縱軸。藍 = 量到的值，灰 = 正常時，虛線 = 門檻，紅叉 = 判定有振動。
use crate::sensor::{ACC, MIC, NAMES};
use crate::testrun::esc;
use crate::util::{append_csv, csv_row, write_atomic};
use crate::vibe::*;
use std::path::{Path, PathBuf};

pub const SENSORS: [&str; 3] = ["編碼器", NAMES[0], NAMES[1]];
const W: f64 = 960.0;
const H: f64 = 250.0;
const L: f64 = 74.0;
const R: f64 = 18.0;
const T: f64 = 62.0;
const B: f64 = 40.0;
const INK: &str = "#191919";
const INK2: &str = "#666666";
const GRID: &str = "#e7e7e7";
const AXIS: &str = "#c2c2c2";
const NOW: &str = "#257de0";
const NORMAL: &str = "#9c9c9c";
const BAD: &str = "#dc3c3d";
/// 由淺到深（同一個色相）：弱 → 強
const RAMP: [(u8, u8, u8); 8] =
    [(255, 255, 255), (204, 227, 253), (157, 200, 247), (106, 171, 241), (51, 140, 237), (35, 112, 205), (23, 87, 172), (14, 61, 126)];

fn txt(x: f64, y: f64, size: f64, fill: &str, anchor: &str, extra: &str, s: &str) -> String {
    format!("<text x=\"{x:.1}\" y=\"{y:.1}\" font-size=\"{size}\" fill=\"{fill}\" text-anchor=\"{anchor}\" {extra}>{}</text>", esc(s))
}
fn head(title: &str, sub: &str) -> String {
    txt(L - 58.0, 20.0, 16.0, INK, "start", "font-weight=\"bold\"", title) + &txt(L - 58.0, 40.0, 12.5, INK2, "start", "", sub)
}
fn line(x1: f64, y1: f64, x2: f64, y2: f64, c: &str, w: f64, dash: &str) -> String {
    let d = if dash.is_empty() { String::new() } else { format!(" stroke-dasharray=\"{dash}\"") };
    format!("<line x1=\"{x1:.1}\" y1=\"{y1:.1}\" x2=\"{x2:.1}\" y2=\"{y2:.1}\" stroke=\"{c}\" stroke-width=\"{w}\"{d}/>")
}
fn path(p: &[(f64, f64)], c: &str, w: f64, dash: &str) -> String {
    let d: Vec<String> = p.iter().enumerate().map(|(i, q)| format!("{}{:.1} {:.1}", if i == 0 { "M" } else { "L" }, q.0, q.1)).collect();
    let dash = if dash.is_empty() { String::new() } else { format!(" stroke-dasharray=\"{dash}\"") };
    format!("<path d=\"{}\" fill=\"none\" stroke=\"{c}\" stroke-width=\"{w}\" stroke-linejoin=\"round\" stroke-linecap=\"round\"{dash}/>", d.join(""))
}
fn dot(x: f64, y: f64, bad: bool, r: f64, tip: &str) -> String {
    let tip = format!("<title>{}</title>", esc(tip));
    if bad {
        let k = r + 1.0;
        let d = format!("M{:.1} {:.1}l{2:.1} {2:.1}m0 -{2:.1}l-{2:.1} {2:.1}", x - k, y - k, 2.0 * k);
        format!("<g><path d=\"{d}\" stroke=\"#ffffff\" stroke-width=\"5.5\"/><path d=\"{d}\" stroke=\"{BAD}\" stroke-width=\"2.5\"/>{tip}</g>")
    } else {
        format!("<circle cx=\"{x:.1}\" cy=\"{y:.1}\" r=\"{r}\" fill=\"{NOW}\" stroke=\"#ffffff\" stroke-width=\"1.5\">{tip}</circle>")
    }
}
/// 圖例：(顏色, 樣式, 名稱)
fn legend(items: &[(&str, &str, String)]) -> String {
    let mut x = W - R - items.iter().map(|i| wide(&i.2) + 44.0).sum::<f64>() + 16.0;
    let mut s = String::new();
    for (c, kind, name) in items {
        s += &match *kind {
            "x" => dot(x + 9.0, 16.0, true, 3.0, name),
            "o" => dot(x + 9.0, 16.0, false, 4.0, name),
            k => line(x, 16.0, x + 20.0, 16.0, c, if k.is_empty() { 2.0 } else { 1.5 }, k),
        };
        s += &txt(x + 25.0, 20.5, 12.5, INK2, "start", "", name);
        x += wide(name) + 44.0;
    }
    s
}
/// 文字大概多寬
fn wide(s: &str) -> f64 {
    s.chars().map(|c| if c.is_ascii() { 7.0 } else { 12.5 }).sum()
}
fn nice(max: f64) -> f64 {
    let p = 10f64.powf((max / 4.0).max(1e-9).log10().floor());
    p * [1.0, 2.0, 5.0, 10.0].into_iter().find(|m| max / 4.0 <= m * p).unwrap_or(10.0)
}
fn tick(v: f64) -> String {
    if v.abs() >= 1000.0 { crate::util::commas(v.round() as i64) } else { crate::util::num(v) }
}
fn empty(title: &str, why: &str) -> String {
    head(title, "") + &txt(W / 2.0, H / 2.0, 14.0, INK2, "middle", "", why)
}

/// 每次移動一個點
struct Pt {
    v: f64,
    bad: bool,
    normal: Option<f64>,
    limit: Option<f64>,
    tip: String,
}

fn trend(title: &str, sub: &str, unit: &str, p: &[Option<Pt>], limit_name: &str) -> String {
    if p.iter().all(Option::is_none) {
        return empty(title, "這次沒有資料");
    }
    let all = || p.iter().flatten();
    let step = nice(all().flat_map(|q| [q.v, q.limit.unwrap_or(0.0)]).fold(1e-6, f64::max) * 1.08);
    let top = (all().flat_map(|q| [q.v, q.limit.unwrap_or(0.0)]).fold(1e-6, f64::max) * 1.08 / step).ceil() * step;
    let (x, y) = (|i: usize| L + (W - L - R) * (i as f64 + 0.5) / p.len() as f64, |v: f64| H - B - (H - T - B) * v / top);
    let mut s = head(title, &format!("{sub}；單位：{unit}"));
    let mut v = 0.0;
    while v <= top * 1.001 {
        s += &line(L, y(v), W - R, y(v), if v == 0.0 { AXIS } else { GRID }, 1.0, "");
        s += &txt(L - 8.0, y(v) + 4.0, 12.0, INK2, "end", "", &tick(v));
        v += step;
    }
    let one = p.len() == 1;
    // 正常值、門檻：會隨速度變，所以畫成折線
    for (get, c, w, d) in [(&(|q: &Pt| q.normal) as &dyn Fn(&Pt) -> Option<f64>, NORMAL, 2.0, ""), (&|q: &Pt| q.limit, INK2, 1.5, "6 4")] {
        let mut seg: Vec<(f64, f64)> = vec![];
        for (i, q) in p.iter().enumerate() {
            let Some(v) = q.as_ref().and_then(get) else { continue };
            let (a, b) = (if seg.is_empty() { L } else { x(i) }, if i + 1 == p.len() { W - R } else { x(i + 1) });
            match seg.last() {
                Some(l) if (l.1 - y(v)).abs() < 0.05 => seg.last_mut().unwrap().0 = b,
                _ => seg.extend([(a, y(v)), (b, y(v))]),
            }
        }
        if let Some(l) = seg.last_mut() {
            l.0 = W - R;
        }
        s += &path(&seg, c, w, d);
    }
    // 太多點時每格取最大值；有問題的一定畫
    let k = p.len().div_ceil(400);
    let pick: Vec<(usize, &Pt)> = p.chunks(k).enumerate().filter_map(|(c, ch)| {
        ch.iter().enumerate().filter_map(|(i, q)| Some((c * k + i, q.as_ref()?))).max_by(|a, b| (a.1.bad, a.1.v).partial_cmp(&(b.1.bad, b.1.v)).unwrap_or(std::cmp::Ordering::Equal))
    }).collect();
    if !one {
        s += &path(&pick.iter().map(|(i, q)| (x(*i), y(q.v))).collect::<Vec<_>>(), NOW, if k > 1 || p.len() > 150 { 1.0 } else { 2.0 }, "");
    }
    let many = pick.len() > 80;
    for (i, q) in &pick {
        if q.bad || !many {
            s += &dot(x(*i), y(q.v), q.bad, 4.0, &q.tip);
        }
    }
    s += &txt(x(0), H - B + 20.0, 12.0, INK2, "middle", "", "第 1 次");
    if !one {
        let t = format!("第 {} 次檢查", p.len());
        s += &txt(x(p.len() - 1).min(W - R - wide(&t) / 2.0), H - B + 20.0, 12.0, INK2, "middle", "", &t);
    }
    let mut lg = vec![(NOW, "o", "量到的值".to_string())];
    if all().any(|q| q.normal.is_some()) {
        lg.push((NORMAL, "", "正常".into()));
    }
    if all().any(|q| q.limit.is_some()) {
        lg.push((INK2, "6 4", limit_name.into()));
    }
    if all().any(|q| q.bad) {
        lg.push((BAD, "x", "判定有振動".into()));
    }
    s + &legend(&lg)
}

fn fx(hz: f64, lo: f64, hi: f64) -> f64 {
    (hz / lo).ln() / (hi / lo).ln()
}
fn hz_ticks(lo: f64, hi: f64) -> Vec<f64> {
    (0..6).flat_map(|d| [1.0, 2.0, 5.0].map(|m| m * 10f64.powi(d))).filter(|f| *f >= lo && *f <= hi).collect()
}
fn hz_text(f: f64) -> String {
    if f >= 1000.0 { format!("{} kHz", crate::util::num(f / 1000.0)) } else { format!("{f:.0} Hz") }
}
/// 強度的文字：麥克風用 dB（滿刻度 = 0），加速度計用 g
fn amp(ch: usize, v: f64) -> String {
    if ch == MIC { format!("{:.0} dB", 20.0 * v.max(1e-9).log10()) } else { format!("{} g", crate::util::num(v)) }
}

fn spectrum(ch: usize, c: &[f32], label: &str, m: &Meas, e: &Evid, sens: f64) -> String {
    let title = "頻譜：最明顯的一次";
    let (lo, hi) = (c[0] as f64 * 0.95, c[c.len() - 1] as f64 * 1.05);
    let lim: Option<Vec<f32>> = e.normal.as_ref().map(|n| n.iter().map(|x| x * sens as f32).collect());
    let all = || e.now.iter().chain(e.normal.iter().flatten()).chain(lim.iter().flatten()).map(|v| *v as f64).filter(|v| *v > 1e-7);
    let (a, b) = (all().fold(f64::MAX, f64::min).log10().max(-6.0), all().fold(1e-6, f64::max).log10());
    let (a, b) = ((a * 2.0).floor() / 2.0, (b * 2.0 + 0.2).ceil() / 2.0);
    let b = b.max(a + 1.0);
    let x = |f: f64| L + (W - L - R) * fx(f, lo, hi);
    let y = |v: f64| H - B - (H - T - B) * ((v.max(1e-9).log10() - a) / (b - a)).clamp(0.0, 1.0);
    let sub = format!("{label}（轉速約 {:.0} rpm）；持續 0.25 秒以上的強度", e.rpm);
    let mut s = head(title, &sub);
    let mut v = a.ceil();
    while v <= b + 1e-6 {
        let g = 10f64.powf(v);
        s += &line(L, y(g), W - R, y(g), GRID, 1.0, "");
        s += &txt(L - 8.0, y(g) + 4.0, 12.0, INK2, "end", "", &amp(ch, g));
        v += 1.0;
    }
    s += &line(L, H - B, W - R, H - B, AXIS, 1.0, "");
    for f in hz_ticks(lo, hi) {
        s += &line(x(f), H - B, x(f), H - B + 4.0, AXIS, 1.0, "");
        s += &txt(x(f), H - B + 20.0, 12.0, INK2, "middle", "", &hz_text(f));
    }
    let pts = |v: &[f32]| v.iter().zip(c).map(|(v, f)| (x(*f as f64), y(*v as f64))).collect::<Vec<_>>();
    let mut lg = vec![(NOW, "", "量到的值".to_string())];
    if let (Some(n), Some(l)) = (&e.normal, &lim) {
        s += &path(&pts(n), NORMAL, 2.0, "");
        s += &path(&pts(l), INK2, 1.5, "6 4");
        lg.push((NORMAL, "", "正常".into()));
        lg.push((INK2, "6 4", format!("門檻（正常的 {} 倍）", crate::util::num(sens))));
    }
    let p = pts(&e.now);
    s += &path(&p, NOW, 2.0, "");
    // 標出最明顯的頻率
    if let Some(i) = (0..c.len()).min_by(|i, j| (c[*i] - m.hz).abs().total_cmp(&(c[*j] - m.hz).abs())) {
        let bad = m.ratio.is_some_and(|r| r as f64 > sens);
        let (px, py) = p[i];
        let t = hz_text(if m.hz >= 1000.0 { (m.hz as f64 / 10.0).round() * 10.0 } else { m.hz as f64 }) + &m.ratio.map_or(String::new(), |r| format!("，正常的 {r:.1} 倍"));
        s += &dot(px, py, bad, 4.0, &t);
        let end = px > W - 220.0;
        s += &txt(px + if end { -10.0 } else { 10.0 }, (py - 8.0).max(T + 4.0), 12.5, INK, if end { "end" } else { "start" }, "font-weight=\"bold\" stroke=\"#ffffff\" stroke-width=\"4\" paint-order=\"stroke\"", &t);
    }
    // 滑鼠移到任何頻率都看得到數字
    for (i, f) in c.iter().enumerate() {
        let (l, r) = (if i == 0 { L } else { (p[i - 1].0 + p[i].0) / 2.0 }, if i + 1 == c.len() { W - R } else { (p[i].0 + p[i + 1].0) / 2.0 });
        let n = e.normal.as_ref().map_or(String::new(), |n| format!("，正常 {}", amp(ch, n[i] as f64)));
        s += &format!("<rect x=\"{l:.1}\" y=\"{T}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#ffffff\" fill-opacity=\"0\"><title>{}：{}{n}</title></rect>", (r - l).max(0.5), H - T - B, hz_text(*f as f64), amp(ch, e.now[i] as f64));
    }
    s + &legend(&lg)
}

fn base64(b: &[u8]) -> String {
    const A: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    b.chunks(3).flat_map(|c| {
        let n = (c[0] as u32) << 16 | (*c.get(1).unwrap_or(&0) as u32) << 8 | *c.get(2).unwrap_or(&0) as u32;
        (0..4).map(move |i| if i <= c.len() { A[(n >> (18 - 6 * i) & 63) as usize] as char } else { '=' })
    }).collect()
}

/// 橫軸時間、縱軸頻率，顏色越深越強：固定的一條橫線 = 持續的單一頻率
fn gram(ch: usize, g: &Gram) -> Option<String> {
    let title = "頻譜隨時間的變化";
    let (nx, ny) = (g.cols.len() as u32, g.centers.len() as u32);
    if nx < 4 || ny < 2 {
        return Some(empty(title, "資料太短"));
    }
    let mut v: Vec<f32> = g.cols.iter().flatten().copied().collect();
    v.sort_by(f32::total_cmp);
    // 底色 = 平常的背景（中位數），最深 = 最強；至少差 20 dB，才不會把雜訊放大成花紋
    let top = v[v.len() - 1].max(1e-7).log10();
    let low = v[v.len() / 2].max(1e-7).log10().min(top - 1.0);
    let mut px = resvg::tiny_skia::Pixmap::new(nx, ny)?;
    for (i, c) in g.cols.iter().enumerate() {
        for (j, a) in c.iter().enumerate() {
            let k = ((a.max(1e-7).log10() - low) / (top - low)).clamp(0.0, 1.0) * (RAMP.len() - 1) as f32;
            let (p, f) = ((k as usize).min(RAMP.len() - 2), k.fract() + if k as usize == RAMP.len() - 1 { 1.0 } else { 0.0 });
            let mix = |a: u8, b: u8| (a as f32 + (b as f32 - a as f32) * f) as u8;
            let (a, b) = (RAMP[p], RAMP[p + 1]);
            let at = ((ny as usize - 1 - j) * nx as usize) + i;
            px.pixels_mut()[at] = resvg::tiny_skia::PremultipliedColorU8::from_rgba(mix(a.0, b.0), mix(a.1, b.1), mix(a.2, b.2), 255)?;
        }
    }
    let (w, h) = (W - L - R, H - T - B);
    let mut s = head(title, "橫的深色線 = 持續的固定頻率（例如尖叫聲）；直的深色線 = 短暫的聲音（起步、碰撞）");
    s += &format!(
        "<image x=\"{L}\" y=\"{T}\" width=\"{w}\" height=\"{h}\" preserveAspectRatio=\"none\" image-rendering=\"optimizeSpeed\" href=\"data:image/png;base64,{}\"/>",
        base64(&px.encode_png().ok()?)
    );
    // 每個頻帶一樣高：刻度用最接近的頻帶
    for f in hz_ticks(g.centers[0] as f64, g.centers[ny as usize - 1] as f64) {
        let j = (0..ny as usize).min_by(|a, b| (g.centers[*a] as f64 / f).ln().abs().total_cmp(&(g.centers[*b] as f64 / f).ln().abs()))?;
        let y = T + h * (1.0 - (j as f64 + 0.5) / ny as f64);
        if !(f.log10().fract().abs() > 1e-6 && f as i64 % 10i64.pow(f.log10() as u32) == 0 && f.log10().fract() < 0.4) || f >= 1000.0 {
            s += &txt(L - 8.0, y + 4.0, 12.0, INK2, "end", "", &hz_text(f));
        }
    }
    s += &format!("<rect x=\"{L}\" y=\"{T}\" width=\"{w}\" height=\"{h}\" fill=\"none\" stroke=\"{AXIS}\"/>");
    s += &txt(L, H - B + 20.0, 12.0, INK2, "start", "", "0 秒");
    s += &txt(W - R, H - B + 20.0, 12.0, INK2, "end", "", &format!("{:.0} 秒", g.secs()));
    // 色階
    let (x0, bw) = (W - R - 250.0, 16.0);
    for (i, c) in RAMP.iter().enumerate() {
        s += &format!("<rect x=\"{:.1}\" y=\"10\" width=\"{bw}\" height=\"12\" fill=\"#{:02x}{:02x}{:02x}\"/>", x0 + 60.0 + bw * i as f64, c.0, c.1, c.2);
    }
    s += &txt(x0 + 54.0, 20.5, 12.0, INK2, "end", "", &amp(ch, 10f64.powf(low as f64)));
    s += &txt(x0 + 66.0 + bw * RAMP.len() as f64, 20.5, 12.0, INK2, "start", "", &amp(ch, (10f64.powf(top as f64) * 1000.0).round() / 1000.0));
    Some(s)
}

fn wave(label: &str, rpm: f64, p: &[(f64, f64)]) -> String {
    let title = "等速時的位置跳動波形";
    let (Some(a), Some(z)) = (p.first(), p.last()) else { return empty(title, "這次沒有夠長的等速段") };
    let m = p.iter().map(|q| q.1.abs()).fold(5.0, f64::max) * 1.1;
    let step = nice(m * 2.0);
    let m = (m / step).ceil() * step;
    let x = |t: f64| L + (W - L - R) * (t - a.0) / (z.0 - a.0).max(1e-3);
    let y = |v: f64| T + (H - T - B) / 2.0 * (1.0 - v / m);
    let mut s = head(title, &format!("跳動最大的一次：{label}（{rpm:.0} rpm）；0 = 完全等速；單位：counts"));
    let mut v = -m;
    while v <= m * 1.001 {
        s += &line(L, y(v), W - R, y(v), if v.abs() < 1e-9 { AXIS } else { GRID }, 1.0, "");
        s += &txt(L - 8.0, y(v) + 4.0, 12.0, INK2, "end", "", &tick(v));
        v += step;
    }
    let q: Vec<_> = p.iter().map(|q| (x(q.0), y(q.1))).collect();
    s += &path(&q, NOW, 2.0, "");
    if p.len() <= 80 {
        for (c, v) in q.iter().zip(p) {
            s += &dot(c.0, c.1, false, 3.5, &format!("{:.3} 秒：{:+.0} counts", v.0 - a.0, v.1));
        }
    }
    s += &txt(L, H - B + 20.0, 12.0, INK2, "start", "", "0 秒");
    s + &txt(W - R, H - B + 20.0, 12.0, INK2, "end", "", &format!("{:.2} 秒", z.0 - a.0))
}

/// 感測器 0 = 編碼器、1 = 麥克風、2 = 加速度計 的圖。None = 這次沒有這個感測器的資料
pub fn svg(c: &Check, sensor: usize) -> Option<String> {
    let k = crate::util::num(c.sens);
    let mut v: Vec<String> = vec![];
    if sensor == 0 {
        if c.moves.is_empty() {
            return None;
        }
        let p: Vec<_> = c.moves.iter().map(|m| m.vib.still.map(|s| Pt {
            v: s, bad: s > m.still_lim, normal: None, limit: Some(m.still_lim), tip: format!("{}：{s:.0} counts", m.label),
        })).collect();
        v.push(trend("停止後的位置跳動", "每次停下來之後，位置還跳動多少（峰對峰）", "counts", &p, "門檻"));
        let p: Vec<_> = c.moves.iter().map(|m| m.vib.cruise.map(|(rpm, j)| Pt {
            v: j, bad: m.cruise_lim.is_some_and(|l| j > l.1), normal: m.cruise_lim.map(|l| l.0), limit: m.cruise_lim.map(|l| l.1),
            tip: format!("{}：{j:.0} counts（{rpm:.0} rpm）", m.label),
        })).collect();
        v.push(trend("等速時的位置跳動", "跑到等速之後，位置偏離等速直線多少（RMS）；轉越快，通訊時間誤差造成的跳動本來就越大", "counts", &p, "門檻"));
        v.push(c.wave.as_ref().map_or_else(|| empty("等速時的位置跳動波形", "這次沒有夠長的等速段"), |w| wave(&w.0, w.1, &w.2)));
    } else {
        let ch = sensor - 1;
        let g = c.gram[ch].as_ref()?;
        let ratio = c.moves.iter().any(|m| m.vib.ch[ch].is_some_and(|x| x.ratio.is_some()));
        let p: Vec<_> = c.moves.iter().map(|m| m.vib.ch[ch].and_then(|x| {
            let t = format!("{}：{}{}", m.label, amp(ch, x.level as f64), x.ratio.map_or(String::new(), |r| format!("，{} 是正常的 {r:.1} 倍", hz_text(x.hz as f64))));
            if ratio {
                x.ratio.map(|r| Pt { v: r as f64, bad: r as f64 > c.sens, normal: None, limit: Some(c.sens), tip: t })
            } else {
                Some(Pt { v: x.level as f64 * 1000.0, bad: false, normal: None, limit: None, tip: t })
            }
        })).collect();
        if !p.is_empty() {
            v.push(if ratio {
                trend("每次檢查的振動倍數", "最明顯的頻率是正常時的幾倍（持續 0.25 秒以上才算）", "倍", &p, &format!("門檻 {k} 倍"))
            } else {
                trend("每次檢查的平均強度", "還沒有錄基準，所以只有強度，沒有判斷", if ch == ACC { "mg" } else { "滿刻度的千分之一" }, &p, "")
            });
        }
        if let Some((l, m, e)) = &c.ev[ch] {
            v.push(spectrum(ch, &g.centers, l, m, e, c.sens));
        }
        v.extend(gram(ch, g));
    }
    let bar = 44.0;
    let h = bar + v.len() as f64 * (H + 14.0);
    let name = if sensor == 0 { "馬達編碼器".to_string() } else { format!("{}　{}", SENSORS[sensor], c.names[sensor - 1].clone().unwrap_or_default()) };
    let mut s = format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {W} {h}\" width=\"{W}\" height=\"{h}\" role=\"img\" aria-label=\"{}\" font-family=\"Microsoft JhengHei, sans-serif\"><rect width=\"{W}\" height=\"{h}\" fill=\"#ffffff\"/>",
        esc(&name)
    );
    s += &txt(16.0, 27.0, 18.0, INK, "start", "font-weight=\"bold\"", &name);
    s += &txt(W - R, 27.0, 12.5, INK2, "end", "", &format!("{}　{}", c.title, c.started));
    for (i, x) in v.iter().enumerate() {
        s += &format!("<g transform=\"translate(0 {:.1})\">{x}</g>", bar + i as f64 * (H + 14.0));
    }
    Some(s + "</svg>")
}

/// 放進 HTML 報告的振動段落
pub fn section(c: &Check) -> String {
    let mut h = format!("<h2>振動檢測</h2><p>{}。判斷門檻：正常的 {} 倍。</p>", esc(&c.verdict()), crate::util::num(c.sens));
    let bad: Vec<_> = c.moves.iter().filter(|m| !m.vib.flags.is_empty()).collect();
    if !bad.is_empty() {
        h += "<table class=\"kv\"><tr><th>動作<th>偵測到的振動</tr>";
        for m in bad.iter().take(30) {
            h += &format!("<tr><td>{}<td>{}</tr>", esc(&m.label), esc(&m.vib.flags.join("；")));
        }
        h += "</table>";
        if bad.len() > 30 {
            h += &format!("<p class=\"n\">還有 {} 次，見 CSV。</p>", bad.len() - 30);
        }
    }
    for i in 0..3 {
        h += &match svg(c, i) {
            Some(s) => format!("<div class=\"chart\">{s}</div>"),
            None => format!("<p class=\"n\">{}：這次沒有資料{}。</p>", SENSORS[i], if i == 0 { "" } else { "（沒有開或沒接上）" }),
        };
    }
    h + "<p class=\"n\">編碼器裝在馬達上，看不到滑台端的晃動；麥克風會收到旁邊的聲音；加速度計量的是它貼的位置。\
         麥克風的 dB 以滿刻度為 0，不是分貝計的音量。</p>"
}

pub fn page(c: &Check) -> String {
    let mut h = format!(
        "<!DOCTYPE html><html lang=\"zh-Hant\"><head><meta charset=\"utf-8\"><title>{0}</title><style>{1}</style></head><body><h1>振動檢測：{0}</h1><table class=\"kv\"><tr><th>開始時間</th><td>{2}</td></tr>",
        esc(&c.title), crate::testrun::CSS, esc(&c.started)
    );
    for (k, v) in &c.kv {
        h += &format!("<tr><th>{}</th><td>{}</td></tr>", esc(k), esc(v));
    }
    h + "</table>" + &section(c) + "</body></html>"
}

/// PNG 用的字型：微軟正黑體（一般、粗體），缺字時用 Segoe UI
struct Fonts;
const FONT_FILES: [&[&str]; 3] = [&["msjh.ttc", "mingliu.ttc", "msyh.ttc"], &["msjhbd.ttc", "msjh.ttc"], &["segoeui.ttf", "arial.ttf"]];
impl resvg::usvg::FontResolver for Fonts {
    fn select_font(&self, f: &resvg::usvg::Font) -> Option<resvg::usvg::FontKey> {
        Some(resvg::usvg::FontKey((f.weight() >= 600) as u64))
    }
    fn select_fallback(&self, _: char, _: &resvg::usvg::Font, used: &[resvg::usvg::FontKey]) -> Option<resvg::usvg::FontKey> {
        [2, 0].map(resvg::usvg::FontKey).into_iter().find(|k| !used.contains(k))
    }
    fn load(&self, k: resvg::usvg::FontKey) -> Option<resvg::usvg::FontData> {
        let win = std::env::var_os("WINDIR").map_or(PathBuf::from("C:/Windows"), PathBuf::from).join("Fonts");
        let d = FONT_FILES.get(k.0 as usize)?.iter().find_map(|f| std::fs::read(win.join(f)).ok())?;
        Some(resvg::usvg::FontData::new(d, 0))
    }
}

pub fn png(svg: &str) -> Result<Vec<u8>, String> {
    use resvg::{tiny_skia, usvg};
    let res = usvg::Resolvers { font: &Fonts, ..Default::default() };
    let t = usvg::Tree::from_str(svg, &usvg::Options::default(), &res).map_err(|e| e.to_string())?;
    let k = 1.6;
    let mut p = tiny_skia::Pixmap::new((t.size().width() * k) as u32, (t.size().height() * k) as u32).ok_or("圖太大")?;
    resvg::render(&t, tiny_skia::Transform::from_scale(k, k), &mut p.as_mut());
    p.encode_png().map_err(|e| e.to_string())
}

/// 把圖存成 PNG，放在 <報告名稱>_圖表 資料夾；回傳存了哪幾個感測器
pub fn save_pngs(c: &Check, html: &Path) -> Result<Vec<&'static str>, String> {
    let stem = html.file_stem().unwrap_or_default().to_string_lossy().into_owned();
    let dir = html.with_file_name(format!("{stem}_圖表"));
    let mut done = vec![];
    for (i, n) in SENSORS.iter().enumerate() {
        if let Some(s) = svg(c, i) {
            write_atomic(&dir.join(format!("{n}.png")), &png(&s)?).map_err(|e| e.to_string())?;
            done.push(*n);
        }
    }
    Ok(done)
}

/// 頻譜的數字（Excel 可以自己畫）
pub fn save_csv(c: &Check, html: &Path) -> std::io::Result<()> {
    let stem = html.file_stem().unwrap_or_default().to_string_lossy().into_owned();
    let p = html.with_file_name(format!("{stem}_圖表")).join("頻譜數據.csv");
    let _ = std::fs::remove_file(&p);
    let mut b = String::new();
    for ch in [MIC, ACC] {
        if let (Some((l, _, e)), Some(g)) = (&c.ev[ch], &c.gram[ch]) {
            for (i, f) in g.centers.iter().enumerate() {
                let n = e.normal.as_ref().map(|n| n[i]);
                b += &csv_row(&[
                    NAMES[ch].to_string(), l.clone(), format!("{f:.1}"), format!("{:.6}", e.now[i]),
                    n.map_or(String::new(), |n| format!("{n:.6}")), n.map_or(String::new(), |n| format!("{:.6}", n as f64 * c.sens)),
                ]);
            }
        }
    }
    if b.is_empty() { Ok(()) } else { append_csv(&p, "感測器,動作,頻率 Hz,量到的強度,正常,門檻", &b) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vibe::{evidence, Analyzer, Limits, Spectra, Vib};

    /// 真實麥克風的頻率範圍（48 kHz），加上沒有基準的加速度計
    #[test]
    fn real_range_and_no_baseline() {
        let mut c = Check { title: "測試".into(), started: "2026-01-01 00:00:00".into(), sens: 2.5, ..Default::default() };
        let mut seed = 7u32;
        let mut noise = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            seed as f32 / u32::MAX as f32 - 0.5
        };
        let lim: Limits = (40.0, None);
        for (ch, fs, hi, hz) in [(MIC, 48000.0, 12000.0, 3150.0), (ACC, 1600.0, 780.0, 240.0)] {
            let mut a = Analyzer::new(fs, 60.0, hi);
            let (centers, hop, need) = (a.centers.clone(), a.hop_s(), a.need());
            let mut run = |tone: f32, secs: f64| {
                let v: Vec<[f32; 3]> = (0..(fs * secs) as usize).map(|i| [0.01 * noise() + tone * ((i as f64 * hz * std::f64::consts::TAU / fs).sin() as f32), 0.0, 0.0]).collect();
                a.push(&v, 600.0)
            };
            let quiet = run(0.0, 6.0);
            let base = (ch == MIC).then(|| Spectra::new("x", fs, 1e-5, &quiet));
            let mut g = Gram::new(hop, &centers);
            c.names[ch] = Some("測試用".into());
            for i in 0..6 {
                let f = run(if i == 3 { 0.02 } else { 0.0 }, 1.5);
                f.iter().for_each(|f| g.add(f));
                let mut ev = [None, None];
                ev[ch] = evidence(&f, base.as_ref(), need);
                let v = Vib { ch: ev.clone().map(|e| e.map(|e| e.0)), ..Default::default() };
                c.add(&format!("第 {} 趟", i + 1), v, ev, None, lim);
            }
            c.gram[ch] = Some(g);
        }
        let s = svg(&c, 1 + MIC).unwrap();
        assert!(s.contains("3.1") && s.contains("判定有振動") && s.contains("kHz"));
        let t = svg(&c, 1 + ACC).unwrap();
        assert!(t.contains("還沒有錄基準") && !t.contains("判定有振動"));
        for (n, s) in [("真實範圍_麥克風", s), ("無基準_加速度計", t)] {
            let p = png(&s).unwrap();
            assert!(p.len() > 20_000);
            if let Some(o) = std::env::var_os("PS100_SHOTS") {
                std::fs::write(Path::new(&o).join(format!("圖_{n}.png")), p).unwrap();
            }
        }
    }
}
