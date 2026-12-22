//! 自動測試：項目產生、統計、CSV 與 HTML 報告。
use crate::geo::Geo;
use crate::motion::MoveResult;
use crate::util::{append_csv, csv_row, num, stamp, write_atomic, Lock};
use crate::vibe::{Check, Vib};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Kind {
    Cycle,
    Repeat,
    Sweep,
    Step,
}

impl Kind {
    pub const ALL: [Kind; 4] = [Kind::Cycle, Kind::Repeat, Kind::Sweep, Kind::Step];
    pub fn name(self) -> &'static str {
        match self {
            Kind::Cycle => "來回耐久",
            Kind::Repeat => "重複精度",
            Kind::Sweep => "速度掃描",
            Kind::Step => "步進精度",
        }
    }
    pub fn help(self) -> &'static str {
        match self {
            Kind::Cycle => "在 A、B 點之間來回指定次數，看長時間運轉的定位誤差和時間有沒有變化。",
            Kind::Repeat => "A～B 之間平均分成幾個點，從 ＋、− 兩個方向各停好幾次，算每一點的平均誤差、±3σ 和雙向差。",
            Kind::Sweep => "用不同速度在 A、B 之間各來回幾趟，比較每個速度的時間、實際最高速和定位誤差。",
            Kind::Step => "從 B 點開始，每次走固定的 mm 一路走到 A 端再走回來，看每一步準不準。",
        }
    }
}

/// 一次自動測試的完整條件（開始後不再變）
#[derive(Clone, Debug)]
pub struct Job {
    pub kind: Kind,
    pub geo: Geo,
    pub a: i64,
    pub b: i64,
    pub rpm: i32,
    pub dwell_s: f64,
    pub pass_mm: f64,
    /// 來回次數／每點次數／每個速度趟數
    pub runs: u32,
    /// 重複精度：各點位置（raw，B → A）；步進：各步位置
    pub points: Vec<i64>,
    /// 速度掃描的轉速
    pub rpms: Vec<i32>,
    pub note: String,
    /// 報告上要列的條件
    pub conditions: Vec<(String, String)>,
}

pub struct Item {
    pub target: i64,
    pub rpm: i32,
    pub label: String,
    /// 統計分組；None = 就位用，不列入統計
    pub group: Option<String>,
}

impl Job {
    /// 平均分布的點（含兩端）
    pub fn even_points(a: i64, b: i64, n: u32) -> Vec<i64> {
        let n = n.max(2) as i64;
        (0..n).map(|j| b + (a - b) * j / (n - 1)).collect()
    }
    /// 從 B 開始每步 step_mm，不超過 A
    pub fn step_points(geo: &Geo, a: i64, b: i64, step_mm: f64) -> Vec<i64> {
        let (ma, mb) = (geo.mm(a), geo.mm(b));
        let n = ((ma - mb) / step_mm + 1e-6).floor() as i64;
        (0..=n).map(|j| geo.raw(mb + step_mm * j as f64)).collect()
    }

    pub fn len(&self) -> usize {
        let r = self.runs as usize;
        1 + match self.kind {
            Kind::Cycle => 2 * r,
            Kind::Repeat | Kind::Step => 2 * (self.points.len() - 1) * r,
            Kind::Sweep => 2 * self.rpms.len() * r,
        }
    }
    pub fn is_empty(&self) -> bool {
        false
    }

    pub fn item(&self, i: usize) -> Item {
        let mm = |raw: i64| format!("{:+.3} mm", self.geo.mm(raw));
        if i == 0 {
            return Item { target: self.b, rpm: self.rpm, label: format!("就位到 B 點 {}", mm(self.b)), group: None };
        }
        let j = i - 1;
        let r = self.runs as usize;
        match self.kind {
            Kind::Cycle => {
                let (t, n) = if j % 2 == 0 { (self.a, "到 A 點") } else { (self.b, "到 B 點") };
                Item { target: t, rpm: self.rpm, label: format!("[{}/{r}] {n}", j / 2 + 1), group: Some(n.into()) }
            }
            Kind::Repeat | Kind::Step => {
                let seg = self.points.len() - 1;
                let (run, k) = (j / (2 * seg), j % (2 * seg));
                let (p, dir) = if k < seg { (k + 1, "＋向") } else { (2 * seg - 1 - k, "−向") };
                let t = self.points[p];
                let group = if self.kind == Kind::Repeat {
                    format!("P{} {} {dir}", p + 1, mm(t))
                } else {
                    dir.to_string()
                };
                Item { target: t, rpm: self.rpm, label: format!("[{}/{r}] {} {dir}", run + 1, mm(t)), group: Some(group) }
            }
            Kind::Sweep => {
                let (s, k) = (j / (2 * r), j % (2 * r));
                let v = self.rpms[s];
                let (t, n) = if k % 2 == 0 { (self.a, "到 A 點") } else { (self.b, "到 B 點") };
                let mms = num((self.geo.rpm_to_mms(v as f64).abs() * 10.0).round() / 10.0);
                Item { target: t, rpm: v, label: format!("{mms} mm/s [{}/{r}] {n}", k / 2 + 1), group: Some(format!("{mms} mm/s")) }
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct Row {
    pub no: usize,
    pub time: String,
    /// 測試開始後幾秒
    pub at_s: f64,
    pub label: String,
    pub group: Option<String>,
    pub speed_mms: f64,
    pub start_mm: f64,
    pub target_mm: f64,
    pub end_mm: f64,
    pub err_mm: f64,
    pub corrections: u32,
    pub total_s: f64,
    pub inpos_s: Option<f64>,
    pub ideal_s: f64,
    pub peak_mms: f64,
    pub ok: bool,
    pub vib: Vib,
}

impl Row {
    pub fn new(job: &Job, no: usize, it: &Item, r: &MoveResult, at_s: f64) -> Row {
        let g = &job.geo;
        let err = g.dmm(r.end - r.target);
        Row {
            no,
            time: stamp("%H:%M:%S"),
            at_s,
            label: it.label.clone(),
            group: it.group.clone(),
            speed_mms: g.rpm_to_mms(it.rpm as f64).abs(),
            start_mm: g.mm(r.start),
            target_mm: g.mm(r.target),
            end_mm: g.mm(r.end),
            err_mm: err,
            corrections: r.corrections,
            total_s: r.total_s,
            inpos_s: r.inpos_s,
            ideal_s: r.ideal_s,
            peak_mms: g.rpm_to_mms(r.peak_rpm).abs(),
            ok: err.abs() <= job.pass_mm + 1e-9,
            vib: Vib::default(),
        }
    }
    const HEADER: &'static str = "序號,時間,經過秒,動作,分組,設定速度 mm/s,起點 mm,目標 mm,終點 mm,誤差 mm,修正次數,總時間 s,到位時間 s,理想時間 s,最高速 mm/s,合格,靜止跳動 counts,等速跳動 counts,麥克風強度,麥克風主頻 Hz,麥克風倍數,加速度 g,加速度主頻 Hz,加速度倍數,振動";
    fn csv(&self) -> String {
        let f = |v: Option<f64>, n: usize| v.map_or(String::new(), |v| format!("{v:.n$}"));
        let m = |i: usize| self.vib.ch[i];
        csv_row(&[
            self.no.to_string(),
            self.time.clone(),
            format!("{:.1}", self.at_s),
            self.label.clone(),
            self.group.clone().unwrap_or("（就位）".into()),
            num(self.speed_mms),
            format!("{:.4}", self.start_mm),
            format!("{:.4}", self.target_mm),
            format!("{:.4}", self.end_mm),
            format!("{:.4}", self.err_mm),
            self.corrections.to_string(),
            format!("{:.3}", self.total_s),
            self.inpos_s.map_or(String::new(), |t| format!("{t:.3}")),
            format!("{:.3}", self.ideal_s),
            format!("{:.1}", self.peak_mms),
            if self.ok { "OK" } else { "NG" }.into(),
            f(self.vib.still, 0),
            f(self.vib.cruise.map(|c| c.1), 0),
            f(m(0).map(|m| m.level as f64), 6),
            f(m(0).map(|m| m.hz as f64), 0),
            f(m(0).and_then(|m| m.ratio).map(|r| r as f64), 2),
            f(m(1).map(|m| m.level as f64), 4),
            f(m(1).map(|m| m.hz as f64), 0),
            f(m(1).and_then(|m| m.ratio).map(|r| r as f64), 2),
            self.vib.flags.join("；"),
        ])
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Stat {
    pub name: String,
    pub n: usize,
    pub mean: f64,
    /// 樣本標準差（n−1）
    pub sd: f64,
    pub min: f64,
    pub max: f64,
    pub worst: f64,
    pub t_mean: f64,
    pub t_max: f64,
    pub in_mean: Option<f64>,
    pub peak: f64,
    pub corrections: u32,
    /// 偵測到振動的次數
    pub vib: usize,
    pub ng: usize,
}

pub fn stat(name: &str, rows: &[&Row]) -> Option<Stat> {
    if rows.is_empty() {
        return None;
    }
    let n = rows.len() as f64;
    let e = || rows.iter().map(|r| r.err_mm);
    let mean = e().sum::<f64>() / n;
    let sd = if rows.len() > 1 { (e().map(|x| (x - mean).powi(2)).sum::<f64>() / (n - 1.0)).sqrt() } else { 0.0 };
    let inp: Vec<f64> = rows.iter().filter_map(|r| r.inpos_s).collect();
    Some(Stat {
        name: name.into(),
        n: rows.len(),
        mean,
        sd,
        min: e().fold(f64::MAX, f64::min),
        max: e().fold(f64::MIN, f64::max),
        worst: e().map(f64::abs).fold(0.0, f64::max),
        t_mean: rows.iter().map(|r| r.total_s).sum::<f64>() / n,
        t_max: rows.iter().map(|r| r.total_s).fold(0.0, f64::max),
        in_mean: (!inp.is_empty()).then(|| inp.iter().sum::<f64>() / inp.len() as f64),
        peak: rows.iter().map(|r| r.peak_mms).fold(0.0, f64::max),
        corrections: rows.iter().map(|r| r.corrections).sum(),
        vib: rows.iter().filter(|r| !r.vib.flags.is_empty()).count(),
        ng: rows.iter().filter(|r| !r.ok).count(),
    })
}

/// 進行中或已完成的測試
#[derive(Clone)]
pub struct Run {
    pub job: Job,
    pub started: String,
    pub rows: Vec<Row>,
    pub total: usize,
    pub now: String,
    /// None = 進行中；Some(原因) = 結束（空字串 = 正常完成）
    pub ended: Option<String>,
    pub csv: PathBuf,
    pub html: PathBuf,
    /// 振動檢測資料
    pub check: Option<Arc<Mutex<Check>>>,
}

impl Run {
    pub fn new(job: Job, reports: &Path) -> Run {
        let base = format!("{}_{}", stamp("%Y%m%d_%H%M%S"), job.kind.name());
        Run {
            total: job.len(),
            started: stamp("%Y-%m-%d %H:%M:%S"),
            rows: vec![],
            now: String::new(),
            ended: None,
            csv: reports.join(format!("{base}.csv")),
            html: reports.join(format!("{base}.html")),
            check: None,
            job,
        }
    }

    /// 加一筆並立刻寫進 CSV（中途斷電也不會掉資料）
    pub fn push(&mut self, r: Row) -> std::io::Result<()> {
        let res = append_csv(&self.csv, Row::HEADER, &r.csv());
        self.rows.push(r);
        res
    }

    pub fn counted(&self) -> Vec<&Row> {
        self.rows.iter().filter(|r| r.group.is_some()).collect()
    }

    pub fn overall(&self) -> Option<Stat> {
        stat("全部", &self.counted())
    }

    pub fn groups(&self) -> Vec<Stat> {
        let mut names: Vec<&String> = vec![];
        for r in &self.rows {
            if let Some(g) = &r.group {
                if !names.contains(&g) {
                    names.push(g);
                }
            }
        }
        if self.job.kind == Kind::Repeat {
            names.sort(); // P1 ＋向、P1 −向、P2 …
            names.sort_by_key(|n| n[1..].split(' ').next().and_then(|d| d.parse::<u32>().ok()));
        }
        names
            .into_iter()
            .filter_map(|n| stat(n, &self.rows.iter().filter(|r| r.group.as_ref() == Some(n)).collect::<Vec<_>>()))
            .collect()
    }

    /// 重複精度：每個點 ＋向平均 − −向平均，取絕對值最大的
    pub fn reversal(&self) -> Option<f64> {
        if self.job.kind != Kind::Repeat {
            return None;
        }
        let g = self.groups();
        g.iter()
            .filter_map(|s| {
                let p = s.name.strip_suffix(" ＋向")?;
                let o = g.iter().find(|x| x.name.strip_suffix(" −向") == Some(p))?;
                Some((s.mean - o.mean).abs())
            })
            .fold(None, |m: Option<f64>, v| Some(m.map_or(v, |m| m.max(v))))
    }

    /// (合格?, 一句話結論)
    pub fn verdict(&self) -> (bool, String) {
        let Some(s) = self.overall() else {
            return (false, "沒有資料".into());
        };
        let done = self.ended.as_deref() == Some("");
        let pass = done && s.ng == 0;
        let mut t = format!(
            "{} 次移動，最大誤差 {:.4} mm，平均 {:+.4} mm，±3σ {:.4} mm，平均每趟 {:.2} 秒",
            s.n, s.worst, s.mean, 3.0 * s.sd, s.t_mean
        );
        if let Some(r) = self.reversal() {
            t += &format!("，雙向差最大 {r:.4} mm");
        }
        if s.ng > 0 {
            t += &format!("；{} 次超過 ±{} mm", s.ng, num(self.job.pass_mm));
        }
        let v = self.rows.iter().filter(|r| !r.vib.flags.is_empty()).count();
        if v > 0 {
            t += &format!("；{v} 次偵測到振動（不影響合格判定）");
        }
        if !done {
            t += &format!("（沒跑完：{}）", self.ended.as_deref().unwrap_or("進行中"));
        }
        (pass, t)
    }

    pub fn write_html(&self) -> std::io::Result<()> {
        write_atomic(&self.html, self.to_html().as_bytes())
    }

    fn to_html(&self) -> String {
        let (pass, text) = self.verdict();
        let done = self.ended.as_deref() == Some("");
        let badge = if pass { "合格" } else if done { "不合格" } else { "未完成" };
        let title = format!("{} {}", self.job.kind.name(), self.started);
        let mut h = format!(
            "<!DOCTYPE html><html lang=\"zh-Hant\"><head><meta charset=\"utf-8\"><title>{}</title><style>{CSS}</style></head><body>\
             <h1>致動器測試報告：{}</h1><p class=\"v {}\"><b>{badge}</b> {}</p>",
            esc(&title),
            self.job.kind.name(),
            if pass { "ok" } else { "ng" },
            esc(&text)
        );
        h += "<h2>測試條件</h2><table class=\"kv\">";
        let mut kv = vec![("開始時間".to_string(), self.started.clone())];
        kv.extend(self.job.conditions.iter().cloned());
        kv.push(("合格標準".into(), format!("誤差 ±{} mm 以內", num(self.job.pass_mm))));
        if !self.job.note.trim().is_empty() {
            kv.push(("備註".into(), self.job.note.clone()));
        }
        for (k, v) in kv {
            h += &format!("<tr><th>{}</th><td>{}</td></tr>", esc(&k), esc(&v));
        }
        h += "</table>";
        h += "<h2>每次移動的誤差</h2>";
        h += &self.svg();
        h += "<h2>統計</h2><table><tr><th>分組<th>次數<th>平均誤差<th>標準差 σ<th>±3σ<th>最小<th>最大<th>平均時間 s<th>最長 s<th>平均到位 s<th>最高速 mm/s<th>修正<th>振動<th>不合格</tr>";
        for s in self.groups().iter().chain(self.overall().iter()) {
            h += &format!(
                "<tr{}><td>{}<td>{}<td>{:+.4}<td>{:.4}<td>{:.4}<td>{:+.4}<td>{:+.4}<td>{:.3}<td>{:.3}<td>{}<td>{:.1}<td>{}<td>{}<td>{}</tr>",
                if s.name == "全部" { " class=\"sum\"" } else { "" },
                esc(&s.name), s.n, s.mean, s.sd, 3.0 * s.sd, s.min, s.max, s.t_mean, s.t_max,
                s.in_mean.map_or("—".into(), |t| format!("{t:.3}")), s.peak, s.corrections, s.vib, s.ng
            );
        }
        h += "</table><p class=\"n\">位置是馬達編碼器換算的，不包含皮帶伸縮、聯軸器和螺桿背隙。要知道滑台真正的位置，請另外用百分表或雷射尺量。\
              到位時間 = 開始移動到進入定位容許誤差並不再離開。±3σ 用樣本標準差計算。</p>";
        if let Some(c) = &self.check {
            h += &crate::chart::section(&c.lk());
        }
        h += &format!("<p class=\"n\">每次移動的明細在同資料夾的 {}</p></body></html>", esc(&self.csv.file_name().unwrap_or_default().to_string_lossy()));
        h
    }

    fn svg(&self) -> String {
        let rows = self.counted();
        if rows.is_empty() {
            return "<p>沒有資料</p>".into();
        }
        let (w, ht, l, b) = (900.0, 260.0, 60.0, 24.0);
        let lim = rows.iter().map(|r| r.err_mm.abs()).fold(self.job.pass_mm, f64::max) * 1.15;
        let x = |i: usize| l + (w - l - 10.0) * (i as f64 + 0.5) / rows.len() as f64;
        let y = |e: f64| (ht - b) / 2.0 * (1.0 - e / lim) + 4.0;
        let mut s = format!("<svg viewBox=\"0 0 {w} {ht}\" role=\"img\" aria-label=\"誤差散佈圖\">");
        let p = self.job.pass_mm;
        s += &format!("<rect x=\"{l}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" class=\"band\"/>", y(p), w - l - 10.0, y(-p) - y(p));
        for v in [-p, 0.0, p] {
            s += &format!(
                "<line x1=\"{l}\" x2=\"{:.1}\" y1=\"{1:.1}\" y2=\"{1:.1}\" class=\"g\"/><text x=\"{2}\" y=\"{3:.1}\" class=\"r\">{4}</text>",
                w - 10.0, y(v), l - 6.0, y(v) + 4.0, if v == 0.0 { "0".into() } else { format!("{v:+}") }
            );
        }
        // 點太多時抽樣，但不合格的一定畫
        let step = rows.len().div_ceil(3000);
        for (i, r) in rows.iter().enumerate() {
            if i % step == 0 || !r.ok {
                s += &format!(
                    "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"{}\" class=\"{}\"><title>{} {:+.4} mm</title></circle>",
                    x(i), y(r.err_mm), if rows.len() > 300 { 1.8 } else { 3.2 }, if r.ok { "p" } else { "x" }, esc(&r.label), r.err_mm
                );
            }
        }
        s += &format!("<text x=\"{l}\" y=\"{0:.0}\">第 1 次</text><text x=\"{1}\" y=\"{0:.0}\" class=\"r\">第 {2} 次</text></svg>", ht - 6.0, w - 10.0, rows.len());
        s + "<p class=\"n\">縱軸：誤差 mm；綠色區域 = 合格範圍；紅點 = 不合格。</p>"
    }
}

pub const CSS: &str = "body{font:15px/1.6 'Microsoft JhengHei',sans-serif;max-width:1000px;margin:24px auto;padding:0 16px;color:#1c2430}\
h1{font-size:22px}h2{font-size:17px;margin-top:26px}table{border-collapse:collapse;font-size:14px}\
td,th{border:1px solid #cfd6df;padding:4px 9px;text-align:right;font-variant-numeric:tabular-nums}td:first-child,th:first-child,.kv td,.kv th{text-align:left}\
th{background:#eef2f6;white-space:nowrap}.sum td{font-weight:bold;background:#f6f8fa}.v{padding:10px 14px;border-radius:6px}.ok{background:#e3f4e6}.ng{background:#fdeaea}\
.n{color:#5a6675;font-size:13px}svg{width:100%;height:auto;font-size:12px}.band{fill:#e3f4e6}.g{stroke:#b9c2cd;stroke-width:1}.p{fill:#1769b0}.x{fill:#c62828}.r{text-anchor:end}\
.chart{margin:14px 0;border:1px solid #e7e7e7;border-radius:6px;overflow:hidden}@media print{body{margin:0}.chart{break-inside:avoid}}";

pub fn esc(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn job(kind: Kind) -> Job {
        let geo = Geo::new(10.0, 1.0, true, 0).unwrap();
        let (a, b) = (geo.raw(100.0), geo.raw(0.0));
        let points = if kind == Kind::Step { Job::step_points(&geo, a, b, 30.0) } else { Job::even_points(a, b, 5) };
        Job { kind, geo, a, b, rpm: 600, dwell_s: 0.0, pass_mm: 0.03, runs: 3, points, rpms: vec![300, 600], note: "<b>".into(), conditions: vec![] }
    }

    #[test]
    fn sequences() {
        for k in Kind::ALL {
            let j = job(k);
            let (lo, hi) = (j.a.min(j.b), j.a.max(j.b));
            let t: Vec<i64> = (0..j.len()).map(|i| j.item(i).target).collect();
            assert!(t.iter().all(|x| (lo..=hi).contains(x)), "{k:?} 超出 A/B");
            assert!(t.windows(2).all(|w| w[0] != w[1]), "{k:?} 有原地不動的步驟");
            assert_eq!(*t.last().unwrap(), j.b, "{k:?} 最後要回到 B");
        }
        assert_eq!(job(Kind::Cycle).len(), 7);
        assert_eq!(job(Kind::Step).points.len(), 4); // 0、30、60、90
        let j = job(Kind::Repeat);
        assert!(j.item(1).group.unwrap().starts_with("P2 +25.000 mm ＋向"));
        assert!(j.item(4).group.unwrap().starts_with("P5") && j.item(5).group.unwrap().ends_with("−向"));
    }

    #[test]
    fn statistics_and_report() {
        let j = job(Kind::Repeat);
        let d = std::env::temp_dir().join(format!("ps100_rep_{}", std::process::id()));
        let mut run = Run::new(j.clone(), &d);
        for i in 0..j.len() {
            let it = j.item(i);
            let e = if it.group.as_ref().is_some_and(|g| g.ends_with("＋向")) { 0.01 } else { -0.01 };
            let r = MoveResult { target: it.target, end: j.geo.raw(j.geo.mm(it.target) + e), total_s: 1.0, inpos_s: Some(0.9), ..Default::default() };
            run.push(Row::new(&j, i, &it, &r, i as f64)).unwrap();
        }
        run.ended = Some(String::new());
        let s = run.overall().unwrap();
        assert_eq!((s.n, s.ng), (24, 0));
        assert!(s.mean.abs() < 1e-4 && (s.worst - 0.01).abs() < 1e-4 && (s.sd - 0.0102).abs() < 2e-4);
        assert!((run.reversal().unwrap() - 0.02).abs() < 1e-4);
        assert!(run.verdict().0);
        run.write_html().unwrap();
        let h = std::fs::read_to_string(&run.html).unwrap();
        assert!(h.contains("合格") && h.contains("&lt;b&gt;") && !h.contains("<td><b>"));
        assert_eq!(std::fs::read_to_string(&run.csv).unwrap().lines().count(), 26);
        run.ended = Some("使用者停止".into());
        assert!(!run.verdict().0 && run.verdict().1.contains("沒跑完"));
        let _ = std::fs::remove_dir_all(&d);
    }
}
