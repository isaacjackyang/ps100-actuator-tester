//! 設定檔（JSON）。第一次執行時匯入 Python 版 actuator_jog_settings.json。
use crate::geo::Geo;
use crate::motion::{Learned, Tune};
use crate::sensor::VibeSet;
use crate::util::{num, write_atomic};
use serde::{Deserialize, Serialize};
use std::path::Path;

pub const FILE: &str = "tester_settings.json";
pub const PY_FILE: &str = "actuator_jog_settings.json";

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TestParams {
    pub cycles: u32,
    pub dwell_s: f64,
    pub points: u32,
    pub runs: u32,
    pub sweep_from: f64,
    pub sweep_to: f64,
    pub sweep_n: u32,
    pub sweep_runs: u32,
    pub step_mm: f64,
    pub step_runs: u32,
    /// 合格標準：誤差絕對值 ≤ 這麼多 mm
    pub pass_mm: f64,
    pub note: String,
}

impl Default for TestParams {
    fn default() -> Self {
        TestParams {
            cycles: 20,
            dwell_s: 0.0,
            points: 5,
            runs: 5,
            sweep_from: 50.0,
            sweep_to: 250.0,
            sweep_n: 5,
            sweep_runs: 3,
            step_mm: 10.0,
            step_runs: 1,
            pass_mm: 0.03,
            note: String::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub port: String,
    pub baud: u32,
    pub fmt: String,
    pub slave: u8,
    pub lead_mm: f64,
    pub ratio: f64,
    pub invert: bool,
    pub speed_mm_s: f64,
    pub step_mm: f64,
    pub cap_mm: f64,
    pub zero_raw: Option<i64>,
    pub a_raw: Option<i64>,
    pub b_raw: Option<i64>,
    pub last_raw: Option<i64>,
    pub tune: Tune,
    pub learned: Option<Learned>,
    pub learned_rec: Option<Learned>,
    pub test: TestParams,
    pub vibe: VibeSet,
    /// Auto-tune 前的 (PA5, PA6)：給「還原」用
    pub gains_before: Option<(i32, i32)>,
    /// Auto-tune 進行中（程式不正常結束時，下次連線會提醒還原）
    pub gains_pending: bool,
    /// 累計寫了幾次速度命令 PA24
    pub speed_writes: u64,
    pub program_version: String,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            port: String::new(),
            baud: 9600,
            fmt: "8N2".into(),
            slave: 1,
            lead_mm: 10.0,
            ratio: 1.0,
            invert: false,
            speed_mm_s: 50.0,
            step_mm: 1.0,
            cap_mm: 10.0,
            zero_raw: None,
            a_raw: None,
            b_raw: None,
            last_raw: None,
            tune: Tune::default(),
            learned: None,
            learned_rec: None,
            test: TestParams::default(),
            vibe: VibeSet::default(),
            gains_before: None,
            gains_pending: false,
            speed_writes: 0,
            program_version: String::new(),
        }
    }
}

/// Python 版的延遲從「幀間隔之前」起算，Rust 版從真正開始送的時刻起算，取樣時刻也估得比較晚：合計約差 2.5 ms
const PY_LAG_SHIFT: f64 = 0.0025;

impl Settings {
    /// 回傳 (設定, 要告訴使用者的訊息)
    pub fn load(dir: &Path) -> (Settings, Option<String>) {
        let path = dir.join(FILE);
        if let Ok(text) = std::fs::read_to_string(&path) {
            return match serde_json::from_str::<Settings>(&text) {
                Ok(mut s) => {
                    s.tune = s.tune.clamped();
                    s.learned = s.learned.filter(|l| l.valid());
                    (s, None)
                }
                Err(e) => {
                    let bad = path.with_extension("json.bad");
                    let _ = std::fs::rename(&path, &bad);
                    (Settings::default(), Some(format!("設定檔壞了（{e}），已改名為 {FILE}.bad，這次用預設值")))
                }
            };
        }
        if let Ok(text) = std::fs::read_to_string(dir.join(PY_FILE)) {
            if let Some(s) = Self::from_python(&text) {
                return (s, Some(format!("第一次執行：已從 Python 版的 {PY_FILE} 匯入設定（導程、方向、A/B 點、量到的驅動器特性）")));
            }
        }
        (Settings::default(), None)
    }

    pub fn from_python(text: &str) -> Option<Settings> {
        let v: serde_json::Value = serde_json::from_str(text).ok()?;
        let d = Settings::default();
        let f = |k: &str, def: f64| v[k].as_f64().unwrap_or(def);
        let i = |k: &str| v[k].as_i64();
        let baud = i("baud").unwrap_or(9600) as u32;
        let l = &v["drive_learn"];
        let learned = (|| {
            let ls = l["lag_stop"].as_f64()? - PY_LAG_SHIFT;
            Some(Learned {
                k: l["k"].as_f64()?,
                lag: l["lag"].as_f64()? - PY_LAG_SHIFT,
                lag_stop: [ls; 2],
                n: l["n"].as_u64().unwrap_or(1) as u32,
                baud,
            })
        })()
        .filter(Learned::valid);
        Some(Settings {
            port: v["port"].as_str().unwrap_or("").into(),
            baud,
            fmt: v["fmt"].as_str().unwrap_or("8N2").into(),
            slave: i("slave").unwrap_or(1).clamp(1, 254) as u8,
            lead_mm: f("lead_mm", d.lead_mm),
            ratio: f("ratio", d.ratio),
            invert: v["invert"].as_bool().unwrap_or(false),
            speed_mm_s: f("speed_mm_s", d.speed_mm_s),
            step_mm: f("step_mm", d.step_mm),
            cap_mm: f("cap_mm", d.cap_mm),
            zero_raw: i("zero_raw"),
            a_raw: i("a_raw"),
            b_raw: i("b_raw"),
            last_raw: i("last_raw"),
            learned,
            learned_rec: learned,
            test: TestParams {
                cycles: i("cycles").unwrap_or(20).max(1) as u32,
                dwell_s: f("dwell_s", 0.0),
                ..TestParams::default()
            },
            program_version: v["program_version"].as_str().unwrap_or("").into(),
            ..d
        })
    }

    pub fn save(&self, dir: &Path) -> std::io::Result<()> {
        write_atomic(&dir.join(FILE), serde_json::to_string_pretty(self)?.as_bytes())
    }

    pub fn geo(&self) -> Result<Geo, String> {
        Geo::new(self.lead_mm, self.ratio, self.invert, self.zero_raw.unwrap_or(0))
    }

    /// 要列入參數變更紀錄的設定：(項目, 值, 說明)
    pub fn tracked(&self) -> Vec<(&'static str, String, String)> {
        let g = self.geo().ok();
        let pt = |r: Option<i64>| r.map_or("（未設）".to_string(), |v| v.to_string());
        let mm = |r: Option<i64>| match (r, &g) {
            (Some(r), Some(g)) => format!("= {:+.3} mm", g.mm(r)),
            _ => String::new(),
        };
        let yn = |b: bool| if b { "是" } else { "否" }.to_string();
        let s = String::new;
        vec![
            ("序列埠", self.port.clone(), s()),
            ("鮑率", self.baud.to_string(), s()),
            ("通訊格式", self.fmt.clone(), s()),
            ("站號", self.slave.to_string(), s()),
            ("螺桿導程 (mm)", num(self.lead_mm), s()),
            ("皮帶輪比", num(self.ratio), s()),
            ("方向反轉", yn(self.invert), s()),
            ("移動速度 (mm/s)", num(self.speed_mm_s), s()),
            ("單步距離 (mm)", num(self.step_mm), s()),
            ("未設極限時單步上限 (mm)", num(self.cap_mm), s()),
            ("零點 (raw)", pt(self.zero_raw), s()),
            ("A 點 (raw)", pt(self.a_raw), mm(self.a_raw)),
            ("B 點 (raw)", pt(self.b_raw), mm(self.b_raw)),
            ("定位容許誤差 (mm)", num(self.tune.tol_mm), s()),
            ("最多修正次數", self.tune.max_corr.to_string(), s()),
            ("低速段轉速 (rpm)", num(self.tune.creep_rpm), s()),
            ("起步轉速 (rpm)", num(self.tune.start_rpm), s()),
            ("麥克風偵測", if self.vibe.mic_on { if self.vibe.mic_dev.is_empty() { "開（自動選）".into() } else { self.vibe.mic_dev.clone() } } else { "關".into() }, s()),
            ("加速度計", if self.vibe.acc_on { format!("開 {}", self.vibe.acc_port) } else { "關".into() }, s()),
            ("振動門檻（正常的幾倍）", num(self.vibe.sens), s()),
            ("連續振動時停止測試", yn(self.vibe.stop), s()),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PY: &str = r#"{"port":"COM3","baud":9600,"fmt":"8N2","slave":1,"lead_mm":10.0,"ratio":1.0,"invert":true,
      "speed_mm_s":250.0,"step_mm":10.0,"cap_mm":10.0,"cycles":20,"dwell_s":0.0,"zero_raw":-26068,"a_raw":-2644044,
      "b_raw":-26073,"last_raw":-34158,"drive_learn":{"k":0.8233,"lag":0.0281,"lag_stop":0.0224,"n":31},
      "program_version":"2026-12-18b"}"#;

    #[test]
    fn imports_python_settings() {
        let s = Settings::from_python(PY).unwrap();
        assert_eq!((s.port.as_str(), s.lead_mm, s.invert, s.a_raw), ("COM3", 10.0, true, Some(-2644044)));
        let l = s.learned.unwrap();
        assert!((l.k - 0.8233).abs() < 1e-9 && (l.lag - 0.0256).abs() < 1e-9 && l.n == 31);
        assert!(s.tracked().iter().any(|t| t.0 == "A 點 (raw)" && t.2 == "= +199.736 mm"));
    }

    #[test]
    fn survives_missing_and_broken_files() {
        let d = std::env::temp_dir().join(format!("ps100_set_{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        assert_eq!(Settings::load(&d).0, Settings::default());
        std::fs::write(d.join(FILE), "{ 壞掉").unwrap();
        assert!(Settings::load(&d).1.unwrap().contains("壞了"));
        let s = Settings { lead_mm: 5.0, ..Default::default() };
        s.save(&d).unwrap();
        assert_eq!(Settings::load(&d).0, s);
        std::fs::write(d.join(FILE), r#"{"lead_mm": 20}"#).unwrap(); // 舊檔缺欄位 → 補預設值
        assert_eq!(Settings::load(&d).0.lead_mm, 20.0);
        let _ = std::fs::remove_dir_all(&d);
    }
}
