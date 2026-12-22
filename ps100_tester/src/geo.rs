//! 機構換算與單步規劃。raw = 編碼器 counts；軸座標 mm = 方向 × (raw − 0 點) ÷ (counts/mm)
pub const CPR: f64 = 131072.0;
/// A、B 點至少要相距多少 mm
pub const MIN_SPAN_MM: f64 = 0.5;

pub fn cps(rpm: f64) -> f64 {
    rpm * CPR / 60.0
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Geo {
    pub dir: i64,
    pub zero: i64,
    pub mm_per_rev: f64,
    /// counts / mm
    pub cpm: f64,
}

impl Geo {
    pub fn new(lead_mm: f64, ratio: f64, invert: bool, zero: i64) -> Result<Geo, String> {
        if !(lead_mm > 0.0 && lead_mm.is_finite()) {
            return Err("螺桿導程必須大於 0".into());
        }
        if !(ratio > 0.0 && ratio.is_finite()) {
            return Err("皮帶輪比必須大於 0".into());
        }
        let mm_per_rev = lead_mm / ratio;
        Ok(Geo { dir: if invert { -1 } else { 1 }, zero, mm_per_rev, cpm: CPR / mm_per_rev })
    }
    pub fn mm(&self, raw: i64) -> f64 {
        self.dir as f64 * (raw - self.zero) as f64 / self.cpm
    }
    pub fn raw(&self, mm: f64) -> i64 {
        (self.zero as f64 + self.dir as f64 * mm * self.cpm).round() as i64
    }
    /// raw 位移量 → 軸 mm 位移量
    pub fn dmm(&self, counts: i64) -> f64 {
        self.dir as f64 * counts as f64 / self.cpm
    }
    pub fn rpm_to_mms(&self, rpm: f64) -> f64 {
        self.dir as f64 * rpm * self.mm_per_rev / 60.0
    }
    pub fn mms_to_rpm(&self, mms: f64) -> f64 {
        mms * 60.0 / self.mm_per_rev
    }
    /// A = ＋ 端、B = − 端 → raw 的 (下限, 上限)
    pub fn bounds(&self, a: Option<i64>, b: Option<i64>) -> (Option<i64>, Option<i64>) {
        if self.dir > 0 {
            (b, a)
        } else {
            (a, b)
        }
    }
}

/// 單步移動的目標。超過前方極限就只走到極限；前方沒設極限時單步不能超過 cap_mm
pub fn plan_step(
    geo: &Geo,
    cur: i64,
    delta: i64,
    lo: Option<i64>,
    hi: Option<i64>,
    cap_mm: f64,
    tol: i64,
) -> Result<(i64, Option<String>), String> {
    let s = if delta > 0 { 1 } else { -1 };
    let ahead = if s > 0 { hi } else { lo };
    let name = if s * geo.dir > 0 { "A 點" } else { "B 點" };
    let target = cur + delta;
    match ahead {
        None if delta.abs() as f64 > cap_mm * geo.cpm + 1.0 => {
            Err(format!("這個方向還沒設 {name}，單步不能超過 {cap_mm} mm（可在「未設極限時單步上限」修改）"))
        }
        Some(l) if (target - l) * s > 0 => {
            if (l - cur) * s <= tol {
                Err(format!("已在 {name}（軟體極限），不能再往這個方向移動"))
            } else {
                Ok((l, Some(format!("會超過 {name}，只移動到 {name}"))))
            }
        }
        _ => Ok((target, None)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn convert() {
        for inv in [false, true] {
            let g = Geo::new(10.0, 1.0, inv, -26068).unwrap();
            assert!((g.mm(g.raw(123.456)) - 123.456).abs() < 1e-3);
            assert!((g.dmm(g.dir * 131072) - 10.0).abs() < 1e-9);
        }
        // 實機設定：方向反轉、導程 10，A = +199.736 mm
        let g = Geo::new(10.0, 1.0, true, -26068).unwrap();
        assert!((g.mm(-2644044) - 199.736).abs() < 0.001);
        assert!(Geo::new(0.0, 1.0, false, 0).is_err() && Geo::new(10.0, f64::NAN, false, 0).is_err());
    }

    #[test]
    fn step_limits() {
        for inv in [false, true] {
            let g = Geo::new(10.0, 1.0, inv, 0).unwrap();
            let (a, b) = (g.raw(100.0), g.raw(0.0));
            let (lo, hi) = g.bounds(Some(a), Some(b));
            assert!(lo < hi);
            let d = |mm: f64| (g.dir as f64 * mm * g.cpm) as i64;
            assert_eq!(plan_step(&g, g.raw(50.0), d(10.0), lo, hi, 5.0, 262).unwrap().1, None);
            assert_eq!(plan_step(&g, g.raw(95.0), d(10.0), lo, hi, 5.0, 262).unwrap().0, a);
            assert!(plan_step(&g, a, d(1.0), lo, hi, 5.0, 262).unwrap_err().contains("A 點"));
            assert!(plan_step(&g, b, d(-1.0), lo, hi, 5.0, 262).unwrap_err().contains("B 點"));
            assert!(plan_step(&g, 0, d(10.0), None, None, 5.0, 262).is_err());
            assert!(plan_step(&g, 0, d(5.0), None, None, 5.0, 262).is_ok());
            // 在範圍外只能往回走
            assert!(plan_step(&g, g.raw(110.0), d(1.0), lo, hi, 5.0, 262).is_err());
            assert!(plan_step(&g, g.raw(110.0), d(-1.0), lo, hi, 5.0, 262).is_ok());
        }
    }
}
