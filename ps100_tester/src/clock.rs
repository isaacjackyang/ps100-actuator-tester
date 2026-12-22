//! 時鐘：實機用真實時間，測試用虛擬時間（跑得很快、結果可重現）。
use std::sync::Mutex;
use std::time::{Duration, Instant};

pub trait Clock: Send + Sync {
    /// 秒，單調遞增
    fn now(&self) -> f64;
    fn sleep(&self, s: f64);
}

pub struct RealClock(Instant);

impl RealClock {
    pub fn new() -> Self {
        RealClock(Instant::now())
    }
}

impl Default for RealClock {
    fn default() -> Self {
        Self::new()
    }
}

impl Clock for RealClock {
    fn now(&self) -> f64 {
        self.0.elapsed().as_secs_f64()
    }
    /// 先睡到剩 1.5 ms，再忙等：換段／停止命令的時間點才會準
    fn sleep(&self, s: f64) {
        if s <= 0.0 {
            return;
        }
        let end = Instant::now() + Duration::from_secs_f64(s);
        if s > 0.002 {
            std::thread::sleep(Duration::from_secs_f64(s - 0.0015));
        }
        while Instant::now() < end {
            std::hint::spin_loop();
        }
    }
}

/// 虛擬時間：sleep 只是把時間往前推
#[derive(Default)]
pub struct SimClock(Mutex<f64>);

impl SimClock {
    pub fn new() -> Self {
        Self::default()
    }
}

impl Clock for SimClock {
    fn now(&self) -> f64 {
        *self.0.lock().unwrap()
    }
    fn sleep(&self, s: f64) {
        if s > 0.0 {
            *self.0.lock().unwrap() += s;
        }
    }
}
