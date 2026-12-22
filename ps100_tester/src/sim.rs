//! PS100 模擬器：不接硬體也能試用與自動測試。
//!
//! 速度環用「PI + 庫倫摩擦」模型，參數由 2026-12-18 的實機取樣擬合而來，會重現實機的行為：
//! 靜止時下 20 rpm 要約 0.2 秒才動得起來、79 rpm 實際約 75 rpm、降到 20 rpm 時先掉到約 16 rpm 再慢慢回來。
use crate::clock::Clock;
use crate::geo::CPR;
use crate::modbus::{Link, LinkError, Reply, COMM_TIMEOUT};
use crate::params::*;
use crate::sensor::{Sensors, ACC, MIC, SIM_FS};
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

#[derive(Clone, Debug)]
pub struct SimCfg {
    pub baud: u32,
    pub start_pos: i64,
    /// 機構硬端點（counts）
    pub travel: (i64, i64),
    pub wrong_dir: bool,
    /// 每次通訊失敗的機率
    pub fail_rate: f64,
    pub seed: u64,
    /// 實際加減速率 ÷ PA40/41 標稱值
    pub ramp_k: f64,
    /// 收到命令到生效的時間
    pub drive_delay: f64,
    /// 每次通訊的隨機延遲（最大值，秒）
    pub jitter: f64,
    /// 速度環：比例（PA5=200 時）、積分時間（PA6=75 時）、庫倫摩擦、摩擦過渡速度（正規化慣量 = 1）
    pub kp: f64,
    pub ti: f64,
    pub fc: f64,
    pub vs: f64,
    /// 電流環＋取樣的延遲：增益太高就會振動（預設約在 PA5 = 700 開始不穩）
    pub loop_delay: f64,
    /// 摩擦隨位置變化的比例
    pub ripple: f64,
    /// 頂住端點這麼久之後驅動器警報、放掉扭力並彈回（None = 不會）
    pub stall_alarm_s: Option<f64>,
    /// 這個時間之後完全沒有回應（模擬 USB 拔掉）
    pub unplug_at: Option<f64>,
    /// PA5 到這麼大就開始尖叫（620 Hz）：聲音和加速度看得到，編碼器看不到
    pub squeal_kp: Option<f64>,
    /// 旁邊的人在這段時間（秒）弄出很吵的固定聲音，和馬達無關
    pub noise_at: Option<(f64, f64)>,
}

impl Default for SimCfg {
    fn default() -> Self {
        SimCfg {
            baud: 9600,
            start_pos: 0,
            travel: (-60 * CPR as i64, 60 * CPR as i64),
            wrong_dir: false,
            fail_rate: 0.0,
            seed: 1,
            ramp_k: 0.81,
            drive_delay: 0.010,
            jitter: 0.004,
            kp: 393.0,
            ti: 0.138,
            fc: 14058.0,
            vs: 0.72,
            loop_delay: 0.001,
            ripple: 0.08,
            stall_alarm_s: Some(2.0),
            unplug_at: None,
            squeal_kp: None,
            noise_at: None,
        }
    }
}

/// 測試用：曾經到過的範圍、是否撞過端點、最後的速度命令
#[derive(Default, Clone, Copy, Debug)]
pub struct Extent {
    pub min: f64,
    pub max: f64,
    pub crashed: bool,
    pub pos: f64,
    pub cmd: i16,
    /// (PA5, PA6)
    pub gains: (i16, i16),
}

pub struct SimLink {
    pub cfg: SimCfg,
    pub pa: [i16; 128],
    clock: Arc<dyn Clock>,
    pos: f64,
    v: f64,
    integ: f64,
    reff: f64,
    eff_cmd: f64,
    pending: VecDeque<(f64, f64)>,
    torque: VecDeque<f64>,
    t: f64,
    v_reg: f64,
    t_reg: f64,
    rng: u64,
    stall_s: f64,
    alarm: bool,
    t_last: f64,
    pub extent: Arc<Mutex<Extent>>,
    /// 模擬的麥克風和加速度計
    pub ears: Option<Arc<Sensors>>,
    t_ear: f64,
    v_ear: f64,
}

impl SimLink {
    pub fn new(cfg: SimCfg, clock: Arc<dyn Clock>) -> Self {
        let mut pa = [0i16; 128];
        for q in PA_TABLE {
            if let Some(f) = q.factory {
                pa[q.n as usize] = f as i16;
            }
        }
        let real = [(1, 3), (2, 8028), (4, 1), (5, 200), (22, 1), (24, 0), (38, 750), (53, 1), (70, 200), (97, 1800)];
        for (n, v) in real {
            pa[n] = v;
        }
        let p = cfg.start_pos as f64;
        SimLink {
            pa,
            pos: p,
            v: 0.0,
            integ: 0.0,
            reff: 0.0,
            eff_cmd: 0.0,
            pending: VecDeque::new(),
            torque: VecDeque::new(),
            t: clock.now(),
            v_reg: 0.0,
            t_reg: -1e9,
            rng: cfg.seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            stall_s: 0.0,
            alarm: false,
            t_last: clock.now(),
            extent: Arc::new(Mutex::new(Extent { min: p, max: p, pos: p, ..Default::default() })),
            ears: None,
            t_ear: clock.now(),
            v_ear: 0.0,
            clock,
            cfg,
        }
    }

    /// 產生到現在為止的聲音和加速度：由馬達的速度變化算出來，所以真的在振動時就會變大
    fn listen(&mut self, mic: &mut Vec<[f32; 3]>, acc: &mut Vec<[f32; 3]>) {
        const LEAD: f64 = 10.0;
        while self.t_ear <= self.t {
            let g = (self.v - self.v_ear) * SIM_FS / 60.0 * LEAD / 9810.0;
            self.v_ear = self.v;
            let run = self.v.abs() / 1500.0;
            let mut n = || (0..4).map(|_| self.rnd()).sum::<f64>() - 2.0; // σ ≈ 0.58
            let (a, b, c, d) = (n(), n(), n(), n());
            let hz = |f: f64| (2.0 * std::f64::consts::PI * f * self.t_ear).sin();
            let sq = match self.cfg.squeal_kp {
                Some(k) if self.pa[5] as f64 >= k && self.enabled() => (self.pa[5] as f64 / k).powi(3) * hz(620.0),
                _ => 0.0,
            };
            let out = if self.cfg.noise_at.is_some_and(|x| (x.0..x.1).contains(&self.t_ear)) { hz(440.0) } else { 0.0 };
            mic.push([(0.002 * a + 0.02 * run * b + 0.05 * g + 0.02 * sq + 0.1 * out) as f32, 0.0, 0.0]);
            acc.push([(g + 0.005 * a + 0.03 * run * b + 0.05 * sq) as f32, (0.005 * c) as f32, (1.0 + 0.005 * d) as f32]);
            self.t_ear += 1.0 / SIM_FS;
        }
    }

    fn rnd(&mut self) -> f64 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 7;
        self.rng ^= self.rng << 17;
        (self.rng >> 11) as f64 / (1u64 << 53) as f64
    }

    fn enabled(&self) -> bool {
        self.pa[53] == 1 && self.pa[4] == 1 && self.pa[22] == 1 && !self.alarm
    }

    fn advance(&mut self, to: f64) {
        const DT: f64 = 0.0005;
        let c = self.cfg.clone();
        let sign = if c.wrong_dir { -1.0 } else { 1.0 };
        let kp = c.kp * self.pa[5].max(1) as f64 / 200.0;
        let ti = c.ti * self.pa[6].max(1) as f64 / 75.0;
        let nd = (c.loop_delay / DT).round() as usize;
        let ears = self.ears.clone().filter(|e| e.on(MIC) || e.on(ACC));
        let (mut mic, mut acc) = (vec![], vec![]);
        if ears.is_none() || to - self.t_ear > 5.0 {
            self.t_ear = to; // 感測器剛開，之前的不補
        }
        while self.t < to {
            while self.pending.front().is_some_and(|p| p.0 <= self.t) {
                self.eff_cmd = self.pending.pop_front().unwrap().1;
            }
            let on = self.enabled();
            let target = if on { self.eff_cmd } else { 0.0 };
            // 命令是 0 而且快停了 → 靜摩擦直接咬住（實機停下後位置只再動 0.000～0.003 mm）
            if target == 0.0 && self.reff == 0.0 && self.v.abs() < 1.5 && self.pending.is_empty() {
                (self.v, self.integ) = (0.0, 0.0);
                self.torque.clear();
                self.t = to;
                if ears.is_some() {
                    self.listen(&mut mic, &mut acc);
                }
                break;
            }
            let dt = DT.min(to - self.t).max(1e-9);
            // 驅動器內部斜坡
            let up = target.abs() > self.reff.abs() && self.reff * target >= 0.0;
            let ms = if up { self.pa[40] } else { self.pa[41] }.max(1) as f64;
            let step = 1e6 / ms * c.ramp_k * dt;
            self.reff += (target - self.reff).clamp(-step, step);
            // 速度環 PI + 摩擦（隱式解，低速才穩定）
            let e = self.reff - self.v;
            let imax = 3.0 * c.fc / kp;
            self.integ = (self.integ + e * dt / ti).clamp(-imax, imax);
            let u = if on { (kp * (e + self.integ)).clamp(-8.0 * c.fc, 8.0 * c.fc) } else { 0.0 };
            self.torque.push_back(u);
            let u = if self.torque.len() > nd { self.torque.pop_front().unwrap_or(u) } else { 0.0 };
            let fc = c.fc * (1.0 + c.ripple * (self.pos / CPR * 2.1).sin());
            let a = self.v + dt * u;
            let mut z = self.v;
            for _ in 0..8 {
                let th = (z / c.vs).tanh();
                let f = z - a + dt * fc * th;
                z -= (f / (1.0 + dt * fc * (1.0 - th * th) / c.vs)).clamp(-60.0, 60.0);
            }
            self.v = z;
            self.pos += sign * self.v / 60.0 * CPR * dt;
            let (lo, hi) = (c.travel.0 as f64, c.travel.1 as f64);
            let mut hit = false;
            if self.pos < lo || self.pos > hi {
                self.pos = self.pos.clamp(lo, hi);
                self.v = 0.0;
                hit = true;
                self.stall_s += dt;
                if c.stall_alarm_s.is_some_and(|s| self.stall_s > s) {
                    // 警報：放掉扭力，被機構彈回
                    self.alarm = true;
                    self.stall_s = 0.0;
                    self.pos += if self.pos <= lo { 0.15 * CPR } else { -0.15 * CPR };
                    (self.reff, self.integ) = (0.0, 0.0);
                }
            }
            let mut x = self.extent.lock().unwrap();
            (x.min, x.max, x.pos) = (x.min.min(self.pos), x.max.max(self.pos), self.pos);
            x.crashed |= hit;
            drop(x);
            self.t += dt;
            if ears.is_some() {
                self.listen(&mut mic, &mut acc);
            }
        }
        if let Some(e) = ears {
            e.feed(MIC, &mic);
            e.feed(ACC, &acc);
        }
    }

    fn pass(&mut self, s: f64) {
        self.clock.sleep(s);
        self.advance(self.clock.now());
    }

    fn begin(&mut self) -> f64 {
        let ch = 11.0 / self.cfg.baud as f64;
        let gap = self.t_last + (3.5 * ch).max(0.004) - self.clock.now();
        self.pass(gap.max(0.0));
        self.clock.now()
    }

    fn lost(&mut self) -> LinkError {
        self.pass(COMM_TIMEOUT);
        self.t_last = self.clock.now();
        LinkError::Timeout(0)
    }

    fn dead(&self) -> bool {
        self.cfg.unplug_at.is_some_and(|t| self.clock.now() >= t)
    }

    fn reg(&mut self, a: u16) -> i16 {
        let p = self.pos.round() as i64 as i32;
        match a {
            0..=127 => self.pa[a as usize],
            0x1000 => {
                // 實機的轉速暫存器約 0.17 秒才更新一次
                if self.t - self.t_reg >= 0.17 {
                    (self.v_reg, self.t_reg) = (self.v, self.t);
                }
                self.v_reg.round() as i16 * if self.cfg.wrong_dir { -1 } else { 1 }
            }
            0x1001 => p as i16,
            0x1002 => (p >> 16) as i16,
            0x1012 => 320,
            _ => 0,
        }
    }
}

impl Link for SimLink {
    fn read(&mut self, addr: u16, count: u16) -> Result<Reply, LinkError> {
        if self.dead() {
            return Err(self.lost());
        }
        let t_tx = self.begin();
        if self.cfg.fail_rate > 0.0 && self.rnd() < self.cfg.fail_rate {
            return Err(self.lost());
        }
        let ch = 11.0 / self.cfg.baud as f64;
        let (tx, rx) = (8.0 * ch, (5 + 2 * count) as f64 * ch);
        let j = self.rnd() * self.cfg.jitter;
        self.pass(tx + 0.001 + j);
        let vals = (addr..addr + count).map(|a| self.reg(a)).collect();
        self.pass(0.002 + rx);
        let done = self.clock.now();
        self.t_last = done;
        Ok(Reply { vals, t: t_tx + tx + 0.5 * (done - t_tx - tx - rx).max(0.0) })
    }

    fn write(&mut self, addr: u16, value: i16) -> Result<f64, LinkError> {
        if self.dead() {
            return Err(self.lost());
        }
        let t_tx = self.begin();
        let fail = self.cfg.fail_rate > 0.0 && self.rnd() < self.cfg.fail_rate;
        // 失敗時一半是命令沒送到、一半是命令已生效但回應掉了
        if fail && self.rnd() < 0.5 {
            return Err(self.lost());
        }
        let ch = 11.0 / self.cfg.baud as f64;
        let j = self.rnd() * self.cfg.jitter;
        self.pass(8.0 * ch + 0.001 + j);
        if addr < 128 {
            self.pa[addr as usize] = value;
            self.extent.lock().unwrap().gains = (self.pa[5], self.pa[6]);
            match addr {
                PA_SPEED1 => {
                    let t = self.clock.now() + self.cfg.drive_delay;
                    self.pending.push_back((t, value as f64));
                    self.extent.lock().unwrap().cmd = value;
                }
                PA_ALARM_CLR if value == 1 => {
                    self.alarm = false;
                    self.stall_s = 0.0;
                    self.pa[61] = 0;
                }
                _ => {}
            }
        }
        if fail {
            return Err(self.lost());
        }
        self.pass(0.003 + 8.0 * ch);
        self.t_last = self.clock.now();
        Ok(t_tx)
    }
}
