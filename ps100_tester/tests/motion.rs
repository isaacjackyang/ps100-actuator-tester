//! 定位核心在模擬驅動器上的測試（虛擬時間）
use ps100_tester::{clock::*, geo::*, motion::*, params::*, sim::*};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

struct Rig {
    m: Motion,
    clock: Arc<SimClock>,
    ext: Arc<Mutex<Extent>>,
    stop: Arc<AtomicU64>,
}

const LEARNED: Learned = Learned { k: 0.8233, lag: 0.0238, lag_stop: [0.018; 2], n: 31, baud: 9600 };

fn rig(cfg: SimCfg, l: Learned) -> Rig {
    let clock = Arc::new(SimClock::new());
    let link = Box::new(SimLink::new(cfg, clock.clone()));
    let (ext, stop) = (link.extent.clone(), Arc::new(AtomicU64::new(0)));
    Rig { m: Motion::new(link, clock.clone(), stop.clone(), l), clock, ext, stop }
}

fn geo(lead: f64, inv: bool) -> Geo {
    Geo::new(lead, 1.0, inv, 0).unwrap()
}

impl Rig {
    fn e(&self) -> Extent {
        *self.ext.lock().unwrap()
    }
}

#[test]
fn accurate_for_all_distances() {
    for l in [LEARNED, Learned::initial(9600)] {
        for inv in [false, true] {
            let g = geo(10.0, inv);
            let (mut n, mut out, mut worst) = (0, 0, 0f64);
            for seed in 1..=8 {
                let mut r = rig(SimCfg { seed, ..Default::default() }, l);
                let mut at = 0.0;
                for d in [10.0, 0.05, -0.3, 1.0, -10.0, 100.0, -100.0, 2.0, 0.5, -3.0, 199.7, -199.7] {
                    at += d;
                    let x = r.m.move_to(g.raw(at), 1500, None, None).unwrap();
                    let e = g.dmm(x.end - x.target).abs();
                    worst = worst.max(e);
                    n += 1;
                    out += (e > 0.02) as i32;
                    assert!(x.total_s < 4.0, "太慢 {x:?}");
                }
            }
            assert!(worst < 0.04 && out * 50 <= n, "最大 {worst}，超出 {out}/{n}");
        }
    }
}

#[test]
fn ten_mm_steps_are_fast() {
    // 舊版在實機上 10 mm 單步要 2.1～2.4 秒、差到 0.27 mm
    let g = geo(10.0, true);
    let mut r = rig(SimCfg::default(), LEARNED);
    r.m.dir_ok = true;
    let mut t = 0.0;
    for i in 1..=20 {
        t += r.m.move_to(g.raw(10.0 * i as f64), 1500, None, None).unwrap().total_s;
    }
    assert!(t / 20.0 < 0.8, "平均 {:.2} 秒", t / 20.0);
}

#[test]
fn never_passes_soft_limits() {
    for inv in [false, true] {
        for lead in [5.0, 10.0, 40.0] {
            let g = geo(lead, inv);
            for seed in 1..=5 {
                let mut r = rig(SimCfg { seed, start_pos: g.raw(50.0), ..Default::default() }, Learned::initial(9600));
                r.m.tol = r.m.tune.tol_counts(g.cpm);
                let (a, b) = (g.raw(100.0), g.raw(0.0));
                let (lo, hi) = g.bounds(Some(a), Some(b));
                for mm in [100.0, 99.8, 100.0, 0.0, 0.1, 0.0, 50.0, 100.0, 0.0] {
                    r.m.move_to(g.raw(mm), 1500, lo, hi).unwrap();
                }
                let e = r.e();
                let slack = 0.08 * g.cpm.max(CPR / 10.0) * (lead / 10.0).max(1.0);
                assert!(e.min > lo.unwrap() as f64 - slack && e.max < hi.unwrap() as f64 + slack,
                    "導程 {lead} 超出 {:.3} / {:.3} mm", (lo.unwrap() as f64 - e.min) / g.cpm, (e.max - hi.unwrap() as f64) / g.cpm);
            }
        }
    }
}

#[test]
fn slow_unlearned_drive_does_not_run_away() {
    // 實際加減速比預設慢很多、延遲也長：第一次移動不能衝過頭太多
    let g = geo(10.0, false);
    for (k, delay) in [(0.6, 0.010), (0.75, 0.030), (0.6, 0.025)] {
        let mut r = rig(SimCfg { ramp_k: k, drive_delay: delay, ..Default::default() }, Learned::initial(9600));
        let x = r.m.move_to(g.raw(200.0), 1500, None, None).unwrap();
        let over = r.e().max / g.cpm - 200.0;
        assert!(over < 1.0, "k={k} delay={delay} 衝過頭 {over:.2} mm");
        assert!(g.dmm(x.end - x.target).abs() < 0.04);
    }
}

#[test]
fn wrong_direction_is_caught() {
    let g = geo(10.0, false);
    let mut r = rig(SimCfg { wrong_dir: true, ..Default::default() }, LEARNED);
    let e = r.m.move_to(g.raw(50.0), 1500, None, None).unwrap_err();
    assert!(e.to_string().contains("方向異常"), "{e}");
    assert!(r.e().min.abs() / g.cpm < 1.5 && r.e().cmd == 0, "{:?}", r.e());
}

#[test]
fn end_stop_is_detected_fast() {
    let g = geo(10.0, false);
    for rpm in [30, 60, 300, 1500] {
        let end = g.raw(40.0);
        let mut r = rig(SimCfg { travel: (g.raw(-100.0), end), ..Default::default() }, LEARNED);
        r.m.dir_ok = true;
        let t0 = r.clock.now();
        let e = r.m.move_to(g.raw(80.0), rpm, None, None).unwrap_err();
        let push = r.clock.now() - t0 - 40.0 / (rpm as f64 / 6.0);
        assert!(matches!(&e, MoveErr::Fault(m) if m.contains("端點")), "{e}");
        assert!(push < 1.0, "{rpm} rpm 頂住 {push:.2} 秒才停");
        assert_eq!(r.e().cmd, 0);
    }
}

#[test]
fn pushed_back_is_not_called_wrong_direction() {
    // 低速頂到端點、驅動器警報後彈回（實機 12/18 22:52 的情況）
    let g = geo(10.0, false);
    let cfg = SimCfg { travel: (g.raw(-100.0), g.raw(9.9)), stall_alarm_s: Some(0.1), ..Default::default() };
    let mut r = rig(cfg, LEARNED);
    r.m.dir_ok = true;
    let e = r.m.move_to(g.raw(10.0), 300, None, None).unwrap_err().to_string();
    assert!((e.contains("彈回") || e.contains("離目標還很遠")) && !e.contains("方向異常"), "{e}");
    // 還在走的時候被彈回
    let cfg = SimCfg { travel: (g.raw(-100.0), g.raw(30.0)), stall_alarm_s: Some(0.05), ..Default::default() };
    let mut r = rig(cfg, LEARNED);
    r.m.dir_ok = true;
    let e = r.m.move_to(g.raw(80.0), 60, None, None).unwrap_err().to_string();
    assert!(e.contains("彈回"), "{e}");
}

#[test]
fn servo_off_and_abort() {
    let g = geo(10.0, false);
    let clock = Arc::new(SimClock::new());
    let mut link = SimLink::new(SimCfg::default(), clock.clone());
    link.pa[PA_SERVO_EN as usize] = 0;
    let mut m = Motion::new(Box::new(link), clock, Arc::new(AtomicU64::new(0)), LEARNED);
    assert!(m.move_to(g.raw(50.0), 1500, None, None).unwrap_err().to_string().contains("沒有在動"));

    let mut r = rig(SimCfg::default(), LEARNED);
    let (stop, mut n) = (r.stop.clone(), 0);
    r.m.on_sample = Box::new(move |_| {
        n += 1;
        if n == 15 {
            stop.fetch_add(1, Ordering::SeqCst);
        }
    });
    assert_eq!(r.m.move_to(g.raw(200.0), 1500, None, None).unwrap_err(), MoveErr::Aborted);
    assert_eq!(r.e().cmd, 0);
    // 按過停止之後要重新 arm 才能動
    assert_eq!(r.m.move_to(g.raw(10.0), 1500, None, None).unwrap_err(), MoveErr::Aborted);
    let seq = r.stop.load(Ordering::SeqCst);
    r.m.arm(seq);
    r.m.on_sample = Box::new(|_| {});
    r.m.move_to(g.raw(10.0), 1500, None, None).unwrap();
}

#[test]
fn flaky_comm_never_leaves_motor_running() {
    let g = geo(10.0, false);
    let (mut ok, mut bad, mut over) = (0, 0, 0);
    for seed in 1..=60 {
        let (a, b) = (g.raw(200.0), g.raw(0.0));
        let mut r = rig(SimCfg { fail_rate: 0.02, seed, ..Default::default() }, LEARNED);
        for i in 0..4 {
            let t = if i % 2 == 0 { a } else { b };
            match r.m.move_to(t, 1500, Some(b), Some(a)) {
                Ok(_) => ok += 1,
                Err(MoveErr::Comm(_)) => bad += 1,
                Err(MoveErr::Fault(m)) if m.contains("軟體極限") => over += 1, // 降速命令掉了，有抓到
                Err(e) => panic!("seed {seed}: {e}"),
            }
            assert_eq!(r.e().cmd, 0, "seed {seed} 停止後命令不是 0");
            let e = r.e();
            assert!(e.max / g.cpm < 215.0 && e.min / g.cpm > -15.0, "seed {seed} 衝出範圍 {e:?}");
        }
    }
    // 2% 掉包 = 一半以上的移動都會遇到，這裡看的是安全；實機兩次共 5600 次取樣沒有掉過
    assert!(ok > 2 * bad && over < 15, "成功 {ok} 通訊失敗 {bad} 超出極限 {over}");
}

#[test]
fn unplugged_says_so() {
    let g = geo(10.0, false);
    let mut r = rig(SimCfg { unplug_at: Some(0.5), ..Default::default() }, LEARNED);
    let e = r.m.move_to(g.raw(200.0), 1500, None, None).unwrap_err();
    assert!(matches!(&e, MoveErr::Comm(m) if m.contains("急停")), "{e}");
}

#[test]
fn learning_converges() {
    let g = geo(10.0, false);
    let mut r = rig(SimCfg::default(), Learned::initial(9600));
    for i in 0..12 {
        r.m.move_to(g.raw(if i % 2 == 0 { 200.0 } else { 0.0 }), 1500, None, None).unwrap();
    }
    let l = r.m.learned;
    assert!((l.k - 0.81).abs() < 0.03 && l.n >= 8 && l.valid(), "{l:?}");
}

#[test]
fn faster_baud_works() {
    let g = geo(10.0, false);
    for baud in [19200, 57600, 115200] {
        let mut r = rig(SimCfg { baud, ..Default::default() }, LEARNED.for_baud(baud));
        for i in 0..8 {
            let x = r.m.move_to(g.raw(if i % 2 == 0 { 200.0 } else { 0.0 }), 1500, None, None).unwrap();
            assert!(g.dmm(x.end - x.target).abs() < 0.03, "{baud}: {x:?}");
        }
    }
}
