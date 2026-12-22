//! 一鍵 Auto-tune 剛性（模擬驅動器、虛擬時間）
use ps100_tester::{autotune::*, clock::*, geo::*, motion::*, sim::*};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

const LEARNED: Learned = Learned { k: 0.8233, lag: 0.0256, lag_stop: [0.020; 2], n: 31, baud: 9600 };

struct Out {
    run: TuneRun,
    res: Result<(), MoveErr>,
    gains: (i32, i32),
    cmd: i16,
    ext: Extent,
    secs: f64,
    m: Motion,
}

fn tune(cfg: SimCfg, start: (i16, i16), stop_at: Option<usize>) -> Out {
    tune_ears(cfg, start, stop_at, Sensors::none())
}

fn tune_ears(cfg: SimCfg, start: (i16, i16), stop_at: Option<usize>, ears: Arc<Sensors>) -> Out {
    let g = Geo::new(10.0, 1.0, true, 0).unwrap();
    let clock = Arc::new(SimClock::new());
    let mut link = SimLink::new(SimCfg { start_pos: g.raw(100.0), ..cfg }, clock.clone());
    (link.pa[5], link.pa[6]) = start;
    link.ears = Some(ears.clone());
    let ext: Arc<Mutex<Extent>> = link.extent.clone();
    ext.lock().unwrap().gains = start;
    let stop = Arc::new(AtomicU64::new(0));
    let mut m = Motion::new(Box::new(link), clock.clone(), stop.clone(), LEARNED);
    m.dir_ok = true;
    let (e2, mut prev) = (ears.clone(), None::<Sample>);
    m.on_sample = Box::new(move |s| {
        if let Some(p) = prev.replace(s).filter(|p| s.t > p.t) {
            e2.set_speed(s.t, (s.pos - p.pos) as f64 / (s.t - p.t) * 60.0 / CPR);
        }
    });
    let mut job = TuneJob::new(g, g.raw(200.0), g.raw(0.0), 1500).unwrap();
    job.ears = ears;
    let csv = std::env::temp_dir().join(format!("ps100_at_{}_{:?}.csv", std::process::id(), std::thread::current().id()));
    let mut run = TuneRun { started: String::new(), before: (0, 0), after: None, levels: vec![], now: String::new(), ended: None, ok: false, csv: csv.clone() };
    let mut n = 0;
    let res = autotune(&mut m, clock.clone(), &job, &mut run, &mut |_, label, _, _| {
        if !label.is_empty() {
            n += 1;
            if Some(n) == stop_at {
                stop.fetch_add(1, Ordering::SeqCst);
            }
        }
    });
    let _ = std::fs::remove_file(csv);
    let e = *ext.lock().unwrap();
    let gains = (e.gains.0 as i32, e.gains.1 as i32);
    Out { run, res, gains, cmd: e.cmd, ext: e, secs: clock.now(), m }
}

fn show(name: &str, o: &Out) {
    println!("== {name}：{:.0} 秒，{:?}", o.secs, o.run.ended);
    for l in &o.run.levels {
        println!("  PA5 {:4} PA6 {:3} {:?} 跳動 {:.0} 低速跳動 {:.0} 跟隨 {:?} 到位 {:.3}s RMS {:.4} 最大 {:.4} 聲 {:?} {}", l.kp, l.ti, l.state, l.vib, l.rough, l.follow.map(|f| (f * 100.0).round()), l.inpos_s, l.err_rms, l.err_max, l.ear, l.why);
    }
}

#[test]
fn improves_and_keeps_margin() {
    // loop_delay 越大，越早開始振動
    for delay in [0.0005, 0.001, 0.0015, 0.002, 0.003] {
        let o = tune(SimCfg { loop_delay: delay, ..Default::default() }, (200, 75), None);
        show(&format!("delay {delay}"), &o);
        assert!(o.res.is_ok() && o.run.ok);
        assert_eq!(o.run.after, Some(o.gains), "驅動器裡的值要和回報的一致");
        assert_eq!(o.cmd, 0);
        if let Some(bad) = o.run.levels.iter().rfind(|l| l.state != State::Good) {
            assert!(o.gains == (200, 75) || o.gains.0 as f64 <= 0.505 * bad.kp as f64, "餘量不夠 {:?}", o.gains);
        }
        let base = &o.run.levels[0];
        let pick = o.run.levels.iter().find(|l| (l.kp, l.ti) == o.gains).unwrap();
        assert!(pick.inpos_s <= base.inpos_s + 0.02);
        // 全程只在 A/B 中間 50 mm 內動
        let g = Geo::new(10.0, 1.0, true, 0).unwrap();
        let (x, y) = (g.mm(o.ext.min as i64), g.mm(o.ext.max as i64));
        assert!(x.min(y) > 70.0 && x.max(y) < 130.0, "{x} {y}");
        assert!(o.secs < 150.0);
        // 兩倍增益一定測過而且正常，否則維持原值
        assert!(o.gains == (200, 75) || o.run.levels.iter().any(|l| l.kp as f64 >= 1.98 * o.gains.0 as f64));
    }
}

#[test]
fn already_vibrating_goes_softer() {
    for (delay, start) in [(0.0015, (800, 20)), (0.002, (800, 20)), (0.001, (1200, 15))] {
        let o = tune(SimCfg { loop_delay: delay, ..Default::default() }, start, None);
        show("原本就振動", &o);
        assert!(o.res.is_ok() && o.gains.0 <= start.0 as i32 / 2, "{:?}", o.gains);
        // 從正常的增益開始調，找到的不穩定點要和這條路一致（判斷的解析度 = 一級）
        let up = tune(SimCfg { loop_delay: delay, ..Default::default() }, (200, 75), None);
        if let Some(bad) = up.run.levels.iter().find(|l| l.state != State::Good) {
            assert!(o.gains.0 as f64 <= 0.505 * RATIO * bad.kp as f64, "從 {start:?} 調到 {:?}，但 PA5 = {} 就會振動", o.gains, bad.kp);
        }
    }
}

#[test]
fn rough_friction_is_not_mistaken_for_vibration() {
    // 摩擦大又不均勻的機構：不能因為不平順就把增益調軟
    for ripple in [0.2, 0.4] {
        let o = tune(SimCfg { fc: 20000.0, ripple, jitter: 0.008, ..Default::default() }, (200, 75), None);
        show("摩擦大", &o);
        assert!(o.res.is_ok() && o.gains.0 >= 200, "{:?}", o.gains);
    }
}

/// 不同的雜訊下，選出來的增益離「真正開始振動」都要有餘量（真值：同一台模擬機把增益再乘 1.5 還能正常移動）
#[test]
fn margin_holds_over_many_seeds() {
    let mut picks = vec![];
    for delay in [0.001, 0.0015, 0.002] {
        for seed in 1..=15 {
            for start in [(200, 75), (800, 20)] {
                let cfg = SimCfg { loop_delay: delay, seed, ..Default::default() };
                let o = tune(cfg.clone(), start, None);
                assert!(o.res.is_ok(), "delay {delay} seed {seed} {start:?}：{:?}", o.run.ended);
                let hot = ((o.gains.0 as f64 * 1.5) as i16, (o.gains.1 as f64 / 1.5) as i16);
                let v = tune(cfg, hot, None).run.levels[0].clone();
                let ok = v.rough < 150.0 && v.err_max < 0.05;
                picks.push((delay, start.0, o.gains.0, v.rough, ok));
            }
        }
    }
    for d in [0.001, 0.0015, 0.002] {
        for s in [200, 800] {
            let g: Vec<_> = picks.iter().filter(|p| p.0 == d && p.1 == s).collect();
            let (lo, hi) = (g.iter().map(|p| p.2).min().unwrap(), g.iter().map(|p| p.2).max().unwrap());
            println!("delay {d} 從 {s}：選 PA5 {lo}～{hi}，乘 1.5 倍時跳動最大 {:.0}，正常 {}/{}", g.iter().map(|p| p.3).fold(0.0, f64::max), g.iter().filter(|p| p.4).count(), g.len());
        }
    }
    let bad = picks.iter().filter(|p| !p.4).count();
    assert!(bad * 20 <= picks.len(), "{bad}/{} 餘量不到 1.5 倍", picks.len());
}

#[test]
fn stop_restores_original() {
    for at in [2, 12, 25] {
        let o = tune(SimCfg::default(), (200, 75), Some(at));
        assert_eq!(o.res, Err(MoveErr::Aborted));
        assert_eq!((o.gains, o.cmd), ((200, 75), 0));
        assert!(o.run.ended.unwrap().contains("已還原"));
        assert_eq!((o.m.learned.lag, o.m.settle_limit), (LEARNED.lag, 2.0));
    }
}

#[test]
fn unplug_says_cannot_restore() {
    let o = tune(SimCfg { unplug_at: Some(20.0), ..Default::default() }, (200, 75), None);
    let e = o.res.unwrap_err();
    assert!(matches!(&e, MoveErr::Comm(m) if m.contains("還原 PA5/PA6 失敗") && m.contains("200/75")), "{e}");
}

#[test]
fn flaky_comm_leaves_known_gains() {
    for seed in 1..=12 {
        let o = tune(SimCfg { fail_rate: 0.004, seed, ..Default::default() }, (200, 75), None);
        assert_eq!(o.cmd, 0);
        match &o.res {
            Ok(()) => assert_eq!(o.run.after, Some(o.gains)),
            Err(_) => assert_eq!(o.gains, (200, 75), "{:?}", o.run.ended),
        }
    }
}

#[test]
fn needs_room() {
    let g = Geo::new(10.0, 1.0, false, 0).unwrap();
    assert!(TuneJob::new(g, g.raw(10.0), g.raw(0.0), 300).is_err());
    assert!((TuneJob::new(g, g.raw(30.0), g.raw(0.0), 300).unwrap().stroke() - 24.0).abs() < 0.01);
}

#[test]
fn ladder() {
    assert_eq!(gains((200, 75), 1.25), (250, 60));
    assert_eq!(gains((200, 75), 100.0), (MAX_KP, MIN_TI));
}

// -------------------------------------------------------------------- 麥克風、加速度計
use ps100_tester::sensor::*;

fn tune_with(cfg: SimCfg, start: (i16, i16), acc: bool) -> Out {
    let ears = Sensors::new(VibeSet { mic_on: !acc, acc_on: acc, ..Default::default() }, true, None);
    let _h = ears.hold();
    tune_ears(cfg, start, None, ears.clone())
}

#[test]
fn squeal_is_heard_even_if_encoder_cannot_see_it() {
    for acc in [false, true] {
        // PA5 300 以上會尖叫：317 那級要抓到，上限剩一半 → 維持原值
        let o = tune_with(SimCfg { squeal_kp: Some(300.0), ..Default::default() }, (200, 75), acc);
        show(if acc { "尖叫（加速度計）" } else { "尖叫（麥克風）" }, &o);
        assert!(o.res.is_ok() && o.gains == (200, 75), "{:?}", o.gains);
        assert!(o.run.ended.as_ref().unwrap().contains("Hz"), "{:?}", o.run.ended);
        assert!(o.run.levels.iter().all(|l| l.kp <= 320), "聽到之後不能再往上調");
        // 1000 才尖叫：不能影響正常的調整
        let o = tune_with(SimCfg { squeal_kp: Some(620.0), ..Default::default() }, (200, 75), acc);
        assert!(o.res.is_ok() && (252..=317).contains(&o.gains.0), "{:?}", o.gains);
    }
}

#[test]
fn sensors_do_not_change_a_good_result() {
    // 沒有異音時，有沒有開感測器，結果要一樣（增益變大、聲音跟著變大不能算振動）
    for seed in 1..=8 {
        for delay in [0.001, 0.0015, 0.002] {
            let cfg = SimCfg { seed, loop_delay: delay, ..Default::default() };
            let (a, b) = (tune(cfg.clone(), (200, 75), None), tune_with(cfg, (200, 75), seed % 2 == 0));
            assert!(b.res.is_ok() && b.gains.0 >= 200 && b.gains.0 <= (a.gains.0 as f64 * 1.3) as i32, "seed {seed}：{:?} {:?}", a.gains, b.gains);
            assert!(!b.run.levels.iter().any(|l| l.state == State::Retested), "誤判");
        }
    }
}

#[test]
fn outside_noise_is_retested() {
    // 旁邊有人開了幾秒的機器：退回原本的增益也聽得到 → 不是馬達，等安靜再重測
    for (at, secs) in [(20.0, 0.8), (24.0, 1.5), (25.0, 6.0)] {
        let o = tune_with(SimCfg { noise_at: Some((at, at + secs)), ..Default::default() }, (200, 75), false);
        show("旁邊有聲音", &o);
        assert!(o.res.is_ok() && o.gains.0 > 200, "{:?}", o.gains);
        assert!(o.run.levels.iter().any(|l| l.state == State::Retested));
    }
    // 一直很吵：說清楚原因，還原原值
    let o = tune_with(SimCfg { noise_at: Some((20.0, 900.0)), ..Default::default() }, (200, 75), false);
    assert!(o.gains == (200, 75) && o.res.unwrap_err().to_string().contains("旁邊一直有"), "{:?}", o.run.ended);
}
