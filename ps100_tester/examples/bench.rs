//! 定位演算法在模擬器上的統計：cargo run --release --example bench
use ps100_tester::{clock::*, geo::*, motion::*, sim::*};
use std::sync::{atomic::AtomicU64, Arc};

fn rig(cfg: SimCfg, learned: Learned) -> Motion {
    let clock: Arc<dyn Clock> = Arc::new(SimClock::new());
    let link = Box::new(SimLink::new(cfg, clock.clone()));
    Motion::new(link, clock, Arc::new(AtomicU64::new(0)), learned)
}

fn show(m: &mut Motion, g: &Geo) {
    let tr = m.trace.take().unwrap();
    let (t0, mut p) = (tr[0].t, None::<(f64, i64)>);
    for r in &tr {
        let v = match p {
            Some((t, x)) if r.event == "sample" => format!("{:7.1}", (r.pos - x) as f64 / (r.t - t) * 60.0 / CPR),
            _ => String::new(),
        };
        if r.event == "sample" {
            p = Some((r.t, r.pos));
        }
        println!("{:7.3} {:44} {:9.4} {v} {}", r.t - t0, r.event, g.mm(r.pos), r.cmd.map_or(String::new(), |c| c.to_string()));
    }
}

fn main() {
    let arg = std::env::args().nth(1).unwrap_or_default();
    let real = Learned { k: 0.8233, lag: 0.0238, lag_stop: [0.018; 2], n: 31, baud: 9600 };
    if arg == "trace" {
        let mm: f64 = std::env::args().nth(2).unwrap().parse().unwrap();
        let g = Geo::new(10.0, 1.0, false, 0).unwrap();
        let hard = std::env::args().nth(3).is_some();
        let mut m = rig(if hard { SimCfg { fc: 20000.0, ripple: 0.3, ..Default::default() } } else { SimCfg::default() }, real);
        m.dir_ok = true;
        for i in 1..=3 {
            m.trace = Some(vec![]);
            let r = m.move_to(g.raw(mm * i as f64), 1500, None, None);
            println!("{r:?}");
            show(&mut m, &g);
        }
        return;
    }
    for (name, cfg, l) in [
        ("9600 已學過", SimCfg::default(), real),
        ("9600 沒學過", SimCfg::default(), Learned::initial(9600)),
        ("9600 抖動大", SimCfg { jitter: 0.010, ..Default::default() }, real),
        ("9600 摩擦大", SimCfg { fc: 20000.0, ripple: 0.3, ..Default::default() }, real),
        ("115200", SimCfg { baud: 115200, jitter: 0.002, ..Default::default() }, real.for_baud(115200)),
    ] {
        println!("== {name}");
        for lead in [10.0, 20.0] {
            for mm in [0.1, 1.0, 3.0, 10.0, 200.0] {
                let g = Geo::new(lead, 1.0, false, 0).unwrap();
                let rpm = 1500;
                let (mut e, mut t, mut tin, mut c, mut worst_over) = (vec![], 0.0, 0.0, 0, 0f64);
                let mut id = 0.0;
                for seed in 1..=6 {
                    let mut m = rig(SimCfg { seed, ..cfg.clone() }, l);
                    m.tol = m.tune.tol_counts(g.cpm);
                    let mut at = 0.0;
                    for i in 0..12 {
                        // 大行程來回，小行程一路走
                        at = if mm >= 50.0 { if i % 2 == 0 { mm } else { 0.0 } } else { at + mm };
                        let r = m.move_to(g.raw(at), rpm, None, None).unwrap();
                        e.push(g.dmm(r.end - r.target));
                        t += r.total_s;
                        tin += r.inpos_s.unwrap_or(9.0);
                        id += r.ideal_s;
                        c += r.corrections;
                        worst_over = worst_over.max(e.last().unwrap().abs());
                    }
                }
                let n = e.len() as f64;
                let mean = e.iter().sum::<f64>() / n;
                let sd = (e.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / n).sqrt();
                println!(
                    "  導程{lead:4} 行程{mm:7} mm：誤差 {mean:+.4}±{sd:.4} 最大 {worst_over:.4}  時間 {:.2}s 到位 {:.2}s 理想 {:.2}s 修正 {:.2}",
                    t / n, tin / n, id / n, c as f64 / n
                );
            }
        }
    }
}
