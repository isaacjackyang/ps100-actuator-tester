//! 背景控制執行緒 + 模擬驅動器（虛擬時間）
use ps100_tester::util::Lock;
use ps100_tester::{autotune::TuneJob, controller::*, geo::*, motion::*, params::*, record::*, sensor::*, sim::*, testrun::*};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

struct Rig {
    c: Controller,
    g: Geo,
    dir: PathBuf,
}

fn rig(name: &str, cfg: SimCfg) -> Rig {
    let dir = std::env::temp_dir().join(format!("ps100_ctl_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    connect(dir, cfg)
}

fn connect(dir: PathBuf, cfg: SimCfg) -> Rig {
    connect_with(dir, cfg, Sensors::none())
}

fn connect_with(dir: PathBuf, cfg: SimCfg, ears: Arc<Sensors>) -> Rig {
    let g = Geo::new(10.0, 1.0, true, 0).unwrap();
    let c = Controller::start(
        Conn::Sim { cfg: SimCfg { start_pos: g.raw(100.0), ..cfg }, fast: true },
        Tune::default(),
        None,
        Arc::new(Journal::new(&dir)),
        ears,
    );
    Rig { c, g, dir }
}

impl Rig {
    fn wait(&self, f: impl Fn(&Event) -> bool) -> Event {
        let t = Instant::now();
        loop {
            if let Ok(e) = self.c.events.recv_timeout(Duration::from_millis(50)) {
                if f(&e) {
                    return e;
                }
            }
            assert!(t.elapsed().as_secs() < 20, "等不到事件，紀錄：\n{}", self.log());
        }
    }
    fn up(self) -> Rig {
        self.wait(|e| matches!(e, Event::Connected { .. }));
        self
    }
    fn idle(&self) {
        let t = Instant::now();
        while self.c.state().busy {
            assert!(t.elapsed().as_secs() < 20, "一直忙碌\n{}", self.log());
            std::thread::sleep(Duration::from_millis(2));
        }
    }
    /// 等前面排隊的命令都做完
    fn sync(&self) {
        self.goto(self.mm());
        self.wait(|e| *e == Event::MoveDone);
    }
    fn mm(&self) -> f64 {
        self.g.mm(self.c.state().pos.unwrap())
    }
    fn lim(&self) -> (Option<i64>, Option<i64>) {
        self.g.bounds(Some(self.g.raw(200.0)), Some(self.g.raw(0.0)))
    }
    fn goto(&self, mm: f64) {
        let (lo, hi) = self.lim();
        self.c.post(Cmd::Goto { geo: self.g, target: self.g.raw(mm), rpm: 1500, lo, hi, name: "測試點".into() });
    }
    fn log(&self) -> String {
        self.c.sh.journal.with_lines(|l| l.iter().map(|x| format!("{} {}\n", x.level.tag(), x.text)).collect())
    }
    fn record(&self) -> String {
        std::fs::read_to_string(self.dir.join(RECORD_FILE)).unwrap_or_default()
    }
    fn job(&self, kind: Kind) -> Job {
        let (a, b) = (self.g.raw(200.0), self.g.raw(0.0));
        Job {
            kind,
            geo: self.g,
            a,
            b,
            rpm: 1500,
            dwell_s: 0.0,
            pass_mm: 0.03,
            runs: 3,
            points: if kind == Kind::Step { Job::step_points(&self.g, a, b, 20.0) } else { Job::even_points(a, b, 5) },
            rpms: vec![300, 900, 1500],
            note: String::new(),
            conditions: vec![],
        }
    }
    fn done(mut self) {
        assert!(self.c.shutdown());
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

#[test]
fn moves_and_records() {
    let r = rig("moves", SimCfg::default()).up();
    r.goto(150.0);
    r.wait(|e| *e == Event::MoveDone);
    assert!((r.mm() - 150.0).abs() < 0.03, "{}", r.mm());
    let (lo, hi) = r.lim();
    let step = |mm: f64| Cmd::Step { geo: r.g, delta: -(mm * r.g.cpm) as i64, rpm: 1500, lo, hi, cap_mm: 10.0 };
    r.c.post(step(100.0)); // 會超過 A → 只到 A
    r.wait(|e| *e == Event::MoveDone);
    assert!((r.mm() - 200.0).abs() < 0.03 && r.log().contains("只移動到 A 點"));
    r.c.post(step(1.0));
    r.wait(|e| *e == Event::MoveDone);
    assert!((r.mm() - 200.0).abs() < 0.03 && r.log().contains("不能再往這個方向"));
    r.c.post(Cmd::WriteParams(vec![(PA_ACC, 90)], "測試".into()));
    r.c.post(Cmd::Servo(false));
    r.goto(0.0);
    r.wait(|e| *e == Event::MoveDone);
    assert!(r.log().contains("伺服沒有 ON") && (r.mm() - 200.0).abs() < 0.03);
    assert_eq!(r.c.state().params[&PA_ACC], 90);
    let rec = r.record();
    assert!(rec.contains("全部參數") && rec.contains(&format!("{},", label(PA_ACC))) && rec.contains("本程式寫入（測試）"), "{rec}");
    // 重新連線：參數留著，沒有假的「不同」
    let dir = r.dir.clone();
    drop(r);
    let r = connect(dir, SimCfg::default()).up();
    assert_eq!(r.c.state().params[&PA_ACC], 90);
    assert!(!r.record().contains("讀取時發現"), "{}", r.record());
    let tr = std::fs::read_dir(r.dir.join("logs")).unwrap().filter(|f| f.as_ref().unwrap().file_name().to_string_lossy().starts_with("trace_")).count();
    assert_eq!(tr, 1);
    r.done();
}

#[test]
fn all_tests_run_and_report() {
    let r = rig("tests", SimCfg::default()).up();
    for k in Kind::ALL {
        r.c.post(Cmd::Test(Box::new(r.job(k))));
        r.wait(|e| *e == Event::TestDone);
        let run = r.c.sh.run.lk().clone().unwrap();
        let (pass, text) = run.verdict();
        println!("{}：{pass} {text}", k.name());
        assert_eq!(run.ended.as_deref(), Some(""), "{}", r.log());
        assert_eq!(run.rows.len(), run.total);
        assert!(pass, "{text}");
        assert!(run.html.exists() && run.csv.exists());
    }
    r.done();
}

#[test]
fn stop_cancels_running_and_queued() {
    let r = rig("stop", SimCfg::default()).up();
    r.c.post(Cmd::Test(Box::new(Job { runs: 100_000, ..r.job(Kind::Cycle) })));
    r.goto(10.0); // 排隊中的也要作廢
    let t = Instant::now();
    while r.c.sh.run.lk().as_ref().is_none_or(|x| x.rows.len() < 5) {
        assert!(t.elapsed().as_secs() < 20);
        std::thread::sleep(Duration::from_millis(1));
    }
    r.c.stop();
    r.wait(|e| *e == Event::TestDone);
    let run = r.c.sh.run.lk().clone().unwrap();
    assert_eq!(run.ended.as_deref(), Some("使用者停止"));
    assert!(run.html.exists());
    r.wait(|e| *e == Event::MoveDone);
    r.wait(|e| *e == Event::MoveDone);
    r.idle();
    assert!((r.mm() - 10.0).abs() > 0.5 || !r.log().contains("到 測試點：實際"), "排隊的移動不應該執行");
    // 停止之後新的命令要能動
    r.goto(50.0);
    r.wait(|e| *e == Event::MoveDone);
    assert!((r.mm() - 50.0).abs() < 0.03, "{}", r.log());
    r.done();
}

#[test]
fn autotune_via_controller() {
    let r = rig("tune", SimCfg::default()).up();
    let job = || Cmd::AutoTune(Box::new(TuneJob::new(r.g, r.g.raw(200.0), r.g.raw(0.0), 1500).unwrap()));
    r.c.post(job());
    let e = r.wait(|e| matches!(e, Event::TuneDone { .. }));
    assert_eq!(e, Event::TuneDone { before: (200, 75), restored: true });
    let t = r.c.sh.tune.lk().clone().unwrap();
    println!("{:?}", t.ended);
    let after = t.after.unwrap();
    assert!(t.ok && after.0 > 200, "{}", r.log());
    r.wait(|e| *e == Event::MoveDone);
    r.idle();
    let p = r.c.state().params;
    assert_eq!((p[&5], p[&6]), after);
    assert!(r.record().contains("一鍵 Auto-tune 剛性"));
    assert!(t.csv.exists());
    // 一鍵還原
    r.c.post(Cmd::SetGains(t.before, "還原 Auto-tune 前的值".into()));
    r.sync();
    let p = r.c.state().params;
    assert_eq!((p[&5], p[&6]), (200, 75));
    assert!(r.record().contains("還原 Auto-tune 前的值"));
    r.done();
}

#[test]
fn unplug_and_failed_connect() {
    let mut r = rig("unplug", SimCfg { unplug_at: Some(12.0), ..Default::default() }).up();
    r.c.post(Cmd::Test(Box::new(Job { runs: 1000, ..r.job(Kind::Cycle) })));
    r.wait(|e| *e == Event::TestDone);
    assert!(!r.c.sh.run.lk().clone().unwrap().verdict().0);
    r.idle();
    assert!(!r.c.state().comm_ok && r.log().contains("急停"), "{}", r.log());
    assert!(!r.c.shutdown(), "停止命令送不出去時要回報");
    let _ = std::fs::remove_dir_all(&r.dir);

    let r = rig("dead", SimCfg { unplug_at: Some(0.0), ..Default::default() });
    r.wait(|e| *e == Event::ConnFailed);
    let _ = std::fs::remove_dir_all(&r.dir);
}

// -------------------------------------------------------------------- 振動檢測
fn all_ears(stop: bool) -> Arc<Sensors> {
    Sensors::new(VibeSet { mic_on: true, acc_on: true, stop, ..Default::default() }, true, None)
}

fn vib_job(r: &Rig, runs: u32) -> Cmd {
    let (a, b) = (r.g.raw(200.0), r.g.raw(0.0));
    Cmd::Test(Box::new(Job { kind: Kind::Cycle, geo: r.g, a, b, rpm: 1500, dwell_s: 0.0, pass_mm: 0.03, runs, points: vec![], rpms: vec![], note: String::new(), conditions: vec![] }))
}

#[test]
fn baseline_then_test_detects_squeal_and_writes_charts() {
    let name = "vib";
    let dir = std::env::temp_dir().join(format!("ps100_ctl_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let ears = all_ears(true);
    // PA5 = 220 以上會尖叫；現在 200 是正常的
    let r = connect_with(dir.clone(), SimCfg { squeal_kp: Some(220.0), ..Default::default() }, ears.clone()).up();
    let (a, b) = (r.g.raw(200.0), r.g.raw(0.0));
    r.c.post(Cmd::Baseline { geo: r.g, a, b, rpm: 1500 });
    r.wait(|e| *e == Event::MoveDone);
    assert!(ears.base.lk().is_some(), "{}", r.log());
    let base = ps100_tester::vibe::Baseline::load(&dir).unwrap();
    assert!(base.ch[0].is_some() && base.ch[1].is_some() && base.cruise.iter().flatten().count() >= 3, "{:?}", base.cruise);
    assert!(!ears.on(MIC), "錄完要把麥克風關掉");

    // 正常狀態：12 趟都不能誤判
    r.c.post(vib_job(&r, 6));
    r.wait(|e| *e == Event::TestDone);
    let run = r.c.sh.run.lk().clone().unwrap();
    assert_eq!(run.ended.as_deref(), Some(""));
    assert_eq!(run.overall().unwrap().vib, 0, "{}", r.log());
    assert!(run.verdict().0);

    // 改成會尖叫的增益：要抓到、連續 3 次就停、圖表要齊
    r.c.post(Cmd::SetGains((250, 60), "測試".into()));
    r.c.post(vib_job(&r, 20));
    r.wait(|e| *e == Event::TestDone);
    let run = r.c.sh.run.lk().clone().unwrap();
    assert!(run.rows.len() <= 5 && run.ended.as_ref().unwrap().contains("連續 3 次"), "{:?}", run.ended);
    let f = run.rows.last().unwrap().vib.flags.join("；");
    assert!(f.contains("麥克風") && f.contains("加速度計") && f.contains("Hz"), "{f}");
    let h = std::fs::read_to_string(&run.html).unwrap();
    for x in ["馬達編碼器", "麥克風　模擬", "加速度計　模擬", "門檻 2.5 倍", "判定有振動"] {
        assert!(h.contains(x), "報告裡沒有「{x}」");
    }
    let d = run.html.with_file_name(format!("{}_圖表", run.html.file_stem().unwrap().to_string_lossy()));
    r.idle();
    for n in ["編碼器.png", "麥克風.png", "加速度計.png"] {
        assert!(std::fs::metadata(d.join(n)).unwrap().len() > 20_000, "{n}");
    }
    assert!(std::fs::read_to_string(d.join("頻譜數據.csv")).unwrap().lines().count() > 50);
    if let Some(o) = std::env::var_os("PS100_SHOTS") {
        let o = std::path::Path::new(&o);
        for n in ["編碼器", "麥克風", "加速度計"] {
            std::fs::copy(d.join(format!("{n}.png")), o.join(format!("圖_{n}.png"))).unwrap();
        }
        std::fs::copy(&run.html, o.join("report_vib.html")).unwrap();
    }
    drop(r);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn autotune_writes_chart_page() {
    let dir = std::env::temp_dir().join(format!("ps100_ctl_atc_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let r = connect_with(dir.clone(), SimCfg { squeal_kp: Some(300.0), ..Default::default() }, all_ears(true)).up();
    r.c.post(Cmd::AutoTune(Box::new(TuneJob::new(r.g, r.g.raw(200.0), r.g.raw(0.0), 1500).unwrap())));
    r.wait(|e| *e == Event::MoveDone);
    let t = r.c.sh.tune.lk().clone().unwrap();
    assert!(t.ok && t.after == Some((200, 75)), "{:?}", t.ended);
    let h = std::fs::read_to_string(t.csv.with_extension("html")).unwrap();
    assert!(h.contains("PA5 = 317") && h.contains("620 Hz") || h.contains("617 Hz"), "{}", &h[..600]);
    if let Some(o) = std::env::var_os("PS100_SHOTS") {
        let d = t.csv.with_file_name(format!("{}_圖表", t.csv.file_stem().unwrap().to_string_lossy()));
        std::fs::copy(d.join("麥克風.png"), std::path::Path::new(&o).join("圖_AutoTune_麥克風.png")).unwrap();
    }
    drop(r);
    let _ = std::fs::remove_dir_all(&dir);
}
