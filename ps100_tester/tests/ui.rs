//! 介面操作測試：真的去按畫面上的按鈕（模擬驅動器、虛擬時間）。
//! 設環境變數 PS100_SHOTS=資料夾 時，順便把每個畫面存成 PNG。
use egui_kittest::{kittest::Queryable, Harness};
use ps100_tester::app::App;
use ps100_tester::testrun::Kind;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

type H = Harness<'static, App>;

fn dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("ps100_ui_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn open(d: &Path) -> H {
    let d = d.to_path_buf();
    let mut h = Harness::builder().with_size([1240.0, 860.0]).with_theme(eframe::egui::Theme::Light).build_eframe(move |cc| {
        let mut a = App::new(&cc.egui_ctx, &d, true);
        a.fast_sim = true;
        a
    });
    h.run_steps(3);
    h
}

fn click(h: &mut H, label: &str) {
    h.get_by_label(label).click();
    h.run_steps(3);
}

fn wait(h: &mut H, what: &str, f: impl Fn(&App) -> bool) {
    let t = Instant::now();
    while !f(h.state()) {
        assert!(t.elapsed().as_secs() < 30, "等不到：{what}\n{}", log(h));
        std::thread::sleep(Duration::from_millis(5));
        h.step();
    }
    h.run_steps(2);
}

fn log(h: &H) -> String {
    h.state().j.with_lines(|l| l.iter().map(|x| format!("{} {}\n", x.level.tag(), x.text)).collect())
}

fn mm(h: &H) -> f64 {
    h.state().set.geo().unwrap().mm(h.state().state().pos.unwrap())
}

fn shot(h: &mut H, name: &str) {
    if let Some(d) = std::env::var_os("PS100_SHOTS") {
        h.run_steps(2);
        h.render().unwrap().save(Path::new(&d).join(format!("{name}.png"))).unwrap();
    }
}

fn idle(h: &mut H) {
    wait(h, "閒置", |a| a.state().connected && !a.state().busy);
}

fn connect(h: &mut H) {
    click(h, "連線");
    wait(h, "連線", |a| a.state().connected && !a.state().params.is_empty());
}

/// 用畫面按鈕設定 B = 0、A = +200
fn set_ab(h: &mut H) {
    click(h, "設 B 在這裡");
    h.state_mut().set.cap_mm = 200.0;
    h.state_mut().set.step_mm = 200.0;
    h.run_steps(2);
    click(h, "＋ 200 mm");
    idle(h);
    click(h, "設 A 在這裡");
}

#[test]
fn whole_session() {
    let d = dir("all");
    let mut h = open(&d);
    shot(&mut h, "0_未連線");
    connect(&mut h);
    set_ab(&mut h);
    assert!((mm(&h) - 200.0).abs() < 0.03, "{}", mm(&h));
    assert!(h.state().set.a_raw.is_some() && h.state().set.b_raw.is_some());
    click(&mut h, "到 B 點");
    idle(&mut h);
    assert!(mm(&h).abs() < 0.03);
    shot(&mut h, "1_手動");

    // 自動測試
    for (k, n) in [(Kind::Repeat, "重複精度"), (Kind::Sweep, "速度掃描")] {
        click(&mut h, "自動測試");
        h.state_mut().kind = k;
        h.state_mut().set.speed_mm_s = 250.0;
        h.state_mut().set.test.note = "負載 5 kg".into();
        h.run_steps(2);
        click(&mut h, "開始測試");
        wait(&mut h, n, |a| a.last_run().is_some_and(|r| r.ended.is_some()) && !a.state().busy);
        let r = h.state().last_run().unwrap();
        assert!(r.verdict().0 && r.html.exists(), "{}", r.verdict().1);
        shot(&mut h, &format!("2_{n}"));
        if let Some(o) = std::env::var_os("PS100_SHOTS") {
            std::fs::copy(&r.html, Path::new(&o).join(format!("report_{k:?}.html"))).unwrap();
        }
    }

    let moves = 2.0 + 41.0 + 31.0;
    let per = h.state().set.speed_writes as f64 / moves;
    println!("每次移動平均寫 {per:.1} 次 PA24");
    assert!((2.0..7.0).contains(&per));

    // 剛性 Auto-tune：有確認、有結果、可以還原
    click(&mut h, "剛性 Auto-tune");
    click(&mut h, "一鍵 Auto-tune");
    assert!(h.state().dialog_open());
    shot(&mut h, "3_確認");
    click(&mut h, "開始 Auto-tune");
    assert!(h.state().set.gains_pending || h.state().last_tune().is_some());
    wait(&mut h, "Auto-tune", |a| a.last_tune().is_some_and(|t| t.ended.is_some()) && !a.state().busy);
    let t = h.state().last_tune().unwrap();
    assert!(t.ok && t.after.unwrap().0 > 200, "{:?}", t.ended);
    wait(&mut h, "記號清除", |a| !a.set.gains_pending);
    assert_eq!(h.state().set.gains_before, Some((200, 75)));
    shot(&mut h, "4_AutoTune結果");
    click(&mut h, "還原成調整前的值（200/75）");
    wait(&mut h, "還原", |a| a.state().params[&5] == 200 && a.state().params[&6] == 75);

    click(&mut h, "驅動器參數");
    click(&mut h, "改 PA40");
    shot(&mut h, "5_參數");
    click(&mut h, "監看與警報");
    wait(&mut h, "監看", |a| !a.state().monitor.is_empty());
    shot(&mut h, "6_監看");
    click(&mut h, "變更紀錄");
    shot(&mut h, "7_紀錄");
    let rec = std::fs::read_to_string(d.join("sim/參數變更紀錄.csv")).unwrap();
    for x in ["A 點 (raw)", "一鍵 Auto-tune 剛性", "還原 Auto-tune 前的值", "移動速度 (mm/s)"] {
        assert!(rec.contains(x), "紀錄裡沒有 {x}\n{rec}");
    }
    assert!(!d.join("參數變更紀錄.csv").exists(), "模擬不能寫進真的紀錄");

    // 中斷、重連：要先問 A/B 點，回答之前不能動
    click(&mut h, "中斷連線");
    let a = h.state().set.a_raw;
    drop(h);
    let mut h = open(&d);
    assert_eq!(h.state().set.a_raw, a);
    connect(&mut h);
    wait(&mut h, "A/B 對話框", |a| a.dialog_open());
    shot(&mut h, "8_沿用AB");
    click(&mut h, "清除，重新設定");
    assert!(h.state().set.a_raw.is_none() && !h.state().dialog_open());
    drop(h);
    let _ = std::fs::remove_dir_all(&d);
}

#[test]
fn stop_button_esc_and_space() {
    let d = dir("stop");
    let mut h = open(&d);
    connect(&mut h);
    set_ab(&mut h);
    h.state_mut().kind = Kind::Cycle;
    h.state_mut().set.test.cycles = 100_000;
    click(&mut h, "自動測試");
    for how in 0..3 {
        click(&mut h, "開始測試");
        assert!(h.state().dialog_open(), "很長的測試要先確認");
        if how == 0 {
            shot(&mut h, "10_長測試確認");
        }
        click(&mut h, "還是要開始");
        wait(&mut h, "開始", |a| a.last_run().is_some_and(|r| r.rows.len() > 3 && r.ended.is_none()));
        if how == 1 {
            shot(&mut h, "9_測試中");
        }
        match how {
            0 => click(&mut h, "停止\nEsc / 空白鍵"),
            1 => h.key_press(eframe::egui::Key::Escape),
            _ => h.key_press(eframe::egui::Key::Space),
        }
        wait(&mut h, "停止", |a| a.last_run().is_some_and(|r| r.ended.is_some()) && !a.state().busy);
        assert_eq!(h.state().last_run().unwrap().ended.as_deref(), Some("使用者停止"));
    }
    drop(h);
    let _ = std::fs::remove_dir_all(&d);
}

/// 移動中關閉視窗：要先停馬達、中斷連線、記住位置
#[test]
fn closing_while_moving_stops_first() {
    let d = dir("close");
    let mut h = open(&d);
    connect(&mut h);
    set_ab(&mut h);
    h.state_mut().kind = Kind::Cycle;
    h.state_mut().set.test.cycles = 900;
    click(&mut h, "自動測試");
    click(&mut h, "開始測試");
    wait(&mut h, "開始", |a| a.last_run().is_some_and(|r| r.rows.len() > 3));
    assert!(h.state().state().busy);
    use eframe::egui::{ViewportEvent, ViewportId};
    h.input_mut().viewports.entry(ViewportId::ROOT).or_default().events.push(ViewportEvent::Close);
    h.step();
    assert!(h.state().ctl.is_none(), "關閉時要中斷連線");
    assert_eq!(h.state().last_run().unwrap().ended.as_deref(), Some("使用者停止"));
    assert!(!h.state().dialog_open(), "停止有確認到，不用警告");
    let saved = std::fs::read_to_string(d.join("sim/tester_settings.json")).unwrap();
    assert!(saved.contains(&format!("\"last_raw\": {}", h.state().set.last_raw.unwrap())));
    drop(h);
    let _ = std::fs::remove_dir_all(&d);
}

/// 在欄位打字後直接按移動鍵：要用新的數字，不能用舊的
#[test]
fn typed_value_is_used_immediately() {
    let d = dir("typed");
    let mut h = open(&d);
    connect(&mut h);
    h.state_mut().set.step_mm = 1.0;
    h.run_steps(2);
    let start = mm(&h);
    h.get_by_label("單步距離").click();
    h.run_steps(2);
    h.key_combination_modifiers(eframe::egui::Modifiers::COMMAND, &[eframe::egui::Key::A]);
    h.event(eframe::egui::Event::Text("3".into()));
    h.run_steps(2);
    h.get_by_label("＋ 3 mm").click();
    h.run_steps(3);
    idle(&mut h);
    let moved = mm(&h) - start;
    assert_eq!(h.state().set.step_mm, 3.0);
    assert!((moved - 3.0).abs() < 0.03, "畫面上是 3 mm，實際走 {moved}");
    drop(h);
    let _ = std::fs::remove_dir_all(&d);
}

#[test]
fn unfinished_autotune_is_offered_for_restore() {
    let d = dir("pending");
    let mut h = open(&d);
    h.state_mut().set.gains_before = Some((180, 80));
    h.state_mut().set.gains_pending = true;
    h.run_steps(2);
    click(&mut h, "連線");
    wait(&mut h, "還原對話框", |a| a.dialog_open());
    click(&mut h, "還原");
    wait(&mut h, "還原", |a| a.state().params.get(&5) == Some(&180) && !a.set.gains_pending);
    drop(h);
    let _ = std::fs::remove_dir_all(&d);
}

/// 照真實時間跑一次（約 2～3 分鐘）：cargo test --release --test ui -- --ignored
#[test]
#[ignore]
fn realtime_session() {
    let d = dir("rt");
    let mut h = open(&d);
    h.state_mut().fast_sim = false;
    click(&mut h, "連線");
    let wait_s = |h: &mut H, s: u64, f: &dyn Fn(&App) -> bool| {
        let t = Instant::now();
        while !f(h.state()) {
            assert!(t.elapsed().as_secs() < s, "太久\n{}", log(h));
            std::thread::sleep(Duration::from_millis(30));
            h.step();
        }
        h.run_steps(2);
    };
    wait_s(&mut h, 20, &|a| a.state().connected && !a.state().params.is_empty());
    click(&mut h, "設 B 在這裡");
    h.state_mut().set.cap_mm = 200.0;
    h.state_mut().set.step_mm = 200.0;
    h.state_mut().set.speed_mm_s = 250.0;
    h.run_steps(2);
    click(&mut h, "＋ 200 mm");
    wait_s(&mut h, 20, &|a| !a.state().busy);
    click(&mut h, "設 A 在這裡");
    click(&mut h, "自動測試");
    h.state_mut().set.test.runs = 2;
    h.run_steps(2);
    click(&mut h, "開始測試");
    wait_s(&mut h, 90, &|a| a.last_run().is_some_and(|r| r.ended.is_some()) && !a.state().busy);
    let v = h.state().last_run().unwrap().verdict();
    println!("{} {}", v.0, v.1);
    click(&mut h, "剛性 Auto-tune");
    click(&mut h, "一鍵 Auto-tune");
    click(&mut h, "開始 Auto-tune");
    let t = Instant::now();
    wait_s(&mut h, 240, &|a| a.last_tune().is_some_and(|t| t.ended.is_some()) && !a.state().busy);
    println!("Auto-tune {:.0} 秒：{:?}", t.elapsed().as_secs_f64(), h.state().last_tune().unwrap().ended);
    assert!(v.0 && h.state().last_tune().unwrap().ok);
    drop(h);
    let _ = std::fs::remove_dir_all(&d);
}

/// 振動檢測：監測、錄基準、換成會尖叫的增益後抓到、輸出圖表
#[test]
fn vibration_tab() {
    let d = dir("vibe");
    let mut h = open(&d);
    h.state_mut().scene = ps100_tester::app::Scene::Squeal;
    h.state_mut().set.vibe.acc_on = true;
    h.run_steps(2);
    connect(&mut h);
    click(&mut h, "振動檢測");
    shot(&mut h, "11_振動_開始前");
    click(&mut h, "手動操作");
    set_ab(&mut h);
    h.state_mut().set.speed_mm_s = 250.0;
    click(&mut h, "振動檢測");
    assert!(!h.state().ears.on(0), "沒有按開始之前不能收音");
    click(&mut h, "錄基準（會移動）");
    assert!(h.state().dialog_open());
    shot(&mut h, "12_錄基準確認");
    click(&mut h, "開始錄");
    wait(&mut h, "錄基準", |a| a.ears.base.lock().unwrap().is_some() && !a.state().busy);
    wait(&mut h, "收音關閉", |a| !a.ears.on(0));

    click(&mut h, "開始監測");
    wait(&mut h, "收音", |a| a.ears.on(0) && a.ears.on(1));
    click(&mut h, "手動操作");
    for b in ["到 B 點", "到 A 點"] {
        click(&mut h, b);
        idle(&mut h);
    }
    let bad = |h: &H| h.state().live.as_ref().unwrap().check.lock().unwrap().flagged();
    assert_eq!(bad(&h), 0, "{}", log(&h));
    h.state_mut().post(ps100_tester::controller::Cmd::SetGains((400, 38), "測試".into()));
    idle(&mut h);
    for b in ["到 B 點", "到 A 點"] {
        click(&mut h, b);
        idle(&mut h);
    }
    assert_eq!(bad(&h), 2, "{}", log(&h));
    assert!(log(&h).contains("偵測到振動"));
    click(&mut h, "振動檢測");
    shot(&mut h, "13_振動_監測中");
    click(&mut h, "輸出檢測圖表");
    assert!(!h.state().dialog_open(), "{}", log(&h));
    let rep = std::fs::read_dir(d.join("sim").join("reports")).unwrap().flatten().map(|e| e.path()).collect::<Vec<_>>();
    let find = |s: &str| rep.iter().find(|p| p.to_string_lossy().ends_with(s)).unwrap_or_else(|| panic!("沒有 {s}：{rep:?}")).clone();
    let c = find("振動監測_圖表");
    for n in ["編碼器.png", "麥克風.png", "加速度計.png", "頻譜數據.csv"] {
        assert!(c.join(n).exists(), "{n}");
    }
    if let Some(o) = std::env::var_os("PS100_SHOTS") {
        std::fs::copy(find("振動監測.html"), Path::new(&o).join("report_live.html")).unwrap();
    }
    click(&mut h, "停止監測");
    wait(&mut h, "收音關閉", |a| !a.ears.on(0) && !a.ears.on(1));
    let rec = std::fs::read_to_string(d.join("sim/參數變更紀錄.csv")).unwrap();
    assert!(rec.contains("振動基準") && rec.contains("加速度計"), "{rec}");

    // Auto-tune 的報告和表格
    h.state_mut().post(ps100_tester::controller::Cmd::SetGains((200, 75), "測試".into()));
    idle(&mut h);
    click(&mut h, "剛性 Auto-tune");
    click(&mut h, "一鍵 Auto-tune");
    click(&mut h, "開始 Auto-tune");
    wait(&mut h, "Auto-tune", |a| a.last_tune().is_some_and(|t| t.ended.is_some()) && !a.state().busy);
    shot(&mut h, "14_AutoTune_聽到尖叫");
    assert!(h.state().last_tune().unwrap().csv.with_extension("html").exists());
    drop(h);
    let _ = std::fs::remove_dir_all(&d);
}
