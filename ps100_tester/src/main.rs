#![windows_subsystem = "windows"]
//! PS100 致動器測試程式
//! 用法：ps100_tester [--sim] [--data 資料夾]
use eframe::egui;
use ps100_tester::app::{App, VERSION};
use std::path::PathBuf;

fn main() -> eframe::Result {
    let mut sim = false;
    // 預設把設定、紀錄、報告放在執行檔旁邊
    let mut data = std::env::current_exe().ok().and_then(|p| p.parent().map(PathBuf::from)).unwrap_or_default();
    let mut args = std::env::args_os().skip(1);
    while let Some(a) = args.next() {
        match a.to_str() {
            Some("--sim") => sim = true,
            Some("--data") => {
                if let Some(d) = args.next() {
                    data = d.into();
                }
            }
            _ => {}
        }
    }
    let crash = data.join("logs").join("crash.txt");
    std::panic::set_hook(Box::new(move |i| {
        use std::io::Write;
        let _ = std::fs::create_dir_all(crash.parent().unwrap_or(&crash));
        if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(&crash) {
            let _ = writeln!(f, "{} {VERSION} {i}\n{}", ps100_tester::util::stamp("%Y-%m-%d %H:%M:%S"), std::backtrace::Backtrace::force_capture());
        }
    }));
    let opt = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1240.0, 860.0]).with_min_inner_size([1000.0, 640.0]),
        centered: true,
        ..Default::default()
    };
    eframe::run_native("PS100 致動器測試程式", opt, Box::new(move |cc| Ok(Box::new(App::new(&cc.egui_ctx, &data, sim)))))
}
