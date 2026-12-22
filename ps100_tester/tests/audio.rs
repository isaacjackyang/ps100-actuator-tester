//! 真的聲音裝置測試（要手動執行）：cargo test --test audio -- --ignored --nocapture
//! 不會打開麥克風：把很小聲的測試音放進「虛擬喇叭」，再用同一段收音程式收回來。
use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use ps100_tester::sensor::*;
use ps100_tester::vibe::measure;
use std::time::Duration;

const DEV: &str = "Steam Streaming Speakers";

#[test]
#[ignore]
fn loopback_tone() {
    for m in list_mics() {
        println!("麥克風：{m}{}", if denoised(&m) { "（有降噪，不適合）" } else { "" });
    }
    let host = cpal::default_host();
    let Some(d) = host.output_devices().unwrap().find(|d| d.description().is_ok_and(|x| x.name().contains(DEV))) else {
        return println!("沒有 {DEV}，跳過");
    };
    let cfg = d.default_output_config().unwrap();
    println!("{cfg:?}");
    let (n, fs) = (cfg.channels() as usize, cfg.sample_rate() as f64);
    let mut i = 0u64;
    let st = d
        .build_output_stream(
            cfg.into(),
            move |b: &mut [f32], _: &_| {
                for f in b.chunks_mut(n) {
                    f.fill((0.02 * (std::f64::consts::TAU * 1000.0 * i as f64 / fs).sin()) as f32);
                    i += 1;
                }
            },
            |e| println!("{e}"),
            None,
        )
        .unwrap();
    st.play().unwrap();
    let s = Sensors::new(VibeSet { mic_dev: format!("loopback:{DEV}"), ..Default::default() }, false, None);
    for round in 0..3 {
        let h = s.hold(); // 連續開關三次都要正常
        assert_eq!(s.wait_ready(3.0, || false), Vec::<String>::new());
        let m = s.mark();
        std::thread::sleep(Duration::from_millis(1200));
        let f = s.since(MIC, m);
        let x = measure(&f, None, 6).unwrap();
        println!("第 {round} 次：{} 段，{:.0} Hz，強度 {:.4}（應為 1000 Hz、0.0141），{:?}", f.len(), x.hz, x.level, s.info(MIC).map(|i| (i.name, i.fs)));
        assert!((x.hz - 1000.0).abs() < 13.0 && f.len() > 15);
        drop(h);
        assert_eq!(s.state(MIC), ChanSt::Off);
    }
    let s = Sensors::new(VibeSet { mic_dev: "不存在的麥克風".into(), acc_on: true, acc_port: "COM250".into(), ..Default::default() }, false, None);
    let _h = s.hold();
    println!("{:?}", s.wait_ready(3.0, || false));
}
