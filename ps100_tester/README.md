# ps100_tester

PS100 伺服致動器測試程式（RS-485 Modbus RTU，原生 Rust + egui）。功能和修改內容見上一層的 `修改紀錄.md`。

```
cargo build --release                              # 編譯；執行檔在 target\release\ps100_tester.exe，複製到上一層使用
cargo test                                         # 全部測試（用模擬驅動器，不會開序列埠）
cargo test --release --test ui -- --ignored        # 照真實時間跑一次完整流程，約 3 分鐘
cargo run --release --example bench                # 定位時間、誤差的統計
ps100_tester.exe [--sim] [--data 資料夾]            # 預設把設定、紀錄、報告放在執行檔旁邊
```

| 檔案 | 內容 |
|---|---|
| `src/motion.rs` | 定位控制（減速模型、停止預測、修正、保護） |
| `src/autotune.rs` | 一鍵 Auto-tune 剛性 |
| `src/controller.rs` | 背景執行緒：連線、命令、測試、待命監看 |
| `src/vibe.rs` | 振動判斷：頻譜、正常值、門檻、檢測資料 |
| `src/sensor.rs` | 麥克風、加速度計：開關、讀取、格式解析 |
| `src/chart.rs` | 檢測圖表（SVG → HTML、PNG） |
| `src/testrun.rs` | 自動測試項目、統計、CSV／HTML 報告 |
| `src/params.rs` | 參數表、可不可以改、警報代碼 |
| `src/sim.rs` | 模擬驅動器 |
| `src/app/` | 視窗介面 |

加速度計韌體在 `..\accel_firmware\`。其他板子只要每行輸出 `x,y,z`，並且每秒輸出一行 `# fs=取樣率 g=每格幾個g`，程式就讀得懂。

```
cargo test --test audio -- --ignored               # 音訊回放測試，需要 Steam Streaming Speakers 虛擬裝置，不會用到麥克風
```
