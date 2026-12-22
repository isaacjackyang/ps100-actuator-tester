//! PS100 參數表、警報碼、監看暫存器。依據《PS伺服驅動器簡易調試手冊》第 9～15 頁與實機測試。
use std::collections::BTreeMap;
use std::path::Path;

pub const PA_SPEED_LOOP_KP: u16 = 5;
pub const PA_MODE: u16 = 4;
pub const PA_SPEED_SRC: u16 = 22;
pub const PA_MAX_SPEED: u16 = 23;
pub const PA_SPEED1: u16 = 24;
pub const PA_ACC: u16 = 40;
pub const PA_DEC: u16 = 41;
pub const PA_SERVO_EN: u16 = 53;
pub const PA_ALARM_CLR: u16 = 61;
pub const PA_COUNT: u16 = 128;
/// 監看區起點：+0 轉速、+1/+2 位置（32-bit，低字在前）
pub const MON_BASE: u16 = 0x1000;
pub const MON_LEN: u16 = 32;

/// 能不能在參數頁修改
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Edit {
    Free,
    /// 可以改，但要特別警告
    Warn(&'static str),
    /// 不開放修改
    Lock(&'static str),
}
use Edit::*;

pub struct Pa {
    pub n: u16,
    pub name: &'static str,
    pub min: i32,
    pub max: i32,
    pub factory: Option<i32>,
    pub note: &'static str,
    pub edit: Edit,
}

const fn p(n: u16, name: &'static str, min: i32, max: i32, factory: i32, note: &'static str) -> Pa {
    Pa { n, name, min, max, factory: Some(factory), note, edit: Free }
}
const fn w(n: u16, name: &'static str, min: i32, max: i32, factory: i32, note: &'static str, edit: Edit) -> Pa {
    Pa { n, name, min, max, factory: Some(factory), note, edit }
}

const REPOWER: &str = "要斷電重開才生效";
const COMM: &str = "改了之後目前的連線設定可能就連不上，要用新設定重新連線（可能要先斷電重開）";
const RUNAWAY: &str = "手冊警告：設錯會導致飛車";
const BUTTON: &str = "由程式的按鈕控制";
const TORQUE: &str = "本程式不支援轉矩模式";

pub const PA_TABLE: &[Pa] = &[
    w(0, "密碼", 0, 9999, 315, "315 使用者、385 型號代碼、811 P2 組", Lock("密碼不從這裡改")),
    Pa { n: 1, name: "型號代碼", min: 0, max: 0, factory: None, note: "", edit: Lock("唯讀") },
    Pa { n: 2, name: "軟體版本", min: 0, max: 0, factory: None, note: "", edit: Lock("唯讀") },
    Pa { n: 3, name: "初始顯示狀態", min: 0, max: 0, factory: None, note: "手冊沒有範圍", edit: Lock("手冊沒有範圍") },
    w(4, "控制方式", 0, 6, 0, "0 位置、1 速度、2 轉矩、3 位置/速度、4 位置/轉矩、5 速度/轉矩、6 編碼器調零", Warn(REPOWER)),
    p(5, "速度比例增益", 5, 2000, 150, "Hz；剛性調整，越大越硬"),
    p(6, "速度積分常數", 1, 1000, 75, "ms；剛性調整，越小越硬"),
    p(7, "轉矩濾波器", 20, 500, 100, "%"),
    p(8, "速度檢測濾波器", 20, 500, 100, "%"),
    p(9, "位置比例增益", 1, 1000, 80, "剛性調整；只用於位置模式"),
    p(11, "一圈指令脈波數", 0, 30000, 10000, "0 = 改用 PA12/PA13 計算"),
    p(12, "電子齒輪比分子", 0, 32767, 0, ""),
    p(13, "電子齒輪比分母", 1, 32767, 10000, ""),
    p(14, "脈波形式", 0, 3, 0, "0 脈波+方向、1 CCW/CW、2 AB 相、3 內部位置輸入"),
    p(15, "指令脈波方向取反", 0, 1, 0, "脈波控制用"),
    p(16, "定位完成範圍", 0, 30000, 130, "脈波"),
    p(17, "位置超差檢測範圍", 0, 30000, 6000, "×100 脈波"),
    p(18, "位置超差錯誤無效", 0, 1, 0, "0 有效、1 無效"),
    p(19, "位置指令平滑濾波", 0, 1000, 100, "×0.1 ms；負載慣量大可增加"),
    p(20, "驅動禁止輸入無效", 0, 1, 1, "0 CCW/CW 禁止有效、1 無效"),
    p(21, "JOG 速度", 0, 6000, 100, "r/min"),
    w(22, "速度指令來源", 0, 5, 0, "0 類比、1 內部/485、3 按鍵點動、4 按鍵連續", Warn("本程式需要 PA22 = 1 才能移動")),
    p(23, "最高速度限制", 0, 6000, 5000, "r/min"),
    w(24, "內部速度 1（速度命令）", -6000, 6000, 100, "r/min", Lock("這是 485 速度命令，寫了馬達就會轉")),
    p(25, "內部速度 2", -6000, 6000, 500, "r/min"),
    p(26, "內部速度 3", -6000, 6000, 1000, "r/min"),
    p(27, "內部速度 4", -6000, 6000, 2000, "r/min"),
    p(28, "到達速度", 0, 3000, 3000, "r/min"),
    p(29, "類比轉矩指令增益", 10, 100, 30, "0.1 V/100%"),
    p(30, "使用者轉矩過載警報值", 1, 300, 300, "% 額定轉矩"),
    p(31, "轉矩過載檢測時間", 0, 32767, 0, "ms；0 = 不檢測"),
    w(32, "轉矩指令來源", 0, 1, 0, "0 類比、1 內部", Lock(TORQUE)),
    p(33, "轉矩指令方向取反", 0, 1, 0, ""),
    p(34, "內部 CCW 轉矩限制", 0, 300, 300, "% 額定轉矩"),
    p(35, "內部 CW 轉矩限制", -300, 0, -300, "% 額定轉矩"),
    p(36, "外部 CCW 轉矩限制", 0, 300, 100, "% 額定轉矩"),
    p(37, "外部 CW 轉矩限制", -300, 0, -100, "% 額定轉矩"),
    Pa { n: 38, name: "溫度警報值", min: 200, max: 1350, factory: None, note: "手冊沒有出廠值", edit: Lock("保護用，不開放") },
    p(39, "類比轉矩零偏補償", -2000, 2000, 0, ""),
    p(40, "加速時間常數", 1, 10000, 100, "ms，0→1000 r/min"),
    p(41, "減速時間常數", 1, 10000, 100, "ms，1000→0 r/min"),
    p(42, "S 型加減速時間", 0, 1000, 0, "ms；本程式的定位模型假設是 0"),
    p(43, "類比速度增益", 10, 3000, 300, "r/min/V"),
    p(44, "類比速度方向取反", 0, 1, 0, "類比輸入用"),
    p(45, "類比速度零偏補償", -5000, 5000, 0, ""),
    p(46, "類比速度濾波", 1, 1000, 300, "Hz"),
    p(47, "停止時煞車動作設定", 0, 200, 0, "×10 ms"),
    p(48, "運轉時煞車動作設定", 0, 200, 50, "×10 ms"),
    p(49, "運轉時煞車動作速度", 0, 3000, 100, "r/min"),
    p(50, "轉矩模式速度限制", 0, 5000, 3000, "r/min"),
    w(53, "伺服強制使能", 0, 1, 0, "0 外部 DI1、1 強制使能", Lock(BUTTON)),
    p(54, "伺服使能延時關閉", 0, 30000, 0, "ms"),
    p(55, "輸入端子有效電平", 0, 1111, 0, "DI4 DI3 DI2 DI1"),
    p(57, "輸出端子有效電平", 0, 1111, 0, "DO4 DO3 DO2 DO1"),
    p(58, "輸入端子去抖動", 1, 20, 2, "ms"),
    p(59, "指令脈波有效沿", 0, 1, 0, "0 上升、1 下降"),
    w(60, "軟復位", 0, 1, 0, "0 無效、1 有效", Lock("沒有實測過，不開放")),
    w(61, "系統警報清除", 0, 1, 0, "1 = 清除", Lock(BUTTON)),
    w(62, "編碼器選擇", 4, 5, 4, "4 單圈絕對、5 多圈絕對", Lock("設錯馬達無法運轉")),
    p(63, "負載慣量百分比", 1, 500, 100, "(負載+馬達)/馬達"),
    w(64, "內部轉矩 1（轉矩命令）", -300, 300, 0, "%", Lock(TORQUE)),
    w(65, "內部轉矩 2", -300, 300, 0, "%", Lock(TORQUE)),
    w(66, "內部轉矩 3", -300, 300, 0, "%", Lock(TORQUE)),
    w(67, "內部轉矩 4", -300, 300, 0, "%", Lock(TORQUE)),
    w(71, "Modbus 站號", 1, 254, 1, "", Warn(COMM)),
    w(72, "Modbus 鮑率", 48, 1152, 96, "×100；96 = 9600、1152 = 115200", Warn(COMM)),
    w(73, "Modbus 格式", 0, 3, 0, "0 8N2、1 8E1、2 8O1、3 8N1", Warn(COMM)),
    p(74, "通訊錯誤處置", 0, 1, 0, "0 繼續運轉、1 警報並停止"),
    p(75, "零速檢測點", 0, 1000, 10, "r/min"),
    p(76, "速度一致設定值", 0, 1000, 10, "r/min"),
    p(77, "電子齒輪比第二分子", 0, 32767, 0, ""),
    p(78, "電子齒輪比第三分子", 0, 32767, 0, ""),
    p(79, "電子齒輪比第四分子", 0, 32767, 0, ""),
    p(80, "方向信號有效電平", 0, 1, 0, "0 高電平正方向"),
    p(81, "指令脈波信號濾波", 0, 15, 4, ""),
    p(82, "指令方向信號濾波", 0, 15, 4, ""),
    p(83, "方向禁止方式", 0, 1, 0, "0 轉矩限為 0、1 禁止脈波輸入"),
    p(84, "定位完成回差", 0, 32767, 65, "脈波"),
    p(85, "定位接近範圍", 0, 32767, 6500, "脈波"),
    p(86, "定位接近回差", 0, 32767, 650, "脈波"),
    p(87, "到達速度回差", 0, 5000, 30, "r/min"),
    p(88, "到達速度極性", 0, 1, 0, ""),
    p(89, "到達轉矩", -300, 300, 100, "%"),
    p(90, "到達轉矩回差", 0, 300, 5, "%"),
    p(91, "到達轉矩極性", 0, 1, 0, ""),
    p(92, "零速檢測回差", 0, 1000, 5, "r/min"),
    w(95, "馬達編碼器解析度", 10, 32, 17, "", Lock(RUNAWAY)),
    w(96, "馬達極對數", 1, 360, 5, "", Lock(RUNAWAY)),
    w(97, "馬達零位偏置角", 0, 3600, 180, "由馬達決定", Lock(RUNAWAY)),
    p(99, "煞車最大占空比", 5, 90, 50, "%"),
    p(100, "位置環濾波選擇", 0, 1, 0, "0 移動平均、1 指數平滑"),
    p(101, "位置環前饋增益", 0, 100, 0, "只用於位置模式"),
    p(102, "位置環前饋濾波", 20, 500, 100, ""),
];

pub fn info(n: u16) -> Option<&'static Pa> {
    PA_TABLE.iter().find(|q| q.n == n)
}

pub fn label(n: u16) -> String {
    match info(n) {
        Some(q) => format!("PA{n} {}", q.name),
        None => format!("PA{n}"),
    }
}

/// 檢查能不能寫，不能就回傳原因
pub fn check_write(n: u16, v: i32) -> Result<(), String> {
    let q = info(n).ok_or_else(|| format!("PA{n} 手冊沒有列，不開放修改"))?;
    if let Lock(why) = q.edit {
        return Err(format!("{} 不開放修改：{why}", label(n)));
    }
    if v < q.min || v > q.max {
        return Err(format!("{} 的範圍是 {}～{}", label(n), q.min, q.max));
    }
    Ok(())
}

/// 運轉中本來就會變的，不列入變更紀錄
pub fn is_runtime(n: u16) -> bool {
    n == PA_SPEED1 || n == PA_ALARM_CLR
}

pub fn monitor_label(off: u16) -> &'static str {
    match off {
        0x00 => "轉速 r/min（已驗證）",
        0x01 => "位置 低字（已驗證）",
        0x02 => "位置 高字（已驗證）",
        0x07 => "負載/電流？（未驗證）",
        0x08 => "運轉中？（未驗證）",
        0x0D => "單圈角度 低字？（未驗證）",
        0x0E => "單圈角度 高字？（未驗證）",
        0x10 => "溫度？（未驗證）",
        0x12 => "母線電壓 V？（未驗證）",
        _ => "",
    }
}

pub const ALARMS: &[(u8, &str, &str)] = &[
    (1, "超速", "馬達速度超過設定值"),
    (2, "主電路過壓", "主電路電源電壓過高"),
    (3, "主電路欠壓", "主電路電源電壓過低"),
    (4, "位置超差", "位置偏差計數器的數值超過設定值"),
    (5, "驅動器過熱", "驅動器溫度過高"),
    (6, "速度放大器飽和", "速度調節長時間飽和（常見於撞到端點、卡住）"),
    (7, "驅動禁止異常", "CCW/CW 驅動禁止輸入都 OFF"),
    (8, "位置偏差計數器溢出", "位置偏差計數值的絕對值過大"),
    (11, "IPM 模組故障", "IPM 智慧模組故障"),
    (13, "驅動器過負載", "驅動器及馬達過負載（瞬時過熱）"),
    (14, "制動故障", "制動電路故障"),
    (18, "繼電器開關故障", "繼電器實際狀態和控制狀態不一致"),
    (19, "抱閘延時錯誤", "抱閘未打開時有脈波輸入"),
    (20, "EEPROM 錯誤", "EEPROM 錯誤"),
    (21, "FPGA 模組故障", "FPGA 模組功能異常"),
    (23, "電流採集電路故障", "電流採集電路故障"),
    (29, "使用者轉矩過載", "負載超過 PA30 且持續 PA31 的時間"),
    (38, "讀寫編碼器 EEPROM 失敗", "編碼器線沒接好或編碼器介面電路故障"),
    (39, "資料 CRC 校驗錯誤", "編碼器尚未寫入資料"),
    (40, "不支援機型", "驅動器不支援此馬達型號"),
    (41, "需要切換馬達型號", "目前馬達和驅動器已選的型號不一致"),
    (42, "AC 輸入電壓過低", "AC 輸入電壓過低"),
    (47, "上電時主電路電壓過高", "上電時主電路電壓過高"),
    (50, "編碼器通訊故障", "驅動器和編碼器未建立通訊"),
    (51, "編碼器通訊異常", "編碼器建立通訊後中斷"),
    (52, "編碼器電池電壓不足", "資訊未丟失，但需盡快更換電池"),
    (53, "編碼器電池電壓錯誤", "儲存資訊已發生錯誤，需復位編碼器"),
    (54, "編碼器錯誤", "非電池類警報，需重新復位編碼器"),
    (55, "CRC 校驗連續 3 次出錯", "編碼器資料 CRC 連續 3 次錯誤"),
    (56, "MODBUS 幀過長", "收到的 MODBUS 幀過長"),
    (57, "MODBUS 通訊格式異常", "通訊參數不當，或位址/數值不正確"),
    (58, "單圈位置值錯誤", "單圈位置偏移值超出編碼器解析度"),
    (59, "編碼器上報 CF 錯誤", "編碼器連續上報 CF 域錯誤，需復位編碼器"),
];

pub type PaMap = BTreeMap<u16, i32>;

/// 讀參數檔（param,value；param 寫成 PA-n）
pub fn load_csv(path: &Path) -> Option<PaMap> {
    let text = std::fs::read_to_string(path).ok()?;
    let mut out = PaMap::new();
    for line in text.trim_start_matches('\u{feff}').lines() {
        let mut it = line.split(',');
        let (Some(name), Some(v)) = (it.next(), it.next()) else { continue };
        let name = name.trim().to_ascii_uppercase();
        let Some(num) = name.strip_prefix("PA").map(|s| s.trim_start_matches('-')) else { continue };
        if let (Ok(n), Ok(v)) = (num.parse(), v.trim().parse()) {
            out.insert(n, v);
        }
    }
    (!out.is_empty()).then_some(out)
}

pub fn save_csv(path: &Path, m: &PaMap) -> std::io::Result<()> {
    let mut s = String::from("param,value\r\n");
    for (n, v) in m {
        s += &format!("PA-{n},{v}\r\n");
    }
    crate::util::write_atomic(path, s.as_bytes())
}

/// 兩份參數的差異：(編號, 舊, 新)
pub fn diff(old: &PaMap, new: &PaMap) -> Vec<(u16, i32, i32)> {
    new.iter()
        .filter_map(|(n, v)| old.get(n).filter(|o| *o != v && !is_runtime(*n)).map(|o| (*n, *o, *v)))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_is_sane() {
        for w in PA_TABLE.windows(2) {
            assert!(w[0].n < w[1].n, "PA{} 順序錯", w[1].n);
        }
        for q in PA_TABLE {
            if let (Some(f), false) = (q.factory, matches!(q.edit, Lock(_))) {
                assert!(q.min <= f && f <= q.max, "PA{} 出廠值超出範圍", q.n);
            }
        }
    }

    #[test]
    fn dangerous_ones_are_locked() {
        for n in [0, 1, 2, 24, 53, 60, 61, 62, 64, 95, 96, 97, 98, 110] {
            assert!(check_write(n, 1).is_err(), "PA{n} 應該鎖住");
        }
        assert!(check_write(40, 50).is_ok() && check_write(40, 0).is_err() && check_write(35, -100).is_ok());
    }
}
