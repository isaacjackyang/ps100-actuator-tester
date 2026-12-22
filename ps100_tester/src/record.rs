//! 參數變更紀錄（CSV，和 Python 版同一個檔）與操作紀錄。
use crate::util::{append_csv, csv_row, stamp, Lock};
use std::path::{Path, PathBuf};
use std::sync::Mutex;

pub const RECORD_FILE: &str = "參數變更紀錄.csv";
const HEADER: &str = "時間,類別,項目,舊值,新值,說明";

pub struct Change {
    pub kind: &'static str,
    pub item: String,
    pub old: String,
    pub new: String,
    pub note: String,
}

pub fn change(kind: &'static str, item: impl Into<String>, old: impl ToString, new: impl ToString, note: impl Into<String>) -> Change {
    Change { kind, item: item.into(), old: old.to_string(), new: new.to_string(), note: note.into() }
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Level {
    Info,
    Warn,
    Error,
}

impl Level {
    pub fn tag(self) -> &'static str {
        match self {
            Level::Info => "info",
            Level::Warn => "warn",
            Level::Error => "error",
        }
    }
}

#[derive(Clone)]
pub struct LogLine {
    pub time: String,
    pub level: Level,
    pub text: String,
}

/// 操作紀錄 + 參數變更紀錄。介面和背景執行緒共用
pub struct Journal {
    pub dir: PathBuf,
    lines: Mutex<Vec<LogLine>>,
    pending: Mutex<String>,
}

impl Journal {
    pub fn new(dir: &Path) -> Self {
        Journal { dir: dir.to_path_buf(), lines: Mutex::default(), pending: Mutex::default() }
    }
    pub fn logs_dir(&self) -> PathBuf {
        self.dir.join("logs")
    }
    pub fn record_path(&self) -> PathBuf {
        self.dir.join(RECORD_FILE)
    }

    pub fn log(&self, level: Level, text: impl Into<String>) {
        use std::io::Write;
        let text = text.into();
        let p = self.logs_dir().join(stamp("log_%Y%m%d.txt"));
        let _ = std::fs::create_dir_all(self.logs_dir());
        if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(p) {
            let _ = writeln!(f, "{}  [{}] {}", stamp("%Y-%m-%d %H:%M:%S"), level.tag(), text);
        }
        let mut l = self.lines.lk();
        l.push(LogLine { time: stamp("%H:%M:%S"), level, text });
        if l.len() > 3000 {
            l.drain(..1000);
        }
    }
    pub fn info(&self, t: impl Into<String>) {
        self.log(Level::Info, t)
    }
    pub fn warn(&self, t: impl Into<String>) {
        self.log(Level::Warn, t)
    }
    pub fn error(&self, t: impl Into<String>) {
        self.log(Level::Error, t)
    }
    pub fn with_lines<R>(&self, f: impl FnOnce(&[LogLine]) -> R) -> R {
        f(&self.lines.lk())
    }

    /// 寫進參數變更紀錄。檔案被 Excel 開著寫不進去時先留著，下次再補寫
    pub fn record(&self, rows: &[Change]) {
        let t = stamp("%Y-%m-%d %H:%M:%S");
        let mut p = self.pending.lk();
        for r in rows {
            *p += &csv_row(&[t.as_str(), r.kind, &r.item, &r.old, &r.new, &r.note]);
        }
        if p.is_empty() {
            return;
        }
        match append_csv(&self.record_path(), HEADER, &p) {
            Ok(()) => p.clear(),
            Err(e) => {
                drop(p);
                self.warn(format!("參數變更紀錄寫不進去（{RECORD_FILE} 是不是被 Excel 開著？），下次再補寫：{e}"));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn record_appends_same_format() {
        let d = std::env::temp_dir().join(format!("ps100_rec_{}", std::process::id()));
        let j = Journal::new(&d);
        j.record(&[change("驅動器", "PA5 速度比例增益", 200, 300, "測試，有逗號")]);
        j.record(&[change("驅動器", "PA5, x", 300, 200, "")]);
        let s = std::fs::read_to_string(j.record_path()).unwrap();
        assert!(s.starts_with("\u{feff}時間,類別,項目,舊值,新值,說明\r\n"));
        assert_eq!(s.lines().count(), 3);
        assert!(s.contains("驅動器,PA5 速度比例增益,200,300,測試，有逗號\r\n") && s.contains("\"PA5, x\",300,200,\r\n"));
        let _ = std::fs::remove_dir_all(&d);
    }
}
