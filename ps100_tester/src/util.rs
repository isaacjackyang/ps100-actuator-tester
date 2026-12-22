//! 小工具：檔案、時間、數字格式。
use std::io::Write;
use std::path::Path;
use std::sync::{Mutex, MutexGuard};

/// 上鎖；就算別的執行緒曾經在鎖裡出錯也照樣拿得到（停止功能不能因此失效）
pub trait Lock<T> {
    fn lk(&self) -> MutexGuard<'_, T>;
}
impl<T> Lock<T> for Mutex<T> {
    fn lk(&self) -> MutexGuard<'_, T> {
        self.lock().unwrap_or_else(|e| e.into_inner())
    }
}

/// 先寫到暫存檔再換名，寫到一半斷電也不會弄壞原檔
pub fn write_atomic(path: &Path, data: &[u8]) -> std::io::Result<()> {
    if let Some(d) = path.parent() {
        std::fs::create_dir_all(d)?;
    }
    let mut name = path.file_name().unwrap_or_default().to_os_string();
    name.push(".tmp");
    let tmp = path.with_file_name(name);
    std::fs::write(&tmp, data)?;
    std::fs::rename(&tmp, path)
}

/// 附加到檔尾；新檔先寫 BOM（Excel 才會用 UTF-8 開）和標題列
pub fn append_csv(path: &Path, header: &str, body: &str) -> std::io::Result<()> {
    if let Some(d) = path.parent() {
        std::fs::create_dir_all(d)?;
    }
    let new = !path.exists();
    let mut f = std::fs::OpenOptions::new().create(true).append(true).open(path)?;
    let mut s = String::new();
    if new {
        s += "\u{feff}";
        s += header;
        s += "\r\n";
    }
    s += body;
    f.write_all(s.as_bytes())
}

pub fn csv_cell(s: &str) -> String {
    if s.contains([',', '"', '\n', '\r']) {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_string()
    }
}

pub fn csv_row<S: AsRef<str>>(cells: &[S]) -> String {
    let v: Vec<_> = cells.iter().map(|c| csv_cell(c.as_ref())).collect();
    v.join(",") + "\r\n"
}

/// 讀 CSV（含引號、欄位內換行）
pub fn parse_csv(text: &str) -> Vec<Vec<String>> {
    let (mut rows, mut row, mut cell, mut q) = (vec![], vec![], String::new(), false);
    let mut it = text.trim_start_matches('\u{feff}').chars().peekable();
    while let Some(c) = it.next() {
        match c {
            '"' if q && it.peek() == Some(&'"') => {
                it.next();
                cell.push('"');
            }
            '"' => q = !q,
            ',' if !q => row.push(std::mem::take(&mut cell)),
            '\n' if !q => {
                row.push(std::mem::take(&mut cell));
                rows.push(std::mem::take(&mut row));
            }
            '\r' if !q => {}
            _ => cell.push(c),
        }
    }
    if !cell.is_empty() || !row.is_empty() {
        row.push(cell);
        rows.push(row);
    }
    rows
}

pub fn stamp(fmt: &str) -> String {
    chrono::Local::now().format(fmt).to_string()
}

/// 數字去掉多餘的 0：10、2.5
pub fn num(v: f64) -> String {
    let s = format!("{v:.4}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".into() } else { s.to_string() }
}

/// 千分位
pub fn commas(v: i64) -> String {
    let s = v.abs().to_string();
    let mut out = String::new();
    for (i, c) in s.chars().enumerate() {
        if i > 0 && (s.len() - i) % 3 == 0 {
            out.push(',');
        }
        out.push(c);
    }
    if v < 0 { format!("-{out}") } else { out }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn formats() {
        assert_eq!((num(10.0), num(2.5), num(-0.0)), ("10".into(), "2.5".into(), "0".into()));
        assert_eq!((commas(-2644044), commas(999)), ("-2,644,044".into(), "999".into()));
        assert_eq!(parse_csv("\u{feff}a,b\r\n\"x,1\",\"c\"\"d\"\r\n"), [["a", "b"], ["x,1", "c\"d"]]);
        assert_eq!(csv_row(&["a,b", "c\"d"]), "\"a,b\",\"c\"\"d\"\r\n");
    }
}
