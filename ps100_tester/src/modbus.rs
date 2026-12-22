//! Modbus RTU（功能碼 03 讀、06 寫）與序列埠連線。
use crate::clock::Clock;
use std::fmt;
use std::io::{Read, Write};
use std::sync::Arc;
use std::time::Duration;

#[derive(Debug, Clone, PartialEq)]
pub enum LinkError {
    Timeout(usize),
    Crc,
    Exception(u8),
    NoAddress,
    Mismatch(String),
    Port(String),
}

impl fmt::Display for LinkError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            LinkError::Timeout(n) => write!(f, "逾時/無回應（收到 {n} bytes）"),
            LinkError::Crc => write!(f, "CRC 錯誤"),
            LinkError::Exception(c) => {
                let t = match c {
                    1 => "不支援的功能碼",
                    2 => "位址不存在",
                    3 => "資料值不合法",
                    4 => "裝置錯誤",
                    _ => "未知",
                };
                write!(f, "驅動器回報例外碼 {c}：{t}")
            }
            LinkError::NoAddress => write!(f, "位址不存在（驅動器回應 0 筆資料）"),
            LinkError::Mismatch(s) => write!(f, "回應內容不符：{s}"),
            LinkError::Port(s) => write!(f, "序列埠錯誤：{s}"),
        }
    }
}

/// 讀取結果。`t` = 估計驅動器取樣的時刻
pub struct Reply {
    pub vals: Vec<i16>,
    pub t: f64,
}

/// 與驅動器的連線（真實序列埠或模擬器）
pub trait Link: Send {
    fn read(&mut self, addr: u16, count: u16) -> Result<Reply, LinkError>;
    /// 寫一個暫存器，回傳命令「開始送出」的時刻
    fn write(&mut self, addr: u16, value: i16) -> Result<f64, LinkError>;
}

pub fn crc16(data: &[u8]) -> [u8; 2] {
    let mut crc = 0xFFFFu16;
    for &b in data {
        crc ^= b as u16;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xA001 } else { crc >> 1 };
        }
    }
    crc.to_le_bytes()
}

pub fn frame(slave: u8, func: u8, a: u16, b: u16) -> [u8; 8] {
    let (a, b) = (a.to_be_bytes(), b.to_be_bytes());
    let mut f = [slave, func, a[0], a[1], b[0], b[1], 0, 0];
    let c = crc16(&f[..6]);
    f[6..].copy_from_slice(&c);
    f
}

/// 回應收完了嗎？（正常回應 `want` bytes；例外與「0 筆資料」只有 5 bytes）
fn complete(r: &[u8], want: usize) -> bool {
    r.len() >= want || (r.len() >= 5 && (r[1] & 0x80 != 0 || (r[1] == 3 && r[2] == 0)))
}

/// 檢查回應：長度、CRC、站號、功能碼、例外碼
pub fn check(r: &[u8], slave: u8, func: u8, want: usize) -> Result<(), LinkError> {
    if r.len() < 5 {
        return Err(LinkError::Timeout(r.len()));
    }
    let short = r[1] & 0x80 != 0 || (r[1] == 3 && r[2] == 0);
    let n = if short { 5 } else { want };
    if r.len() < n {
        return Err(LinkError::Timeout(r.len()));
    }
    if crc16(&r[..n - 2]) != r[n - 2..n] {
        return Err(LinkError::Crc);
    }
    if r[0] != slave || r[1] & 0x7F != func {
        return Err(LinkError::Mismatch(format!("{r:02X?}")));
    }
    if r[1] & 0x80 != 0 {
        return Err(LinkError::Exception(r[2]));
    }
    if short {
        return Err(LinkError::NoAddress);
    }
    if func == 3 && r[2] as usize != want - 5 {
        return Err(LinkError::Mismatch(format!("{r:02X?}")));
    }
    Ok(())
}

/// 通訊格式代號 → (資料位元, 同位, 停止位元)。順序和 PA73 相同
pub const FORMATS: [&str; 4] = ["8N2", "8E1", "8O1", "8N1"];
pub const BAUDS: [u32; 6] = [4800, 9600, 19200, 38400, 57600, 115200];
/// 等回應的時間（從理論上該收完算起）。實機正常約 3 ms；太長的話，命令掉一次馬達就多衝一段
pub const COMM_TIMEOUT: f64 = 0.06;

pub fn bits_per_char(fmt: &str) -> f64 {
    if fmt == "8N1" {
        10.0
    } else {
        11.0
    }
}

pub struct SerialLink {
    port: Box<dyn serialport::SerialPort>,
    clock: Arc<dyn Clock>,
    slave: u8,
    char_s: f64,
    gap: f64,
    t_last: f64,
}

impl SerialLink {
    pub fn open(name: &str, baud: u32, fmt: &str, slave: u8, clock: Arc<dyn Clock>) -> Result<Self, LinkError> {
        use serialport::{ClearBuffer, DataBits, Parity, StopBits};
        let (parity, stop) = match fmt {
            "8N2" => (Parity::None, StopBits::Two),
            "8E1" => (Parity::Even, StopBits::One),
            "8O1" => (Parity::Odd, StopBits::One),
            "8N1" => (Parity::None, StopBits::One),
            _ => return Err(LinkError::Port(format!("不認得的通訊格式 {fmt}"))),
        };
        let port = serialport::new(name, baud)
            .data_bits(DataBits::Eight)
            .parity(parity)
            .stop_bits(stop)
            .timeout(Duration::from_millis(20))
            .open()
            .map_err(|e| LinkError::Port(format!("{name}：{e}")))?;
        let _ = port.clear(ClearBuffer::All);
        let char_s = bits_per_char(fmt) / baud as f64;
        Ok(SerialLink { port, slave, char_s, gap: (3.5 * char_s).max(0.004), t_last: clock.now(), clock })
    }

    /// 送出一個請求並收回應，回傳 (回應, 開始送的時刻, 收完的時刻)
    fn xfer(&mut self, req: &[u8; 8], want: usize) -> Result<(Vec<u8>, f64, f64), LinkError> {
        let io = |e: &dyn fmt::Display| LinkError::Port(e.to_string());
        // 幀間隔：只補足距離上次通訊還不夠的部分
        let wait = self.t_last + self.gap - self.clock.now();
        self.clock.sleep(wait);
        self.port.clear(serialport::ClearBuffer::Input).map_err(|e| io(&e))?;
        let t_tx = self.clock.now();
        self.t_last = t_tx + 8.0 * self.char_s;
        self.port.write_all(req).map_err(|e| io(&e))?;
        let deadline = t_tx + 8.0 * self.char_s + want as f64 * self.char_s + COMM_TIMEOUT;
        let mut r = Vec::with_capacity(want);
        let mut buf = [0u8; 256];
        while !complete(&r, want) {
            match self.port.read(&mut buf) {
                Ok(n) => r.extend_from_slice(&buf[..n]),
                Err(e) if e.kind() == std::io::ErrorKind::TimedOut || e.kind() == std::io::ErrorKind::Interrupted => {}
                Err(e) => return Err(io(&e)),
            }
            if self.clock.now() > deadline {
                break;
            }
        }
        self.t_last = self.clock.now();
        check(&r, self.slave, req[1], want)?;
        Ok((r, t_tx, self.t_last))
    }
}

impl Link for SerialLink {
    fn read(&mut self, addr: u16, count: u16) -> Result<Reply, LinkError> {
        let want = 5 + 2 * count as usize;
        let (r, t_tx, t_done) = self.xfer(&frame(self.slave, 3, addr, count), want)?;
        let vals = r[3..3 + 2 * count as usize].chunks(2).map(|c| i16::from_be_bytes([c[0], c[1]])).collect();
        // 取樣時刻 ≈ 請求收完之後、回應開始之前
        let tx = 8.0 * self.char_s;
        let idle = (t_done - t_tx - tx - want as f64 * self.char_s).max(0.0);
        Ok(Reply { vals, t: t_tx + tx + 0.5 * idle })
    }

    fn write(&mut self, addr: u16, value: i16) -> Result<f64, LinkError> {
        let req = frame(self.slave, 6, addr, value as u16);
        let (r, t_tx, _) = self.xfer(&req, 8)?;
        if r[..8] != req {
            return Err(LinkError::Mismatch(format!("寫入回應 {r:02X?}")));
        }
        Ok(t_tx)
    }
}

pub fn list_ports() -> Vec<(String, String)> {
    let mut v: Vec<_> = serialport::available_ports()
        .unwrap_or_default()
        .into_iter()
        .map(|p| {
            let d = match p.port_type {
                serialport::SerialPortType::UsbPort(u) => u.product.unwrap_or_else(|| "USB".into()),
                serialport::SerialPortType::BluetoothPort => "藍牙".into(),
                _ => String::new(),
            };
            (p.port_name, d)
        })
        .collect();
    v.sort_by_key(|(n, _)| (n.len(), n.clone()));
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_known_vector() {
        // 01 03 00 00 00 0A → C5 CD（Modbus 規格常見範例）
        assert_eq!(crc16(&[1, 3, 0, 0, 0, 0x0A]), [0xC5, 0xCD]);
        assert_eq!(frame(1, 3, 0, 10), [1, 3, 0, 0, 0, 0x0A, 0xC5, 0xCD]);
    }

    fn with_crc(mut v: Vec<u8>) -> Vec<u8> {
        let c = crc16(&v);
        v.extend_from_slice(&c);
        v
    }

    #[test]
    fn replies() {
        let ok = with_crc(vec![1, 3, 4, 0, 1, 0xFF, 0xFE]);
        assert!(complete(&ok, 9) && check(&ok, 1, 3, 9).is_ok());
        assert_eq!(check(&with_crc(vec![1, 0x83, 2]), 1, 3, 9), Err(LinkError::Exception(2)));
        assert_eq!(check(&with_crc(vec![1, 3, 0]), 1, 3, 9), Err(LinkError::NoAddress));
        assert_eq!(check(&ok[..6], 1, 3, 9), Err(LinkError::Timeout(6)));
        let mut bad = ok.clone();
        bad[4] ^= 1;
        assert_eq!(check(&bad, 1, 3, 9), Err(LinkError::Crc));
        assert!(matches!(check(&ok, 2, 3, 9), Err(LinkError::Mismatch(_))));
    }
}
