# -*- coding: utf-8 -*-
"""
普菲德 PFDE PS100 伺服驅動器 RS-485 (Modbus RTU) 通訊工具

依據《PS伺服驅動器簡易調試手冊》與實機測試 (COM3, 9600, 8N2, 站號 1)：
  - 參數 PA-n 的 Modbus 位址 = n（手冊：PA24 = 0x0018、PA50 = 0x0032、PA64 = 0x0040）
  - 功能碼 03 讀、06 寫
  - PA71 站號 (1-254)、PA72 鮑率 (×100，96 = 9600)、PA73 格式 (0=8N2 1=8E1 2=8O1 3=8N1)
  - RJ45 (CN3/CN4)：4 = RS485-、5 = RS485+、7 = GND
  - PA4 控制方式：0 位置、1 速度、2 轉矩
  - PA53 伺服使能：0 外部 (DI1)、1 內部強制使能 (= 伺服 ON)
  - 485 速度模式：PA4=1、PA22=1、PA53=1，寫 PA24 (內部速度1, -6000~6000 r/min)
  - 485 轉矩模式：PA4=2、PA32=1、PA53=1，寫 PA64 (內部轉矩1, -300~300 %)，PA50 = 轉矩模式速度限制
  - PA40/PA41 加/減速時間 (ms，0→1000 r/min)，PA23 最高速度，PA61 = 1 清除警報
  - 改 PA4 (控制方式) 後要「斷電重開」才生效；通訊寫入的參數會存進 EEPROM（重開後仍保留）
  - 監看 (實測)：0x1000 = 實際轉速 r/min；0x1001(低)+0x1002(高) = 32-bit 回授位置，131072 counts/圈

用法（--port 預設 COM3）：
  python ps100_modbus.py status                 讀目前模式/使能/命令
  python ps100_modbus.py monitor                即時監看轉速、位置 (--raw 看全部原始值)
  python ps100_modbus.py read 0 10              讀 PA0 起 10 個
  python ps100_modbus.py speed-mode --yes       切到 485 速度模式 (先把速度設 0)
  python ps100_modbus.py servo on --yes         伺服 ON (PA53=1)
  python ps100_modbus.py speed 300 --yes        以 300 r/min 轉 (負值反轉)
  python ps100_modbus.py stop                   速度/轉矩命令歸 0
  python ps100_modbus.py servo off              伺服 OFF (PA53=0，改回外部 DI1 使能)
  python ps100_modbus.py torque-mode --yes      切到 485 轉矩模式
  python ps100_modbus.py torque 20 --yes        轉矩 20 %
  python ps100_modbus.py alarm-clear            清除警報 (PA61=1)
  python ps100_modbus.py write 40 500 --yes     寫任意參數 (PA40 = 500)
共同選項：--port COM3 --baud 9600 --format 8N2 --id 1
"""
import argparse
import struct
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("缺少 pyserial，請先執行：python -m pip install pyserial")

# ---------------- 參數位址 ----------------
PA_MODE = 4            # 控制方式 0 位置 1 速度 2 轉矩
PA_SPEED_SRC = 22      # 速度指令來源 (485 速度模式 = 1)
PA_MAX_SPEED = 23      # 最高速度限制 r/min
PA_SPEED1 = 24         # 內部速度1 (0x0018)
PA_TORQUE_SRC = 32     # 轉矩指令來源 (485 轉矩模式 = 1)
PA_ACC = 40            # 加速時間 ms
PA_DEC = 41            # 減速時間 ms
PA_TQ_SPEED_LIM = 50   # 轉矩模式速度限制 (0x0032)
PA_SERVO_EN = 53       # 0 外部使能 1 內部強制使能
PA_ALARM_CLR = 61      # 1 = 清除警報
PA_TORQUE1 = 64        # 內部轉矩1 % (0x0040)
PA_COMM_ERR = 74       # 通訊錯誤處置 0 繼續 1 報警停止
MONITOR_BASE, MONITOR_LEN = 0x1000, 32   # 監看區 (手冊未公開，以下由實機試轉判讀)
MON_SPEED = 0x1000      # 實際轉速 r/min（已驗證：0→100→0）
MON_POS = 0x1001        # 回授位置 32-bit，低字在前（已驗證：5 圈 ≈ 690600 counts）
MON_LOAD = 0x1007       # 負載/電流？（運轉時 0→4，未驗證）
MON_RUNNING = 0x1008    # 運轉中旗標？（未驗證）
MON_ANGLE = 0x100D      # 單圈絕對角度 32-bit 0~131071？（未驗證）
MON_BUS_V = 0x1012      # 母線電壓 V？（未驗證，230VAC 時約 320）
COUNTS_PER_REV = 131072  # 17-bit 編碼器 (PA95=17)
MON_LABELS = {0x00: "轉速rpm", 0x01: "位置L", 0x02: "位置H", 0x07: "負載?", 0x08: "運轉?",
              0x0D: "角度L?", 0x0E: "角度H?", 0x10: "溫度?", 0x12: "母線V?"}

MODE_NAME = {0: "位置", 1: "速度", 2: "轉矩", 3: "位置/速度混合", 4: "位置/轉矩混合",
             5: "速度/轉矩混合", 6: "編碼器調零"}

ALARMS = {
    1: "超速", 2: "主電路過壓", 3: "主電路欠壓", 4: "位置超差", 5: "驅動器過熱",
    6: "速度放大器飽和", 7: "驅動禁止異常", 8: "位置偏差計數器溢出", 11: "IPM 模組故障",
    13: "驅動器過負載", 14: "制動故障", 18: "繼電器開關故障", 19: "抱閘延時錯誤",
    20: "EEPROM 錯誤", 21: "FPGA 模組故障", 23: "電流採集電路故障", 29: "用戶轉矩過載",
    38: "讀寫編碼器 EEPROM 失敗", 39: "數據 CRC 校驗錯誤", 40: "不支持機型",
    41: "需要切換電機型號", 42: "AC 輸入電壓過低", 47: "上電時主電路電壓過高",
    50: "編碼器通信故障", 51: "編碼器通信異常", 52: "編碼器電池電壓不足",
    53: "編碼器電池電壓錯誤", 54: "編碼器錯誤", 55: "CRC 校驗連續 3 次出錯",
    56: "MODBUS 幀過長", 57: "MODBUS 通訊格式異常", 58: "單圈位置值錯誤", 59: "編碼器上報 CF 錯誤",
}


# ---------------- Modbus RTU ----------------
def crc16(data: bytes) -> bytes:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return struct.pack("<H", crc)


class ModbusError(Exception):
    pass


EXCEPTION_TEXT = {1: "不支援的功能碼", 2: "位址不存在", 3: "資料值不合法", 4: "裝置錯誤"}


class PS100:
    """可在自己的程式中 import 使用：
        from ps100_modbus import PS100
        d = PS100("COM3")
        d.speed_mode(); d.servo(True); d.set_speed(300); ...; d.stop(); d.servo(False); d.close()
    """

    def __init__(self, port="COM3", baud=9600, fmt="8N2", slave=1, timeout=0.3):
        parity = {"N": serial.PARITY_NONE, "E": serial.PARITY_EVEN, "O": serial.PARITY_ODD}[fmt[1].upper()]
        stopbits = {"1": serial.STOPBITS_ONE, "2": serial.STOPBITS_TWO}[fmt[2]]
        self.ser = serial.Serial(port, baud, bytesize=int(fmt[0]), parity=parity,
                                 stopbits=stopbits, timeout=timeout)
        self.slave = slave
        self.baud = baud

    def close(self):
        self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # --- 低階 ---
    def _xfer(self, pdu: bytes, resp_len: int) -> bytes:
        frame = bytes([self.slave]) + pdu
        frame += crc16(frame)
        self.ser.reset_input_buffer()
        time.sleep(max(0.004, 3.5 * 11 / self.baud))  # 幀間隔
        self.ser.write(frame)
        resp = self.ser.read(resp_len)
        if len(resp) >= 5 and resp[1] & 0x80:
            code = resp[2]
            raise ModbusError(f"驅動器回報例外碼 {code}：{EXCEPTION_TEXT.get(code, '未知')}")
        if len(resp) == 5 and resp[2] == 0 and crc16(resp[:3]) == resp[3:5]:
            raise ModbusError("位址不存在（驅動器回應 0 筆資料）")
        if len(resp) < resp_len:
            raise ModbusError(f"逾時/無回應 (收到 {len(resp)} bytes: {resp.hex(' ')})")
        if crc16(resp[:-2]) != resp[-2:]:
            raise ModbusError(f"CRC 錯誤：{resp.hex(' ')}")
        if resp[0] != self.slave or resp[1] != pdu[0]:
            raise ModbusError(f"回應不符：{resp.hex(' ')}")
        return resp

    def read(self, addr: int, count: int = 1) -> list:
        """功能碼 03，回傳 16-bit 有號整數"""
        resp = self._xfer(struct.pack(">BHH", 0x03, addr, count), 5 + 2 * count)
        return list(struct.unpack(f">{count}h", resp[3:3 + 2 * count]))

    def write(self, addr: int, value: int):
        """功能碼 06"""
        self._xfer(struct.pack(">BHH", 0x06, addr, value & 0xFFFF), 8)

    def pa(self, n: int) -> int:
        return self.read(n, 1)[0]

    def set_pa(self, n: int, value: int, verify=True) -> int:
        self.write(n, value)
        if verify:
            got = self.pa(n)
            if got != value:
                raise ModbusError(f"PA{n} 寫入 {value} 但讀回 {got}")
            return got
        return value

    # --- 高階 ---
    def speed_mode(self):
        """485 速度模式：先把 PA24 設 0，避免伺服已 ON 時一切換就轉"""
        self.set_pa(PA_SPEED1, 0)
        self.set_pa(PA_SPEED_SRC, 1)
        self.set_pa(PA_MODE, 1)

    def torque_mode(self):
        self.set_pa(PA_TORQUE1, 0)
        self.set_pa(PA_TORQUE_SRC, 1)
        self.set_pa(PA_MODE, 2)

    def servo(self, on: bool):
        self.set_pa(PA_SERVO_EN, 1 if on else 0)

    def set_speed(self, rpm: int):
        if self.pa(PA_MODE) != 1 or self.pa(PA_SPEED_SRC) != 1:
            raise ModbusError("目前不是 485 速度模式 (PA4=1、PA22=1)，請先執行 speed-mode")
        limit = self.pa(PA_MAX_SPEED)
        if abs(rpm) > limit:
            raise ModbusError(f"{rpm} r/min 超過最高速度 PA23 = {limit}")
        self.set_pa(PA_SPEED1, rpm)

    def set_torque(self, pct: int):
        if self.pa(PA_MODE) != 2 or self.pa(PA_TORQUE_SRC) != 1:
            raise ModbusError("目前不是 485 轉矩模式 (PA4=2、PA32=1)，請先執行 torque-mode")
        if not -300 <= pct <= 300:
            raise ModbusError("轉矩範圍 -300 ~ 300 %")
        self.set_pa(PA_TORQUE1, pct)

    def stop(self):
        """速度與轉矩命令都歸零（不關伺服，馬達會停住並保持）"""
        self.set_pa(PA_SPEED1, 0)
        self.set_pa(PA_TORQUE1, 0)

    def alarm_clear(self):
        self.write(PA_ALARM_CLR, 1)

    def monitor(self) -> list:
        return self.read(MONITOR_BASE, MONITOR_LEN)

    def speed(self) -> int:
        """實際轉速 r/min"""
        return self.read(MON_SPEED, 1)[0]

    def position(self) -> int:
        """編碼器回授位置 (counts，131072 = 1 圈)"""
        lo, hi = self.read(MON_POS, 2)
        return struct.unpack("<i", struct.pack("<hh", lo, hi))[0]

    def revolutions(self) -> float:
        return self.position() / COUNTS_PER_REV

    def snapshot(self) -> dict:
        v = self.monitor()
        pos = struct.unpack("<i", struct.pack("<hh", v[1], v[2]))[0]
        return {"speed_rpm": v[0], "position": pos, "revs": pos / COUNTS_PER_REV,
                "load?": v[7], "running?": v[8], "bus_v?": v[0x12]}


# ---------------- 指令 ----------------
def need_yes(a, what):
    if not a.yes:
        sys.exit(f"{what}可能讓馬達動作。確認馬達與機構安全、手放在急停/電源旁後，加上 --yes 再執行。")


def cmd_ports(_):
    for p in serial.tools.list_ports.comports():
        print(f"{p.device:8s} {p.description}")


def cmd_scan(a):
    print(f"在 {a.port} 掃描（只讀取 PA0，不寫入）...")
    for baud in [9600, 19200, 38400, 57600, 115200, 4800]:
        for fmt in ["8N2", "8E1", "8O1", "8N1"]:
            for sid in range(1, a.max_id + 1):
                d = PS100(a.port, baud, fmt, sid, timeout=0.15)
                try:
                    v = d.pa(0)
                    print(f"找到！ 鮑率={baud} 格式={fmt} 站號={sid}  PA0={v}  PA71~73={d.read(71, 3)}")
                    return
                except ModbusError as e:
                    if "例外碼" in str(e):
                        print(f"有回應（例外）：鮑率={baud} 格式={fmt} 站號={sid} -> {e}")
                        return
                finally:
                    d.close()
    print("全部組合都沒有回應。請檢查驅動器電源、A/B 是否接反 (RJ45 4=B- 5=A+ 7=GND)、COM 埠。")


def cmd_status(d, a):
    mode = d.pa(PA_MODE)
    vals = {n: d.pa(n) for n in (PA_SPEED_SRC, PA_MAX_SPEED, PA_SPEED1, PA_TORQUE_SRC, PA_ACC,
                                 PA_DEC, PA_TQ_SPEED_LIM, PA_SERVO_EN, PA_TORQUE1, PA_COMM_ERR)}
    print(f"控制方式   PA4  = {mode} ({MODE_NAME.get(mode, '?')})")
    print(f"伺服使能   PA53 = {vals[PA_SERVO_EN]} ({'內部強制 ON' if vals[PA_SERVO_EN] else '外部 DI1'})")
    print(f"速度來源   PA22 = {vals[PA_SPEED_SRC]}   內部速度1 PA24 = {vals[PA_SPEED1]} r/min   最高速 PA23 = {vals[PA_MAX_SPEED]}")
    print(f"加/減速    PA40 = {vals[PA_ACC]} ms   PA41 = {vals[PA_DEC]} ms")
    print(f"轉矩來源   PA32 = {vals[PA_TORQUE_SRC]}   內部轉矩1 PA64 = {vals[PA_TORQUE1]} %   轉矩模式限速 PA50 = {vals[PA_TQ_SPEED_LIM]}")
    print(f"通訊錯誤   PA74 = {vals[PA_COMM_ERR]} ({'報警停止' if vals[PA_COMM_ERR] else '繼續運轉'})")
    ready = mode == 1 and vals[PA_SPEED_SRC] == 1
    print("→ 485 速度模式：" + ("已就緒" if ready else "未設定 (執行 speed-mode)"))


def cmd_monitor(d, a):
    if not a.raw:
        try:
            while True:
                s = d.snapshot()
                print(f"{time.strftime('%H:%M:%S')}  轉速 {s['speed_rpm']:6d} rpm   位置 {s['position']:11d}"
                      f" ({s['revs']:9.3f} 圈)   負載? {s['load?']:4d}   母線? {s['bus_v?']} V")
                if a.once:
                    break
                time.sleep(a.interval)
        except KeyboardInterrupt:
            pass
        return
    print(f"監看 0x{MONITOR_BASE:04X}~0x{MONITOR_BASE + MONITOR_LEN - 1:04X} 原始值（* = 有變動；Ctrl+C 結束）")
    prev = None
    try:
        while True:
            try:
                v = d.monitor()
            except ModbusError as e:
                print(time.strftime("%H:%M:%S"), e)
                time.sleep(a.interval)
                continue
            cells = []
            for i, x in enumerate(v):
                mark = "*" if prev is not None and prev[i] != x else " "
                cells.append(f"{i:02X}{MON_LABELS.get(i, ''):>7s}:{x:6d}{mark}")
            print(time.strftime("%H:%M:%S"))
            for r in range(0, len(cells), 8):
                print("   " + "  ".join(cells[r:r + 8]))
            prev = v
            if a.once:
                break
            time.sleep(a.interval)
    except KeyboardInterrupt:
        pass


def cmd_read(d, a):
    for i, v in enumerate(d.read(a.addr, a.count)):
        n = a.addr + i
        print(f"PA{n:<3d} (0x{n:04X}) = {v:6d}  (0x{v & 0xFFFF:04X})")


def cmd_watch(d, a):
    try:
        while True:
            try:
                vals = d.read(a.addr, a.count)
                print(time.strftime("%H:%M:%S"), " ".join(f"[{a.addr + i}]={v}" for i, v in enumerate(vals)))
            except ModbusError as e:
                print(time.strftime("%H:%M:%S"), e)
            time.sleep(a.interval)
    except KeyboardInterrupt:
        pass


def cmd_write(d, a):
    need_yes(a, "寫入參數")
    old = d.pa(a.addr)
    d.write(a.addr, a.value)
    print(f"PA{a.addr}: {old} -> {d.pa(a.addr)}")


def cmd_speed_mode(d, a):
    need_yes(a, "切換控制模式")
    d.speed_mode()
    print("已設定 485 速度模式：PA24=0、PA22=1、PA4=1")
    print(f"伺服使能 PA53 = {d.pa(PA_SERVO_EN)}（1 = 已 ON）")
    print("※ 若原本不是速度模式，請將驅動器斷電重開後才會生效（實測確認）。")


def cmd_torque_mode(d, a):
    need_yes(a, "切換控制模式")
    d.torque_mode()
    print("已設定 485 轉矩模式：PA64=0、PA32=1、PA4=2")
    print(f"轉矩模式速度限制 PA50 = {d.pa(PA_TQ_SPEED_LIM)} r/min（可用 write 50 <值> --yes 修改）")


def cmd_servo(d, a):
    if a.state == "on":
        need_yes(a, "伺服 ON ")
    d.servo(a.state == "on")
    print(f"PA53 = {d.pa(PA_SERVO_EN)}  ({'伺服 ON' if a.state == 'on' else '改回外部 DI1 使能 (DI1 未接 = OFF)'})")


def cmd_speed(d, a):
    need_yes(a, "下速度命令")
    d.set_speed(a.rpm)
    print(f"PA24 = {d.pa(PA_SPEED1)} r/min")


def cmd_torque(d, a):
    need_yes(a, "下轉矩命令")
    d.set_torque(a.pct)
    print(f"PA64 = {d.pa(PA_TORQUE1)} %")


def cmd_stop(d, a):
    d.stop()
    print("PA24 = 0、PA64 = 0（命令已歸零，伺服仍保持使能）")


def cmd_alarm_clear(d, a):
    d.alarm_clear()
    print("已送出警報清除 (PA61=1)")


def main():
    p = argparse.ArgumentParser(description="PS100 伺服 RS-485 Modbus RTU 工具")
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--port", default="COM3")
    common.add_argument("--baud", type=int, default=9600)
    common.add_argument("--format", default="8N2", help="8N2 / 8E1 / 8O1 / 8N1")
    common.add_argument("--id", type=int, default=1, help="站號 (PA71)")
    common.add_argument("--yes", action="store_true", help="確認執行會讓馬達動作的指令")
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("ports", parents=[common])
    s = sub.add_parser("scan", parents=[common]); s.add_argument("--max-id", type=int, default=3)
    sub.add_parser("status", parents=[common])
    m = sub.add_parser("monitor", parents=[common])
    m.add_argument("--interval", type=float, default=0.5); m.add_argument("--once", action="store_true")
    m.add_argument("--raw", action="store_true", help="顯示 0x1000~0x101F 全部原始值")
    r = sub.add_parser("read", parents=[common]); r.add_argument("addr", type=lambda x: int(x, 0))
    r.add_argument("count", type=int, nargs="?", default=1)
    w = sub.add_parser("watch", parents=[common]); w.add_argument("addr", type=lambda x: int(x, 0))
    w.add_argument("count", type=int, nargs="?", default=1); w.add_argument("--interval", type=float, default=0.5)
    wr = sub.add_parser("write", parents=[common]); wr.add_argument("addr", type=lambda x: int(x, 0))
    wr.add_argument("value", type=int)
    sub.add_parser("speed-mode", parents=[common])
    sub.add_parser("torque-mode", parents=[common])
    sv = sub.add_parser("servo", parents=[common]); sv.add_argument("state", choices=["on", "off"])
    sp = sub.add_parser("speed", parents=[common]); sp.add_argument("rpm", type=int)
    tq = sub.add_parser("torque", parents=[common]); tq.add_argument("pct", type=int)
    sub.add_parser("stop", parents=[common])
    sub.add_parser("alarm-clear", parents=[common])
    a = p.parse_args()

    if a.cmd == "ports":
        return cmd_ports(a)
    if a.cmd == "scan":
        return cmd_scan(a)
    handlers = {"status": cmd_status, "monitor": cmd_monitor, "read": cmd_read, "watch": cmd_watch,
                "write": cmd_write, "speed-mode": cmd_speed_mode, "torque-mode": cmd_torque_mode,
                "servo": cmd_servo, "speed": cmd_speed, "torque": cmd_torque, "stop": cmd_stop,
                "alarm-clear": cmd_alarm_clear}
    try:
        with PS100(a.port, a.baud, a.format, a.id) as d:
            handlers[a.cmd](d, a)
    except ModbusError as e:
        sys.exit(f"通訊錯誤：{e}")
    except serial.SerialException as e:
        sys.exit(f"序列埠錯誤：{e}")


if __name__ == "__main__":
    main()
