# -*- coding: utf-8 -*-
"""
PS100 伺服 轉/停 按鈕控制視窗
執行：python ps100_gui.py   (或雙擊 啟動控制面板.bat)
  - 「轉」：以設定轉速運轉（負值反轉）
  - 「停止」或按 Esc / 空白鍵：速度歸 0
  - 關閉視窗時會自動停止
"""
import tkinter as tk
from tkinter import messagebox

from ps100_modbus import PS100, ModbusError, PA_MODE, PA_SPEED_SRC, PA_MAX_SPEED, PA_SERVO_EN

PORT = "COM3"
POLL_MS = 200


class App:
    def __init__(self, root):
        self.root = root
        self.dev = None
        self.running = False
        root.title("PS100 伺服控制")
        root.resizable(False, False)

        f = tk.Frame(root, padx=16, pady=12)
        f.pack()

        tk.Label(f, text="轉速 (r/min)", font=("Microsoft JhengHei", 12)).grid(row=0, column=0, sticky="w")
        self.rpm = tk.IntVar(value=100)
        tk.Spinbox(f, from_=-3000, to=3000, increment=50, textvariable=self.rpm, width=8,
                   font=("Consolas", 14), justify="right").grid(row=0, column=1, padx=8)

        self.btn_run = tk.Button(f, text="轉", width=8, height=2, bg="#2e7d32", fg="white",
                                 font=("Microsoft JhengHei", 16, "bold"), command=self.run)
        self.btn_run.grid(row=1, column=0, pady=12, padx=(0, 6))
        self.btn_stop = tk.Button(f, text="停止", width=8, height=2, bg="#c62828", fg="white",
                                  font=("Microsoft JhengHei", 16, "bold"), command=self.stop)
        self.btn_stop.grid(row=1, column=1, pady=12)

        self.lbl_speed = tk.Label(f, text="轉速：-- rpm", font=("Consolas", 14))
        self.lbl_speed.grid(row=2, column=0, columnspan=2, sticky="w")
        self.lbl_pos = tk.Label(f, text="圈數：--", font=("Consolas", 14))
        self.lbl_pos.grid(row=3, column=0, columnspan=2, sticky="w")
        self.lbl_status = tk.Label(f, text="連線中...", fg="gray", font=("Microsoft JhengHei", 10),
                                   wraplength=260, justify="left")
        self.lbl_status.grid(row=4, column=0, columnspan=2, sticky="w", pady=(8, 0))
        tk.Label(f, text="Esc / 空白鍵 = 停止", fg="gray").grid(row=5, column=0, columnspan=2, sticky="w")

        root.bind("<Escape>", lambda e: self.stop())
        root.bind("<space>", lambda e: self.stop())
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.connect()
        self.root.after(POLL_MS, self.poll)

    def status(self, text, color="black"):
        self.lbl_status.config(text=text, fg=color)

    def connect(self):
        try:
            self.dev = PS100(PORT)
            mode, src, en = self.dev.pa(PA_MODE), self.dev.pa(PA_SPEED_SRC), self.dev.pa(PA_SERVO_EN)
            self.max_rpm = self.dev.pa(PA_MAX_SPEED)
            if mode != 1 or src != 1:
                self.status(f"驅動器不是 485 速度模式 (PA4={mode}, PA22={src})。\n"
                            "請先執行 speed-mode --yes 並斷電重開。", "red")
                self.btn_run.config(state="disabled")
            elif en != 1:
                self.status("伺服未 ON (PA53=0)。請先執行 servo on --yes。", "red")
                self.btn_run.config(state="disabled")
            else:
                self.status(f"已連線 {PORT}，待命中", "green")
        except Exception as e:
            self.dev = None
            self.status(f"連線失敗：{e}", "red")
            self.btn_run.config(state="disabled")

    def run(self):
        if not self.dev:
            return
        try:
            rpm = int(self.rpm.get())
        except (tk.TclError, ValueError):
            self.status("轉速請輸入整數", "red")
            return
        if abs(rpm) > self.max_rpm:
            self.status(f"超過最高速度 {self.max_rpm}", "red")
            return
        try:
            self.dev.set_speed(rpm)
            self.running = rpm != 0
            self.status(f"運轉中：{rpm} r/min", "green" if rpm else "black")
        except ModbusError as e:
            self.status(f"下命令失敗：{e}", "red")

    def stop(self):
        if not self.dev:
            return
        for _ in range(3):  # 通訊偶發失敗時重試
            try:
                self.dev.stop()
                self.running = False
                self.status("已停止", "black")
                return
            except ModbusError as e:
                err = e
        self.status(f"停止失敗！請用急停或斷電：{err}", "red")

    def poll(self):
        if self.dev:
            try:
                s = self.dev.snapshot()
                self.lbl_speed.config(text=f"轉速：{s['speed_rpm']:6d} rpm")
                self.lbl_pos.config(text=f"圈數：{s['revs']:10.2f}")
            except ModbusError:
                pass
        self.root.after(POLL_MS, self.poll)

    def on_close(self):
        if self.dev:
            self.stop()
            if self.running:
                if not messagebox.askokcancel("警告", "停止命令失敗，馬達可能還在轉。仍要關閉？"):
                    return
            self.dev.close()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
