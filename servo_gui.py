"""LKMTECH MS3008-V3 서보 각도 설정 GUI (RS485, USB-485 어댑터).

실행: uv run --no-project --with pyserial python servo_gui.py
프로토콜: 3E cmd id len sum(head) [data sum(data)], 각도 단위 0.01도.
"""
import struct
import tkinter as tk
from tkinter import messagebox, ttk

import serial
from serial.tools import list_ports

CMD_ANGLE, CMD_STOP, CMD_RUN, CMD_ABS, CMD_INC = 0x92, 0x81, 0x88, 0xA4, 0xA8


def frame(cmd, mid, data=b""):
    head = bytes([0x3E, cmd, mid, len(data)])
    f = head + bytes([sum(head) & 0xFF])
    return f + data + bytes([sum(data) & 0xFF]) if data else f


def parse(r, cmd):
    """응답 프레임 -> 데이터 바이트, 틀리면 None."""
    if len(r) < 5 or r[0] != 0x3E or r[1] != cmd or sum(r[:4]) & 0xFF != r[4]:
        return None
    n = r[3]
    d = r[5:5 + n]
    if n and (len(r) < 6 + n or sum(d) & 0xFF != r[5 + n]):
        return None
    return bytes(d)


class Motor:
    def __init__(self, port, baud, mid):
        self.s = serial.Serial(port, baud, timeout=0.1)
        self.mid = mid

    def xfer(self, cmd, data=b""):
        self.s.reset_input_buffer()
        self.s.write(frame(cmd, self.mid, data))
        r = self.s.read(5)
        if len(r) == 5 and r[3]:
            r += self.s.read(r[3] + 1)
        return parse(r, cmd)

    def angle(self):
        d = self.xfer(CMD_ANGLE)
        return struct.unpack("<q", d[:8])[0] / 100 if d else None

    def move_abs(self, deg, dps):
        self.xfer(CMD_RUN)  # 정지(0x81) 뒤에는 실행 명령이 있어야 다시 움직임
        return self.xfer(CMD_ABS, struct.pack("<qI", round(deg * 100), round(dps * 100)))

    def move_inc(self, deg, dps):
        self.xfer(CMD_RUN)
        return self.xfer(CMD_INC, struct.pack("<iI", round(deg * 100), round(dps * 100)))

    def stop(self):
        return self.xfer(CMD_STOP)

    def close(self):
        self.s.close()


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("MS3008 서보 각도")
        self.motor = None
        pad = dict(padx=6, pady=4)

        conn = ttk.LabelFrame(self, text="연결")
        conn.pack(fill="x", **pad)
        ports = [p.device for p in list_ports.comports()]
        self.port = tk.StringVar(value="COM11" if "COM11" in ports else (ports[0] if ports else ""))
        self.baud, self.mid = tk.StringVar(value="115200"), tk.StringVar(value="1")
        ttk.Label(conn, text="포트").grid(row=0, column=0)
        ttk.Combobox(conn, textvariable=self.port, values=ports, width=8).grid(row=0, column=1)
        ttk.Label(conn, text="속도").grid(row=0, column=2)
        ttk.Entry(conn, textvariable=self.baud, width=8).grid(row=0, column=3)
        ttk.Label(conn, text="ID").grid(row=0, column=4)
        ttk.Entry(conn, textvariable=self.mid, width=3).grid(row=0, column=5)
        self.conn_btn = ttk.Button(conn, text="연결", command=self.toggle)
        self.conn_btn.grid(row=0, column=6, **pad)

        self.now = tk.StringVar(value="현재 각도: -")
        ttk.Label(self, textvariable=self.now, font=("", 16)).pack(**pad)

        mv = ttk.LabelFrame(self, text="회전")
        mv.pack(fill="x", **pad)
        self.deg, self.dps = tk.StringVar(value="30"), tk.StringVar(value="60")
        ttk.Label(mv, text="각도(도)").grid(row=0, column=0)
        ttk.Entry(mv, textvariable=self.deg, width=10).grid(row=0, column=1)
        ttk.Label(mv, text="속도(도/s)").grid(row=0, column=2)
        ttk.Entry(mv, textvariable=self.dps, width=6).grid(row=0, column=3)
        ttk.Button(mv, text="이만큼 회전 (상대)", command=lambda: self.move("inc")).grid(row=1, column=0, columnspan=2, sticky="ew", **pad)
        ttk.Button(mv, text="이 각도로 이동 (절대)", command=lambda: self.move("abs")).grid(row=1, column=2, columnspan=2, sticky="ew", **pad)
        for i, d in enumerate((-90, -30, -10, 10, 30, 90)):
            ttk.Button(mv, text=f"{d:+d}°", width=5, command=lambda d=d: self.move("inc", d)).grid(row=2, column=i, sticky="ew")
        ttk.Button(mv, text="시작 위치로", command=lambda: self.move("abs", self.home)).grid(row=3, column=0, columnspan=2, sticky="ew", **pad)

        tk.Button(self, text="정지", bg="#c0392b", fg="white", font=("", 14, "bold"), command=self.stop).pack(fill="x", **pad)
        self.home = None
        self.bind("<Escape>", lambda e: self.stop())
        self.protocol("WM_DELETE_WINDOW", self.quit_app)
        self.after(300, self.poll)

    def toggle(self):
        if self.motor:
            self.motor.close()
            self.motor = None
            self.conn_btn.config(text="연결")
            self.now.set("현재 각도: -")
            return
        try:
            m = Motor(self.port.get(), int(self.baud.get()), int(self.mid.get()))
        except (serial.SerialException, ValueError) as e:
            messagebox.showerror("연결 실패", str(e))
            return
        a = m.angle()
        if a is None:
            m.close()
            messagebox.showerror("연결 실패", "모터 응답 없음 (포트/속도/ID, 전원 확인)")
            return
        self.motor, self.home = m, a
        self.conn_btn.config(text="해제")

    def move(self, mode, deg=None):
        if not self.motor:
            messagebox.showwarning("연결 안 됨", "먼저 연결하세요")
            return
        try:
            deg = float(self.deg.get()) if deg is None else deg
            dps = float(self.dps.get())
        except ValueError:
            messagebox.showerror("입력 오류", "각도와 속도는 숫자로")
            return
        if not 0 < dps <= 360:
            messagebox.showerror("입력 오류", "속도는 0~360 도/s")
            return
        r = self.motor.move_inc(deg, dps) if mode == "inc" else self.motor.move_abs(deg, dps)
        if r is None:
            messagebox.showerror("명령 실패", "모터 응답 없음")

    def stop(self):
        if self.motor:
            self.motor.stop()

    def poll(self):
        if self.motor:
            try:
                a = self.motor.angle()
                self.now.set(f"현재 각도: {a:.2f}°   (시작 {self.home:.2f}°)" if a is not None else "현재 각도: 응답 없음")
            except serial.SerialException:
                self.now.set("현재 각도: 연결 끊김")
        self.after(300, self.poll)

    def quit_app(self):
        if self.motor:
            self.motor.close()
        self.destroy()


if __name__ == "__main__":
    App().mainloop()
