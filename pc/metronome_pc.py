"""스마트 연습 메트로놈 PC 프로그램 (Python + pyserial + tkinter)

설치 :  pip install pyserial
실행 :  python metronome_pc.py

패킷 :  <BODY*CS>   CS = BODY 글자들을 XOR 한 값 (16진수 2자리)
기능 :  상태 표시, 원격 제어, 강세 패턴, 스피드 트레이너, CSV 로그,
        ACK 없으면 1초 뒤 재전송(최대 3번), HB 3초 없으면 연결 끊김 표시
"""
import csv
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

import serial
import serial.tools.list_ports

BAUD = 9600
ACK_TIMEOUT = 1.0
MAX_RETRY = 3
HB_TIMEOUT = 3.0


# ---------------------------------------------------------------- 프로토콜
def checksum(body: str) -> int:
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return cs


def make_packet(body: str) -> bytes:
    return f"<{body}*{checksum(body):02X}>".encode()


class Parser:
    """수신 FSM : '<' 부터 '>' 까지 모아서 체크섬 검사"""

    def __init__(self):
        self.buf = None

    def feed(self, data: bytes):
        out = []
        for b in data.decode(errors="ignore"):
            if b == "<":
                self.buf = ""
            elif self.buf is None:
                continue                      # '<' 전 글자 / 줄바꿈 무시
            elif b == ">":
                pkt, self.buf = self.buf, None
                if "*" not in pkt:
                    out.append(("BAD", pkt))
                    continue
                body, cs = pkt.rsplit("*", 1)
                try:
                    ok = int(cs, 16) == checksum(body)
                except ValueError:
                    ok = False
                out.append(("OK" if ok else "BAD", body))
            else:
                self.buf += b
                if len(self.buf) > 40:        # 너무 길면 버림
                    self.buf = None
        return out


# ---------------------------------------------------------------- 시리얼 스레드
class Link:
    def __init__(self, on_packet):
        self.ser = None
        self.on_packet = on_packet
        self.rxq = queue.Queue()
        self.running = False

    def open(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=0.1)
        self.running = True
        threading.Thread(target=self._reader, daemon=True).start()

    def close(self):
        self.running = False
        if self.ser:
            self.ser.close()
            self.ser = None

    def _reader(self):
        p = Parser()
        while self.running:
            try:
                data = self.ser.read(64)
            except (serial.SerialException, OSError, AttributeError):
                self.rxq.put(("ERR", "PORT"))
                break
            for item in p.feed(data):
                self.rxq.put(item)

    def write(self, body):
        if self.ser:
            self.ser.write(make_packet(body))


# ---------------------------------------------------------------- 화면
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("스마트 메트로놈 PC")
        self.geometry("760x620")
        self.link = Link(None)
        self.pending = None          # (body, cmd, sent_time, retry)
        self.sendq = []
        self.last_hb = 0
        self.connected = False
        self.log_file = None
        self.log_writer = None
        self.sig = 4
        self.trainer = None          # 스피드 트레이너 상태
        self._build()
        self.after(50, self._tick)

    # ---------- UI ----------
    def _build(self):
        pad = {"padx": 6, "pady": 4}
        top = ttk.Frame(self)
        top.pack(fill="x", **pad)
        ttk.Label(top, text="포트").pack(side="left")
        self.port_cb = ttk.Combobox(top, width=14, values=self._ports())
        self.port_cb.pack(side="left", padx=4)
        if self.port_cb["values"]:
            self.port_cb.current(0)
        ttk.Button(top, text="새로고침", command=lambda: self.port_cb.config(values=self._ports())).pack(side="left")
        self.conn_btn = ttk.Button(top, text="연결", command=self._toggle_conn)
        self.conn_btn.pack(side="left", padx=4)
        self.link_lbl = tk.Label(top, text="● 끊김", fg="gray")
        self.link_lbl.pack(side="left", padx=8)
        self.log_var = tk.BooleanVar()
        ttk.Checkbutton(top, text="CSV 로그", variable=self.log_var, command=self._toggle_log).pack(side="right")

        # 상태
        st = ttk.LabelFrame(self, text="상태")
        st.pack(fill="x", **pad)
        self.bpm_lbl = tk.Label(st, text="---", font=("Segoe UI", 40, "bold"))
        self.bpm_lbl.grid(row=0, column=0, rowspan=2, padx=10)
        self.state_lbl = tk.Label(st, text="상태: -", font=("Segoe UI", 13))
        self.state_lbl.grid(row=0, column=1, sticky="w")
        self.env_lbl = tk.Label(st, text="습도 -  온도 -  조도 -  통풍구 -")
        self.env_lbl.grid(row=1, column=1, sticky="w")
        self.beat_cv = tk.Canvas(st, width=200, height=50, highlightthickness=0)
        self.beat_cv.grid(row=0, column=2, rowspan=2, padx=10)
        self.beat_dots = [self.beat_cv.create_oval(10 + i * 48, 10, 40 + i * 48, 40, fill="#333") for i in range(4)]

        # 제어
        ct = ttk.LabelFrame(self, text="원격 제어")
        ct.pack(fill="x", **pad)
        ttk.Button(ct, text="▶ 시작", command=lambda: self.send("START")).grid(row=0, column=0, **pad)
        ttk.Button(ct, text="■ 정지", command=lambda: self.send("STOP")).grid(row=0, column=1, **pad)
        ttk.Label(ct, text="BPM").grid(row=0, column=2)
        self.bpm_sp = ttk.Spinbox(ct, from_=40, to=208, width=5)
        self.bpm_sp.set(120)
        self.bpm_sp.grid(row=0, column=3)
        ttk.Button(ct, text="보내기", command=lambda: self.send(f"BPM,{self.bpm_sp.get()}")).grid(row=0, column=4, **pad)
        ttk.Label(ct, text="박 수").grid(row=1, column=0)
        self.sig_cb = ttk.Combobox(ct, values=[1, 2, 3, 4], width=3, state="readonly")
        self.sig_cb.set(4)
        self.sig_cb.grid(row=1, column=1)
        self.sig_cb.bind("<<ComboboxSelected>>", lambda e: self.send(f"SIG,{self.sig_cb.get()}"))
        ttk.Label(ct, text="쪼개기").grid(row=1, column=2)
        self.sub_cb = ttk.Combobox(ct, values=["1 없음", "2 8분", "3 셋잇단", "4 16분"], width=8, state="readonly")
        self.sub_cb.current(0)
        self.sub_cb.grid(row=1, column=3)
        self.sub_cb.bind("<<ComboboxSelected>>", lambda e: self.send(f"SUB,{self.sub_cb.get()[0]}"))
        ttk.Label(ct, text="강세").grid(row=1, column=4)
        self.acc_vars = [tk.BooleanVar(value=(i == 0)) for i in range(4)]
        accf = ttk.Frame(ct)
        accf.grid(row=1, column=5)
        for i, v in enumerate(self.acc_vars):
            ttk.Checkbutton(accf, text=str(i + 1), variable=v).pack(side="left")
        ttk.Button(ct, text="강세 보내기", command=self._send_acc).grid(row=1, column=6, **pad)
        ttk.Button(ct, text="PING", command=lambda: self.send("PING")).grid(row=0, column=5)
        ttk.Button(ct, text="상태 요청", command=lambda: self.send("GET")).grid(row=0, column=6)
        vf = ttk.Frame(ct)
        vf.grid(row=2, column=0, columnspan=7, sticky="w", pady=2)
        ttk.Label(vf, text="통풍구").pack(side="left")
        for t, v in (("열기", 1), ("닫기", 0), ("자동(습도)", 2)):
            ttk.Button(vf, text=t, command=lambda v=v: self.send(f"VENT,{v}")).pack(side="left", padx=2)

        # 트레이너
        tr = ttk.LabelFrame(self, text="스피드 트레이너 (N마디마다 BPM 올리기)")
        tr.pack(fill="x", **pad)
        self.tr_vals = {}
        for i, (k, label, d) in enumerate([("from", "시작", 80), ("to", "목표", 120), ("step", "증가", 4), ("bars", "마디", 2)]):
            ttk.Label(tr, text=label).grid(row=0, column=i * 2)
            sp = ttk.Spinbox(tr, from_=1, to=208, width=5)
            sp.set(d)
            sp.grid(row=0, column=i * 2 + 1, padx=2)
            self.tr_vals[k] = sp
        ttk.Button(tr, text="트레이너 시작", command=self._trainer_start).grid(row=0, column=8, **pad)
        ttk.Button(tr, text="중지", command=self._trainer_stop).grid(row=0, column=9)
        self.tr_lbl = ttk.Label(tr, text="")
        self.tr_lbl.grid(row=1, column=0, columnspan=10, sticky="w")

        # 로그
        lg = ttk.LabelFrame(self, text="패킷 로그")
        lg.pack(fill="both", expand=True, **pad)
        self.log_txt = tk.Text(lg, height=12, font=("Consolas", 10))
        self.log_txt.pack(fill="both", expand=True)
        self.log_txt.tag_config("tx", foreground="#1d6fb8")
        self.log_txt.tag_config("bad", foreground="#c0392b")

    def _ports(self):
        return [p.device for p in serial.tools.list_ports.comports()]

    # ---------- 연결 / 로그 ----------
    def _toggle_conn(self):
        if self.link.ser:
            self.link.close()
            self.conn_btn.config(text="연결")
            self.connected = False
            return
        try:
            self.link.open(self.port_cb.get())
        except serial.SerialException as e:
            self._log("ERR", str(e), "bad")
            return
        self.conn_btn.config(text="해제")
        self.last_hb = time.time()
        self.after(2000, lambda: self.send("GET"))   # UNO 는 포트 열면 리셋됨 -> 2초 뒤 요청

    def _toggle_log(self):
        if self.log_var.get():
            name = time.strftime("metro_log_%Y%m%d_%H%M%S.csv")
            self.log_file = open(name, "w", newline="", encoding="utf-8")
            self.log_writer = csv.writer(self.log_file)
            self.log_writer.writerow(["time", "dir", "packet"])
            self._log("INFO", f"로그 저장: {name}")
        elif self.log_file:
            self.log_file.close()
            self.log_file = None
            self.log_writer = None

    def _log(self, d, text, tag=None):
        line = f"{time.strftime('%H:%M:%S')}  {d:4} {text}\n"
        self.log_txt.insert("end", line, tag)
        if int(self.log_txt.index("end-1c").split(".")[0]) > 400:
            self.log_txt.delete("1.0", "100.0")
        self.log_txt.see("end")
        if self.log_writer:
            self.log_writer.writerow([f"{time.time():.3f}", d, text])

    # ---------- 송신 : 한 번에 하나씩, ACK 기다림 ----------
    def send(self, body):
        if not self.link.ser:
            self._log("ERR", "연결 안 됨", "bad")
            return
        self.sendq.append(body)
        self._pump()

    def _pump(self):
        if self.pending or not self.sendq:
            return
        body = self.sendq.pop(0)
        self.pending = [body, body.split(",")[0], time.time(), 0]
        self.link.write(body)
        self._log("TX", f"<{body}*{checksum(body):02X}>", "tx")

    def _check_retry(self):
        if not self.pending:
            return
        body, cmd, t, n = self.pending
        if time.time() - t < ACK_TIMEOUT:
            return
        if n + 1 >= MAX_RETRY:
            self._log("ERR", f"{cmd} 응답 없음 (3번 실패)", "bad")
            self.pending = None
            self._pump()
            return
        self.pending = [body, cmd, time.time(), n + 1]
        self.link.write(body)
        self._log("TX", f"재전송 {n + 1}: {body}", "tx")

    def _send_acc(self):
        pat = "".join("1" if v.get() else "0" for v in self.acc_vars[: self.sig])
        self.send(f"ACC,{pat}")

    # ---------- 트레이너 ----------
    def _trainer_start(self):
        try:
            v = {k: int(sp.get()) for k, sp in self.tr_vals.items()}
        except ValueError:
            return
        self.trainer = {"bpm": v["from"], "to": v["to"], "step": v["step"], "bars": v["bars"], "count": 0}
        self.send(f"BPM,{v['from']}")
        self.send("START")
        self.tr_lbl.config(text=f"트레이너: {v['from']} → {v['to']} BPM")

    def _trainer_stop(self):
        self.trainer = None
        self.tr_lbl.config(text="트레이너 꺼짐")

    def _trainer_bar(self):          # 1박이 올 때마다 = 한 마디 끝
        t = self.trainer
        if not t:
            return
        t["count"] += 1
        if t["count"] < t["bars"]:
            return
        t["count"] = 0
        if t["bpm"] >= t["to"]:
            self.tr_lbl.config(text=f"트레이너 완료: {t['bpm']} BPM 도달")
            self.trainer = None
            return
        t["bpm"] = min(t["to"], t["bpm"] + t["step"])
        self.send(f"BPM,{t['bpm']}")
        self.tr_lbl.config(text=f"트레이너: 지금 {t['bpm']} BPM (목표 {t['to']})")

    # ---------- 수신 처리 ----------
    def _handle(self, kind, body):
        if kind == "ERR":
            self._log("ERR", "포트 끊김", "bad")
            self.link.close()
            self.conn_btn.config(text="연결")
            return
        if kind == "BAD":
            self._log("RX", f"체크섬 오류: {body}", "bad")
            return
        f = body.split(",")
        cmd = f[0]
        if cmd not in ("HB", "BEAT"):
            self._log("RX", body)
        if cmd == "HB":
            self.last_hb = time.time()
        elif cmd == "ACK" and self.pending and len(f) > 1 and f[1] == self.pending[1]:
            self.pending = None
            self._pump()
        elif cmd == "NAK":
            self._log("RX", f"거부됨: {f[1] if len(f) > 1 else ''}", "bad")
            if self.pending and f[1:2] == ["CS"]:
                self.pending[2] = 0                 # 체크섬 오류 -> 바로 재전송
            else:
                self.pending = None
                self._pump()
        elif cmd == "ST" and len(f) >= 5:
            self.bpm_lbl.config(text=f[2])
            self.state_lbl.config(text=f"상태: {f[1]}   {f[3]}박   쪼개기 {f[4]}")
            self.sig = int(f[3])
            self.sig_cb.set(f[3])
            if f[1] == "STOP":
                self._show_beat(-1)
        elif cmd == "BEAT" and len(f) >= 3:
            i = int(f[1])
            self._show_beat(i - 1)
            if i == 1:
                self._trainer_bar()
        elif cmd == "ENV" and len(f) >= 5:
            self.env_lbl.config(text=f"습도 {int(f[1]) / 10:.1f}%   온도 {int(f[2]) / 10:.1f}℃   "
                                     f"조도 {f[3]}   통풍구 {'열림' if f[4] == '1' else '닫힘'}")

    def _show_beat(self, idx):
        for i, d in enumerate(self.beat_dots):
            if i >= self.sig:
                c = "#222"
            elif i == idx:
                c = "#e2553a" if i == 0 else "#1d9e75"
            else:
                c = "#555"
            self.beat_cv.itemconfig(d, fill=c)

    def _tick(self):
        while not self.link.rxq.empty():
            self._handle(*self.link.rxq.get())
        self._check_retry()
        alive = self.link.ser is not None and time.time() - self.last_hb < HB_TIMEOUT
        if alive != self.connected:
            self.connected = alive
            self._log("INFO", "연결됨" if alive else "HB 없음 → 끊김")
        self.link_lbl.config(text="● 연결됨" if alive else "● 끊김", fg="#1d9e75" if alive else "gray")
        self.after(50, self._tick)


if __name__ == "__main__":
    App().mainloop()
