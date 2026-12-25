#!/usr/bin/env python3
"""리깅 도구 (12-19): 관절 각도 8 개로 자세를 잡고, 키프레임으로 이어서 재생. MuJoCo 3D 창에서 바퀴를 끌면 관절이 따라옴.

  python3 rig_gui.py [--port /dev/ttyUSB0]

- 각도 = 조립 도구와 같은 URDF 각 (fhl fkl fhr fkr thl tkl thr tkr), 펌웨어 `q a0 … a7` 로 보냄. 바퀴 = `wh 왼 오른 ms`.
- 3D 창: 바퀴를 더블클릭해 고르고 Ctrl + 오른쪽 드래그로 끌면 관절이 힘을 빼고 따라옴 (놓으면 그 각도가 슬라이더로).
  몸통은 공중에 고정, 중력 · 바닥 충돌 없음 (자세 잡기 전용).
- 시작 자세 = 160 mm (발이 고관절 바로 아래, 무릎 뒤로).
- servo_gui.py 와 같은 포트를 동시에 못 씀 → 하나만 켜기.
"""
import argparse, json, math, multiprocessing as mp, os, sys, threading, time, tkinter as tk
from tkinter import ttk, filedialog, messagebox

HERE = os.path.dirname(os.path.abspath(__file__))
QUAD = os.path.expanduser("~/arduino_quad")
RIG_DIR = os.path.join(HERE, "rigs")
L_LINK = 0.100
KNEE_SAFE = 127.0                                # 펌웨어 무릎각 상한 (허벅지 혼 ↔ 무릎 서보)
START_H = 160.0
# (약자, 한국어, side, 아래, 위, MuJoCo 관절) — servo_gui.JOINTS 와 같음. MuJoCo 관절각 = side × URDF 각
JOINTS = [("fhl", "앞왼 고관절", -1, -90, 90, "FL_hip"), ("fkl", "앞왼 무릎", -1, -180, 0, "FL_knee"),
          ("fhr", "앞오른 고관절", +1, -90, 90, "FR_hip"), ("fkr", "앞오른 무릎", +1, -45, 135, "FR_knee"),
          ("thl", "뒤왼 고관절", -1, -90, 90, "BL_hip"), ("tkl", "뒤왼 무릎", -1, -180, 0, "BL_knee"),
          ("thr", "뒤오른 고관절", +1, -90, 90, "BR_hip"), ("tkr", "뒤오른 무릎", +1, 0, 180, "BR_knee")]
LEGS = ["앞왼", "앞오른", "뒤왼", "뒤오른"]
FONT = ("NanumSquare_ac", 11)
FONT_B = ("NanumSquare_ac", 11, "bold")


def stance(h_mm):
    """발이 고관절 바로 아래 h 인 자세 → URDF 각 8 개 (servo_gui.body_pose 와 같은 식)"""
    d = h_mm / 1000
    qk = math.degrees(2 * math.acos(min(1.0, d / (2 * L_LINK))))
    qh = -qk / 2
    return [JOINTS[2 * leg + k][2] * v for leg in range(4) for k, v in ((0, qh), (1, qk))]


def check(q):
    """URDF 제한 · 무릎 127° 검사 → 문제 목록"""
    bad = []
    for i, a in enumerate(q):
        nm, kr, sg, lo, hi, _ = JOINTS[i]
        if not (lo - 0.05 <= a <= hi + 0.05): bad.append(f"{kr} {a:.0f}° 제한 밖")
        if i % 2 == 1 and sg * a > KNEE_SAFE + 0.05: bad.append(f"{kr} {sg * a:.0f}° > {KNEE_SAFE:.0f}°")
    return bad


def clamp(q):
    out = []
    for i, a in enumerate(q):
        nm, kr, sg, lo, hi, _ = JOINTS[i]
        if i % 2 == 1:                               # 무릎: 펌웨어각 = side × URDF 각 ≤ 127°
            if sg > 0: hi = min(hi, KNEE_SAFE)
            else: lo = max(lo, -KNEE_SAFE)
        out.append(max(lo, min(hi, a)))
    return out


# ============================================================ 3D 창 (별도 프로세스)
def viewer_proc(qin, qout, q0):
    sys.path.insert(0, QUAD)
    os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4")
    import mujoco, mujoco.viewer, sim
    m, _ = sim.build_model({})
    m.opt.gravity[:] = 0
    m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    d = mujoco.MjData(m)
    adr = [m.jnt_qposadr[m.joint(j[5]).id] for j in JOINTS]
    sides = [j[2] for j in JOINTS]
    wheels = [m.body(f"{L}_wheel_link").id for L in ("FL", "FR", "BL", "BR")]

    def set_q(q):
        for i, a in enumerate(q): d.qpos[adr[i]] = math.radians(sides[i] * a)

    def get_q():
        return clamp([math.degrees(d.qpos[adr[i]]) * sides[i] for i in range(8)])

    d.qpos[3] = 1; set_q(q0); d.qpos[2] = 0.3; mujoco.mj_kinematics(m, d)
    d.qpos[2] += 0.030 - min(d.xpos[b][2] for b in wheels)          # 시작 자세에서 바퀴가 바닥에 닿게 (그 뒤로 몸 고정)
    base = d.qpos[:7].copy(); mujoco.mj_forward(m, d)
    target, dragging, t_send = list(q0), False, 0.0
    v = mujoco.viewer.launch_passive(m, d)
    with v.lock():
        v.cam.lookat[:] = [0, -0.01, base[2] - 0.05]; v.cam.distance = 0.75; v.cam.azimuth = 150; v.cam.elevation = -18
    while v.is_running():
        try:
            while not qin.empty():
                x = qin.get_nowait()
                if x is None: v.close(); return
                target = x
        except Exception:
            pass
        with v.lock():
            if v.perturb.active:                       # 끄는 중: 관절 힘 빼고 따라오게
                d.ctrl[:8] = [d.qpos[a] for a in adr]
                for _ in range(10):
                    mujoco.mj_step(m, d)
                    d.qpos[:7] = base; d.qvel[:6] = 0
                q = get_q(); set_q(q)                      # 제한 밖으로 못 가게
                dragging = True
                if time.time() - t_send > 0.1: qout.put(q); t_send = time.time()
            else:
                if dragging:
                    target = get_q(); qout.put(target); dragging = False
                set_q(target); d.qvel[:] = 0; d.qpos[:7] = base
                mujoco.mj_forward(m, d)
        v.sync()
        time.sleep(0.01)
    qout.put("closed")


# ============================================================ 시리얼
class Link:
    def __init__(self, log):
        self.ser, self.ready, self.log, self.lock = None, False, log, threading.Lock()

    def open(self, port):
        import serial
        self.close()
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self.ready = False
        threading.Thread(target=self._rx, daemon=True).start()

    def close(self):
        if self.ser:
            try: self.ser.close()
            except Exception: pass
        self.ser, self.ready = None, False

    def _rx(self):
        buf = b""
        while self.ser:
            try:
                buf += self.ser.read(256)
            except Exception:
                self.log("! 시리얼 끊김"); self.ser = None; return
            while b"\n" in buf:
                ln, buf = buf.split(b"\n", 1)
                s = ln.replace(b"\x00", b"").decode("utf-8", "replace").strip()
                if s.startswith("@S,") and not self.ready:
                    self.ready = True; self.log("아두이노 준비됨")
                elif s and not s.startswith(("@Q", "@S", "@C")):
                    self.log("< " + s[:120])

    def send(self, line):
        if not (self.ser and self.ready): return False
        with self.lock:
            try:
                self.ser.write((line + "\n").encode()); return True
            except Exception:
                self.close(); return False


# ============================================================ 화면
class App:
    def __init__(self, root, port, qin, qout, ctx):
        self.root, self.qin, self.qout, self.ctx = root, qin, qout, ctx
        root.title("리깅 (관절 각도 · 3D 창에서 바퀴 끌기)")
        self.link = Link(self.log_ts)
        q0 = stance(START_H)
        self.qv = [tk.DoubleVar(value=round(a, 1)) for a in q0]
        self.wl, self.wr = tk.IntVar(value=0), tk.IntVar(value=0)
        self.dur = tk.DoubleVar(value=1.0)
        self.live = tk.BooleanVar(value=False)
        self.keys, self.playing, self.last_send, self.msgs = [], False, 0.0, []

        top = ttk.Frame(root, padding=6); top.pack(fill="x")
        self.port = tk.StringVar(value=port)
        ttk.Label(top, text="포트", font=FONT).pack(side="left")
        ttk.Entry(top, textvariable=self.port, width=14).pack(side="left", padx=4)
        ttk.Button(top, text="연결", command=self.connect).pack(side="left")
        ttk.Checkbutton(top, text="실시간 보내기 (움직이면 로봇도)", variable=self.live).pack(side="left", padx=12)
        ttk.Button(top, text="지금 자세 보내기", command=lambda: self.send_pose(force=True)).pack(side="left")
        ttk.Button(top, text="전부 힘 빼기", command=lambda: self.link.send("alloff")).pack(side="left", padx=6)
        ttk.Button(top, text="3D 창 다시", command=self.reopen_view).pack(side="left")
        self.status = ttk.Label(top, text="연결 안 됨", font=FONT_B); self.status.pack(side="right")

        mid = ttk.Frame(root, padding=6); mid.pack(fill="both", expand=True)
        left = ttk.Frame(mid); left.pack(side="left", fill="y")
        for leg in range(4):
            f = ttk.LabelFrame(left, text=LEGS[leg], padding=4); f.grid(row=leg // 2, column=leg % 2, padx=4, pady=4, sticky="n")
            for k in range(2):
                i = 2 * leg + k; nm, kr, sg, lo, hi, _ = JOINTS[i]
                ttk.Label(f, text=f"{'고관절' if k == 0 else '무릎'} ({nm}) °", font=FONT).pack(anchor="w")
                tk.Scale(f, variable=self.qv[i], from_=lo, to=hi, orient="horizontal", length=250, resolution=0.5,
                         command=lambda v_: self.on_slide()).pack()
        p = ttk.Frame(left); p.grid(row=2, column=0, columnspan=2, sticky="w", padx=4)
        ttk.Button(p, text="160 mm 자세", command=lambda: self.set_q(stance(160))).pack(side="left")
        ttk.Button(p, text="127 mm 자세", command=lambda: self.set_q(stance(127))).pack(side="left", padx=4)
        ttk.Button(p, text="왼쪽 → 오른쪽 복사", command=lambda: self.mirror(0)).pack(side="left", padx=4)
        ttk.Button(p, text="오른쪽 → 왼쪽 복사", command=lambda: self.mirror(1)).pack(side="left")
        w = ttk.LabelFrame(left, text="이 키프레임 동안 바퀴 (−255 ~ 255)", padding=4); w.grid(row=3, column=0, columnspan=2, sticky="we", padx=4, pady=4)
        for nm, var in (("왼", self.wl), ("오른", self.wr)):
            r = ttk.Frame(w); r.pack(fill="x")
            ttk.Label(r, text=nm, width=4, font=FONT).pack(side="left")
            tk.Scale(r, variable=var, from_=-255, to=255, orient="horizontal", length=330, resolution=5).pack(side="left")
        ttk.Button(w, text="바퀴 둘 다 0", command=lambda: (self.wl.set(0), self.wr.set(0))).pack(anchor="w")
        d = ttk.Frame(left); d.grid(row=4, column=0, columnspan=2, sticky="w", padx=4)
        ttk.Label(d, text="이전 키프레임에서 여기까지 걸리는 시간 s", font=FONT).pack(side="left")
        ttk.Spinbox(d, textvariable=self.dur, from_=0.1, to=10, increment=0.1, width=6).pack(side="left", padx=4)
        self.warn = ttk.Label(left, text="", foreground="#c0392b", font=FONT, wraplength=520); self.warn.grid(row=5, column=0, columnspan=2, sticky="w", padx=4)

        right = ttk.Frame(mid); right.pack(side="left", fill="both", expand=True, padx=8)
        ttk.Label(right, text="3D 창: 바퀴 더블클릭 → Ctrl + 오른쪽 드래그로 끌기 (관절이 따라옴)", font=FONT_B).pack(anchor="w")
        kf = ttk.LabelFrame(right, text="키프레임 (더블클릭 = 불러오기)", padding=4); kf.pack(fill="both", expand=True)
        self.lb = tk.Listbox(kf, height=18, width=70, font=("NanumSquare_ac", 10)); self.lb.pack(side="left", fill="both", expand=True)
        self.lb.bind("<Double-Button-1>", lambda e: self.load_key())
        kb = ttk.Frame(kf); kb.pack(side="left", fill="y", padx=4)
        for t, fn in (("추가", self.add_key), ("선택 바꾸기", self.replace_key), ("불러오기", self.load_key), ("지우기", self.del_key),
                      ("위로", lambda: self.move_key(-1)), ("아래로", lambda: self.move_key(1)),
                      ("처음부터 재생", lambda: self.play(0)), ("선택부터 재생", lambda: self.play(None)), ("정지", self.stop),
                      ("저장", self.save), ("열기", self.open_file)):
            ttk.Button(kb, text=t, command=fn, width=12).pack(pady=1)

        self.logw = tk.Text(root, height=6, font=("NanumSquare_ac", 10)); self.logw.pack(fill="x", padx=6, pady=4)
        self.root.after(50, self.tick)
        self.update_view()

    # ---------- 자세
    def cur(self):
        return [v.get() for v in self.qv]

    def set_q(self, q, send=True):
        for v, a in zip(self.qv, clamp(q)): v.set(round(a, 1))
        self.update_view()
        if send and self.live.get() and not self.playing: self.send_pose()

    def mirror(self, src):                       # 같은 몸 자세로 좌우 복사 (URDF 각은 좌우 부호가 반대)
        q = self.cur()
        for leg in (0, 2):
            for k in range(2):
                a, b = 2 * leg + k, 2 * (leg + 1) + k
                if src == 0: q[b] = -q[a]
                else: q[a] = -q[b]
        self.set_q(q)

    def on_slide(self):
        self.update_view()
        if self.live.get() and not self.playing: self.send_pose()

    def update_view(self, q=None):
        q = self.cur() if q is None else q
        bad = check(q)
        self.warn.config(text=("!! " + " · ".join(bad)) if bad else "")
        try: self.qin.put(list(q))
        except Exception: pass

    def reopen_view(self):
        self.qin, self.qout = self.ctx.Queue(), self.ctx.Queue()
        self.ctx.Process(target=viewer_proc, args=(self.qin, self.qout, self.cur()), daemon=True).start()

    # ---------- 로봇
    def connect(self):
        try:
            self.link.open(self.port.get()); self.log_ts(f"{self.port.get()} 열었음, 아두이노 켜지는 중…")
        except Exception as e:
            messagebox.showerror("연결 실패", f"{e}\n\nservo_gui.py 가 같은 포트를 쓰고 있으면 먼저 닫아 주세요.")

    def send_pose(self, q=None, force=False):
        q = self.cur() if q is None else q
        if not force and time.time() - self.last_send < 0.05: return
        self.last_send = time.time()
        self.link.send("q " + " ".join(f"{v:.1f}" for v in clamp(q)))

    def tick(self):
        self.status.config(text="준비됨" if self.link.ready else ("아두이노 켜지는 중…" if self.link.ser else "연결 안 됨"))
        try:
            last = None
            while not self.qout.empty():
                x = self.qout.get_nowait()
                if x == "closed": self.log_ts("3D 창 닫힘 (다시 열기: 3D 창 다시)")
                else: last = x
            if last is not None and not self.playing:   # 3D 창에서 끈 결과 → 슬라이더 (창에는 다시 안 보냄)
                for v, a in zip(self.qv, last): v.set(round(a, 1))
                self.warn.config(text=("!! " + " · ".join(check(last))) if check(last) else "")
                if self.live.get(): self.send_pose()
        except Exception:
            pass
        while self.msgs:
            self.logw.insert("end", self.msgs.pop(0) + "\n"); self.logw.see("end")
        self.root.after(50, self.tick)

    def log_ts(self, s):
        self.msgs.append(time.strftime("%H:%M:%S ") + s)

    # ---------- 키프레임
    def key_now(self):
        return dict(t=round(self.dur.get(), 2), q=[round(a, 1) for a in self.cur()], wl=self.wl.get(), wr=self.wr.get())

    def key_text(self, i, k):
        w = f"  바퀴 {k['wl']:+d}/{k['wr']:+d}" if (k["wl"] or k["wr"]) else ""
        return f"{i + 1:2d}. {k['t']:.1f}s  " + " ".join(f"{a:+.0f}" for a in k["q"]) + w

    def refresh(self, sel=None):
        self.lb.delete(0, "end")
        for i, k in enumerate(self.keys): self.lb.insert("end", self.key_text(i, k))
        if sel is not None and 0 <= sel < len(self.keys): self.lb.selection_set(sel); self.lb.see(sel)

    def sel(self):
        s = self.lb.curselection(); return s[0] if s else None

    def add_key(self):
        i = self.sel(); i = len(self.keys) if i is None else i + 1
        self.keys.insert(i, self.key_now()); self.refresh(i)

    def replace_key(self):
        i = self.sel()
        if i is not None: self.keys[i] = self.key_now(); self.refresh(i)

    def load_key(self):
        i = self.sel()
        if i is None: return
        k = self.keys[i]
        self.wl.set(k["wl"]); self.wr.set(k["wr"]); self.dur.set(k["t"])
        self.set_q(k["q"], send=False)
        if self.live.get(): self.send_pose(force=True)

    def del_key(self):
        i = self.sel()
        if i is not None: del self.keys[i]; self.refresh(min(i, len(self.keys) - 1))

    def move_key(self, dv):
        i = self.sel()
        if i is None or not (0 <= i + dv < len(self.keys)): return
        self.keys[i], self.keys[i + dv] = self.keys[i + dv], self.keys[i]; self.refresh(i + dv)

    def play(self, start):
        if self.playing or not self.keys: return
        if not self.link.ready:
            messagebox.showinfo("재생", "로봇이 연결 안 됐어요 (3D 창만 움직입니다)")
        i0 = 0 if start == 0 else (self.sel() or 0)
        self.playing = True
        threading.Thread(target=self._play, args=(i0,), daemon=True).start()

    def _play(self, i0):
        q = self.cur() if i0 == 0 else list(self.keys[i0 - 1]["q"])
        self.log_ts(f"재생 {i0 + 1}번부터")
        try:
            for i in range(i0, len(self.keys)):
                k = self.keys[i]; T = max(0.05, k["t"]); t0 = time.time(); tw = 0
                self.root.after(0, lambda j=i: self.refresh(j))
                while self.playing:
                    a = min(1.0, (time.time() - t0) / T)
                    qq = [q[j] + a * (k["q"][j] - q[j]) for j in range(8)]
                    self.link.send("q " + " ".join(f"{v:.1f}" for v in clamp(qq)))
                    if (k["wl"] or k["wr"]) and time.time() - tw > 0.2:
                        self.link.send(f"wh {k['wl']} {k['wr']} 300"); tw = time.time()
                    self.qin.put(qq)
                    if a >= 1: break
                    time.sleep(0.05)
                if not self.playing: break
                if k["wl"] or k["wr"]:
                    nxt = self.keys[i + 1] if i + 1 < len(self.keys) else None
                    if not nxt or not (nxt["wl"] or nxt["wr"]): self.link.send("wh 0 0 0")
                q = list(k["q"])
        finally:
            self.link.send("wh 0 0 0")
            self.playing = False
            self.root.after(0, lambda: self.set_q(q, send=False))
            self.log_ts("재생 끝")

    def stop(self):
        self.playing = False; self.link.send("wh 0 0 0"); self.log_ts("정지")

    def save(self):
        os.makedirs(RIG_DIR, exist_ok=True)
        p = filedialog.asksaveasfilename(initialdir=RIG_DIR, defaultextension=".json", filetypes=[("rig", "*.json")],
                                         initialfile=time.strftime("rig_%m%d_%H%M.json"))
        if p:
            json.dump(dict(joints=[j[0] for j in JOINTS], keys=self.keys), open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
            self.log_ts("저장 " + p)

    def open_file(self):
        p = filedialog.askopenfilename(initialdir=RIG_DIR if os.path.isdir(RIG_DIR) else HERE, filetypes=[("rig", "*.json")])
        if p:
            ks = json.load(open(p, encoding="utf-8"))["keys"]
            if ks and "q" not in ks[0]:
                messagebox.showerror("열기", "예전 (y · h) 형식 파일이에요"); return
            self.keys = ks; self.refresh(0); self.log_ts("열기 " + p)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    a = ap.parse_args()
    ctx = mp.get_context("spawn")                 # tk 와 MuJoCo OpenGL 을 다른 프로세스로
    qin, qout = ctx.Queue(), ctx.Queue()
    ctx.Process(target=viewer_proc, args=(qin, qout, stance(START_H)), daemon=True).start()
    root = tk.Tk()
    app = App(root, a.port, qin, qout, ctx)

    def bye():
        app.stop(); app.link.close()
        try: app.qin.put(None)
        except Exception: pass
        root.destroy()
    root.protocol("WM_DELETE_WINDOW", bye)
    root.mainloop()
