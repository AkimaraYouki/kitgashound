"""PC 가짜 로봇: ESP32 펌웨어와 같은 제어 코드(libqc.so)를 MuJoCo 에서 실시간으로 돌리고 Wi-Fi 와 같은 TCP 한 줄 프로토콜로 연다.
안드로이드 앱(android_app)을 실기 없이 시험할 때 씀. 블루투스 경보 채널은 없음 (경보는 Wi-Fi 로도 같이 감).

  cd ~/arduino_quad && QUAD_ROBOT=robot_dynamic2 python3 arduino/sil/robot_server.py demo --view
  앱 연결 주소: 에뮬레이터면 10.0.2.2:3333, 같은 공유기의 휴대폰이면 이 PC 의 IP:3333.
처음엔 펌웨어처럼 대기 모드. 앱에서 대회 코스 주행(M,C)·미로(M,Z)·수동(M,M) 을 누르면 움직임.
펌웨어만 처리하는 명령(T 원시값, X 간섭 점검, B 통신 상태, C,S 저장)은 여기서 펌웨어와 같은 형식으로 답함.
"""
import argparse
import ctypes
import math
import os
import selectors
import socket
import sys
import time

os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)
import numpy as np  # noqa: E402
from sil import lib, D2, D3, D5, D8  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("course", nargs="?", default="demo", help="courses.py 코스 이름 (기본: 교실 시연 코스 demo)")
    ap.add_argument("--port", type=int, default=3333)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--view", action="store_true", help="MuJoCo 창 띄움")
    a = ap.parse_args()

    import mujoco
    import sim
    import footloop as fl
    import vsensors as VS
    import courses as CO
    import climb as CL
    import mission as MS
    from sensor_test import stance_reset, settle

    L = lib()
    L.qc_telemetry.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
    L.qc_cmd.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    L.qc_cmd.restype = ctypes.c_int
    rng = np.random.default_rng(a.seed)
    world = CO.courses()[a.course]
    gas = world.get("gas")
    m, _ = sim.build_model({"wheel_drive": True, "self_collision": True}, edit=lambda s: CO.add_to_spec(s, world))
    vs = VS.VirtualSensors(m, tune=dict(gas_sigma=0.25), gas_sources=[gas] if gas else [])
    d = mujoco.MjData(m)
    stance_reset(m, d, MS.RIDE_H, fl.KNEES_ALL_BACK)
    d.qpos[0], d.qpos[1] = world["start"][:2]
    qq = np.zeros(4)
    mujoco.mju_axisAngle2Quat(qq, np.array([0, 0, 1.0]), world["start"][2])
    d.qpos[3:7] = qq
    mujoco.mj_forward(m, d)
    settle(m, d, 0.5)
    base = m.body("base_link").id
    wheel_dofs = [m.jnt_dofadr[m.joint(f"{Lg}_wheel").id] for Lg in CL.LEGS]
    R_bi = d.xmat[base].reshape(3, 3).T @ d.xmat[vs.imu].reshape(3, 3)
    dyn = CO.Dyn(world) if world.get("dyn") else None
    dyn_ids = [m.body_mocapid[m.body(f"dyn{i}").id] for i in range(len(world.get("dyn", [])))]
    R = L.qc_new(0)                                     # 펌웨어처럼 주행 자세·대기로 켬

    ts = m.opt.timestep
    nleg, nctl, nimu = round(0.02 / ts), round((1 / 15) / ts), max(1, round(0.005 / ts))
    ntel = round(0.2 / ts)
    bias = rng.normal(0, MS.NOISE["gyro_bias"])
    vel6, q8, w3 = np.zeros(6), D8(), D3()
    buf = ctypes.create_string_buffer(256)
    us_last = [float("nan")] * 5
    ir = [0.0, 0.0]
    mq_last = [0.0, 0.0]
    acc_g, gyr_d = np.zeros(3), np.zeros(3)

    sel = selectors.DefaultSelector()
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", a.port))
    srv.listen(1)
    srv.setblocking(False)
    sel.register(srv, selectors.EVENT_READ, "srv")
    cli = {"sock": None, "buf": b"", "rx": 0, "tx": 0}

    def say(s):
        print("  ←", s) if not s.startswith("T,") else None
        if cli["sock"] is not None:
            try:
                cli["sock"].sendall((s + "\n").encode("utf-8"))
                cli["tx"] += 1
            except OSError:
                drop()

    def drop():
        if cli["sock"] is not None:
            try:
                sel.unregister(cli["sock"])
                cli["sock"].close()
            except Exception:
                pass
            print("[앱 연결 끊김]")
        cli["sock"] = None

    def cm(v):
        return -1 if v != v else int(round(v * 100))

    def handle(line):
        print("  →", line)
        p = line.strip()
        if not p:
            return
        if p[0] == "T":
            say("RAW,%d,%d,%d,%d,%d,%d,%d,%.0f,%.0f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f" % (
                *[cm(v) for v in us_last], int(3600 - 2400 * ir[0]), int(3600 - 2400 * ir[1]), mq_last[0], mq_last[1], *acc_g, *gyr_d))
        elif p[0] == "X":
            if L.qc_get(R, 99) if False else True:
                for k in range(5):
                    v = cm(us_last[k])
                    say(f"XT,{k},alone_cm={v},miss=0/7,after_cm={v},miss=0/7,OK")
        elif p[0] == "B":
            say(f"NET,ip=127.0.0.1(sim),wifi_client={1 if cli['sock'] else 0},rx={cli['rx']},tx={cli['tx']},bt_client=0,bt_alarm_tx=0,pending=0")
        elif p[0] == "C" and (p[1:2] == "S" or p[2:3] == "S"):
            say("ACK,C,S")
        elif not L.qc_cmd(R, p.encode()):
            say(f"ERR,unknown,{p[0]}")

    viewer = None
    if a.view:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(m, d)
    print(f"[가짜 로봇] 코스 {a.course}, TCP 0.0.0.0:{a.port} 대기 (에뮬레이터는 10.0.2.2:{a.port})")
    say("READY,QUAD-SIM (PC 시뮬레이터)")
    k = 0
    wall0 = time.perf_counter()
    while True:
        # 소켓 (시뮬 시간을 벽시계에 맞추면서 틈틈이)
        for key, _ in sel.select(timeout=0):
            if key.data == "srv":
                c, addr = srv.accept()
                drop()
                c.setblocking(False)
                c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                cli.update(sock=c, buf=b"")
                sel.register(c, selectors.EVENT_READ, "cli")
                print(f"[앱 연결] {addr}")
                L.qc_cmd(R, b"C,A")                     # 펌웨어: 새 연결이면 설정 보냄
            else:
                try:
                    data = key.fileobj.recv(4096)
                except OSError:
                    data = b""
                if not data:
                    drop()
                    continue
                cli["rx"] += len(data)
                cli["buf"] += data
                while b"\n" in cli["buf"]:
                    ln, cli["buf"] = cli["buf"].split(b"\n", 1)
                    handle(ln.decode("utf-8", "replace").strip("\r"))
        t = k * ts
        lag = t - (time.perf_counter() - wall0)
        if lag > 0.004:
            time.sleep(min(lag, 0.01))
            continue
        if k % nleg == 0:
            ir = [vs.ir_read(d, key)[1] for key in VS.IR]
            L.qc_tick50(R, t, 0.02, D2(*ir), q8, w3)
            d.ctrl[:8] = list(q8)
            d.ctrl[8:12] = [-w3[0], -w3[1], -w3[0], -w3[1]]
            m.dof_frictionloss[wheel_dofs] = CL.CT["wheel_hold"] if w3[2] else 0.005
        if k % nctl == 0:
            us = []
            for key in VS.US:
                r_ = vs.ultrasonic(d, key)[0]
                if r_ is not None:
                    r_ = None if rng.random() < MS.NOISE["us_drop"] else r_ + rng.normal(0, MS.NOISE["us_sigma"])
                us.append(float("nan") if r_ is None else r_)
            us_last = us
            ir = [vs.ir_read(d, key)[1] for key in VS.IR]
            mqd = vs.mq2(d, 1 / 15)
            mq_last = (list(mqd.values()) + [0.0, 0.0])[:2]
            L.qc_tick15(R, t, 1 / 15, D5(*us), D2(*ir), max(mqd.values()) if mqd else 0.0, w3)
            d.ctrl[8:12] = [-w3[0], -w3[1], -w3[0], -w3[1]]
            if dyn is not None:
                Rm = d.xmat[base].reshape(3, 3)
                for mid, pos in zip(dyn_ids, dyn.step(t, 1 / 15, d.xpos[base][:2].copy(), math.atan2(-Rm[0, 1], Rm[1, 1]))):
                    if pos is not None:
                        d.mocap_pos[mid] = pos
            while L.qc_pop(buf, 256):
                say(buf.value.decode("utf-8", "replace"))
        if k % ntel == 0:
            L.qc_telemetry(R, buf, 256)
            say(buf.value.decode())
            if viewer is not None:
                if not viewer.is_running():
                    break
                viewer.sync()
        if k % nimu == 0:
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, vs.imu, vel6, 1)
            gz = vel6[2] + bias + rng.normal(0, MS.NOISE["gyro_sigma"])
            up_l = d.xmat[vs.imu].reshape(3, 3)[2, :] + rng.normal(0, 0.003, 3)
            gb, ab = R_bi @ np.array([vel6[0], vel6[1], gz]), R_bi @ up_l
            acc_g, gyr_d = ab, np.degrees(gb)
            L.qc_imu(R, D3(*gb), D3(*ab), nimu * ts)
        mujoco.mj_step(m, d)
        k += 1


if __name__ == "__main__":
    main()
