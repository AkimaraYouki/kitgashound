"""정강이 리밋 스위치 레버가 벽에 얼마나 눌리는지 — 주행 자세 vs 걷기 자세 앞면 그림 (export 20, limit_*_open / _closed 좌표틀).

  cd ~/arduino_quad && python3 switch_profile.py [--shift MM] → docs/발표자료/스위치_레버_눌림.png
레버를 뺀 단단한 부품(정강이 부품 + 바퀴)의 앞끝을 높이별로 광선으로 재고, 높은 벽(60 mm)이 그 앞끝에서 멈출 때
레버 끝이 open → closed 움직임의 몇 % 까지 밀리는지 계산. --shift 는 스위치를 누르는 방향으로 그만큼 앞으로 옮겨 본 값.
"""
import argparse
import os
import sys

os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np  # noqa: E402

WALL_H = 0.060          # m  벽(턱) 높이 — 이 아래 단단한 부품 앞끝에서 벽이 멈춤
STANCES = [(None, "주행 자세 (고관절→바퀴축 92 mm)"), (0.16, "걷기 자세 (160 mm)")]


def measure(h, shift=0.0):
    import mujoco
    import sim
    import footloop as fl
    import mission as MS
    from sensor_test import stance_reset
    m, _ = sim.build_model({"wheel_drive": True, "self_collision": True})
    if shift:
        for s in ("left", "right"):
            o, c = m.body(f"limit_{s}_open").id, m.body(f"limit_{s}_closed").id
            e = m.body_pos[o] - m.body_pos[c]
            e /= np.linalg.norm(e)
            m.body_pos[o] += e * shift
            m.body_pos[c] += e * shift
    d = mujoco.MjData(m)
    stance_reset(m, d, h or MS.RIDE_H, fl.KNEES_ALL_BACK)
    mujoco.mj_forward(m, d)
    sh, wl = m.body("FL_shin").id, m.body("FL_wheel_link").id
    rigid = [g for g in range(m.ngeom) if m.geom_bodyid[g] in (sh, wl) and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
             and m.mesh(m.geom_dataid[g]).name != "micro_limit_switch"]
    wheel = [g for g in rigid if m.geom_bodyid[g] == wl]
    x0 = float(d.xpos[wl][0])

    def front(geoms, z):
        best = None
        for x in np.linspace(x0 - 0.03, x0 + 0.03, 61):
            for g in geoms:
                r = mujoco.mj_rayMesh(m, d, g, np.array([x, 0.4, z]), np.array([0.0, -1.0, 0.0]))
                if r >= 0:
                    best = 0.4 - r if best is None else max(best, 0.4 - r)
        return best
    zs = np.arange(0.0, 0.0605, 0.001)
    wf = max(v for v in (front(wheel, z) for z in zs) if v is not None)
    prof = [(z, front(rigid, z)) for z in zs]
    prof = [(z * 1000, (y - wf) * 1000) for z, y in prof if y is not None]
    tip = {s: d.xpos[m.body(f"limit_left_{s}").id] for s in ("open", "closed")}
    tip = {s: ((p[1] - wf) * 1000, p[2] * 1000) for s, p in tip.items()}
    stop = max(y for z, y in prof if z <= WALL_H * 1000)
    pct = (tip["open"][0] - stop) / (tip["open"][0] - tip["closed"][0]) * 100
    return prof, tip, stop, pct


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--shift", type=float, default=0.0, help="mm, 스위치를 누르는 방향으로 앞으로 옮겨 봄")
    ap.add_argument("--out", default=os.path.join(HERE, "docs", "발표자료", "스위치_레버_눌림.png"))
    a = ap.parse_args()
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager as fm
    for nm in ("Noto Sans CJK KR", "Noto Sans CJK JP"):
        if nm in {f.name for f in fm.fontManager.ttflist}:
            plt.rcParams["font.family"] = nm
            break
    NAVY, ORANGE, INK = "#3D5888", "#C55A11", "#262626"
    fig, axs = plt.subplots(1, 2, figsize=(11, 5.2), sharey=True)
    for ax, (h, title) in zip(axs, STANCES):
        prof, tip, stop, pct = measure(h, a.shift / 1000)
        print(f"{title}: 레버 끝 open {tip['open'][0]:+.2f} mm (높이 {tip['open'][1]:.1f}), closed {tip['closed'][0]:+.2f} mm, "
              f"벽 멈춤 {stop:+.2f} mm → 움직임의 {pct:.0f} %")
        z, y = zip(*prof)
        ax.fill_betweenx(z, -12, y, color=NAVY, alpha=0.18, lw=0)
        ax.plot(y, z, color=NAVY, lw=1.8, label="정강이·바퀴 앞끝 (레버 제외)")
        ax.axvline(stop, color=INK, lw=1.2, ls="--")
        ax.text(stop + 0.25, 57, f"벽 ({WALL_H * 1000:.0f} mm) 이\n여기서 멈춤", color=INK, fontsize=10, va="top")
        (xo, zo), (xc, zc) = tip["open"], tip["closed"]
        ax.annotate("", xy=(xc, zc), xytext=(xo, zo), arrowprops=dict(arrowstyle="->", color=ORANGE, lw=1.8))
        ax.plot([xo], [zo], "o", mfc="white", mec=ORANGE, mew=2, ms=8, label="레버 끝 (안 눌림)")
        ax.plot([xc], [zc], "o", color=ORANGE, ms=8, label="레버 끝 (끝까지 눌림)")
        ax.text(xo + 0.3, zo - 4.5, f"움직임의\n{pct:.0f} % 눌림", color=ORANGE, fontsize=12, fontweight="bold")
        ax.set_title(title, fontsize=12, color=INK)
        ax.set_xlim(-8, 9)
        ax.set_ylim(15, 60)
        ax.set_xlabel("바퀴 앞끝 기준 앞쪽 거리 (mm)")
        ax.grid(color="#DDDDDD", lw=0.6)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
    axs[0].set_ylabel("바닥 위 높이 (mm)")
    axs[0].legend(loc="lower left", fontsize=9, frameon=False)
    sub = f" — 스위치 {a.shift:.1f} mm 앞으로" if a.shift else ""
    fig.suptitle(f"높은 턱에 닿을 때 레버가 얼마나 눌리나 (export 20{sub})", fontsize=13, color=INK)
    fig.tight_layout()
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    fig.savefig(a.out, dpi=160)
    print("→", a.out)


if __name__ == "__main__":
    main()
