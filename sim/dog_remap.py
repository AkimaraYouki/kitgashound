"""강아지형 낮은 높이 보행: 앞다리 발끝 루프를 충돌 없는 영역(front_workspace.py) 안으로 앞으로 옮기고·보폭 줄임.

  QUAD_ROBOT=robot_dynamic2 python3 dog_remap.py [gaits_dog.json]     → out_<robot>/dog_remap.json
높이 h (5 mm 간격) · 명령마다: 앞다리 발끝 y' = ȳ + c + s·(y − ȳ), s 를 가장 크게(보폭 덜 줄게), 그다음 c 를 가장 작게.
판정: 발끝 점이 둘러싼 격자 4 점 모두 '충돌 없음' + y 로 MARGIN 만큼 더 여유.
"""
import json, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim  # noqa: E402
import footloop as fl  # noqa: E402

MARGIN = 0.005
HS = np.round(np.arange(0.090, 0.1851, 0.005), 3)
SS = np.round(np.arange(1.0, 0.249, -0.05), 2)
CS = np.round(np.arange(0.0, 0.1001, 0.005), 3)


def free_grid():
    W = np.load(os.path.join(sim.OUT, "front_ws_dog.npz"))
    ys, zs = W["ys"], W["zs"]
    free = ~(W["hitFL"] | W["hitFR"])
    k = int(round(MARGIN / (ys[1] - ys[0])))
    fr = free.copy()
    for s in range(1, k + 1):          # y 로 MARGIN 만큼 침식
        fr[:, s:] &= free[:, :-s]
        fr[:, :-s] &= free[:, s:]
    # 점 (y,z) 가 들어 있는 칸의 네 모서리 모두 자유 = 칸 자유
    cell = fr[:-1, :-1] & fr[1:, :-1] & fr[:-1, 1:] & fr[1:, 1:]
    return ys, zs, cell


def ok_points(Y, Z, grid):
    """여러 점 한꺼번에 판정 (numpy)."""
    ys, zs, cell = grid
    below = Z < zs[0]
    out = (Y < ys[0]) | (Y > ys[-1]) | (Z > zs[-1])
    i = np.clip(np.searchsorted(zs, Z) - 1, 0, len(zs) - 2)
    j = np.clip(np.searchsorted(ys, Y) - 1, 0, len(ys) - 2)
    good = cell[i, j] & ~out
    return good | below


def fit(F, cmd, h, grid):
    """높이 h 에서 앞다리 (s, c). 불가능하면 (0, 0)."""
    dz = h - F.h_nom[cmd]
    P = F.loops[cmd][:, :2]                      # (N, 2 앞다리, 2)
    ym = np.asarray(F.ymean[cmd][:2])
    Z = (P[..., 1] - dz).ravel()
    for s in SS:
        base = ym + s * (P[..., 0] - ym)         # (N, 2)
        for c in CS:
            if ok_points((base + c).ravel(), Z, grid).all():
                return float(s), float(c)
    return 0.0, 0.0


def table(F, grid, hs=HS):
    out = {}
    for cmd in F.loops:
        rows = {"h": [], "s": [], "c": []}
        for h in hs:
            s, c = fit(F, cmd, h, grid)
            rows["h"].append(float(h)); rows["s"].append(s); rows["c"].append(c)
        out[cmd] = rows
    return out


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else "gaits.json"
    F = fl.load(os.path.join(sim.OUT, src))
    out = table(F, free_grid())
    for cmd, rows in out.items():
        print(cmd, " ".join(f"{h*1000:.0f}:{'X' if s == 0 else f'{s:.2f}/{c*1000:+.0f}'}" for h, s, c in zip(rows["h"], rows["s"], rows["c"])))
    json.dump(out, open(os.path.join(sim.OUT, "dog_remap.json"), "w"), indent=1)
    print(f"wrote dog_remap.json from {src}  (높이:보폭배율/앞이동mm, X = 불가)")


if __name__ == "__main__":
    main()
