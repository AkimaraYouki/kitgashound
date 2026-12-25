"""강아지형(무릎 전부 뒤) 앞다리 발끝 작업영역 — 발끝 (y, z) 격자마다 실제 메시 충돌 검사.

  QUAD_ROBOT=robot_dynamic2 ~/.placo-env/bin/python front_workspace.py   → out_<robot>/front_ws_dog.npz
앞다리(FL·FR) 를 발끝 위치에 IK(무릎 뒤)로 놓고, 몸통 전체 + 같은 쪽 뒷다리(서 있는 자세)와 부딪히는지.
결합부(영점에서 이미 닿은 고관절 서보 마운트) 는 leg_clearance.mated_pairs() 로 뺌.
"""
import os, sys
from multiprocessing import Pool
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import footloop as fl  # noqa: E402
import leg_clearance as LC  # noqa: E402

YS = np.arange(-0.120, 0.1201, 0.005)
ZS = np.arange(-0.195, -0.0649, 0.005)
_MATED = None


def init(mated):
    global _MATED
    _MATED = mated
    LC.setup()


def row(args):
    """z 한 줄: (FL 충돌, FR 충돌, FL 최소거리, FR 최소거리) for every y."""
    z, h_rear = args
    S = LC.setup()
    out = []
    for y in YS:
        res = []
        for leg in ("FL", "FR"):
            q8 = fl.stance(h_rear, fl.KNEES_ALL_BACK)
            k = ["FL", "FR", "BL", "BR"].index(leg)
            q8[2 * k], q8[2 * k + 1] = fl.ik(float(y), float(z), +1)
            LC.place(q8)
            hit, dmin = False, 1.0
            for a, b in S["pairs"]:
                if (a, b) in _MATED:
                    continue
                la, lb = S["owner"][a][0], S["owner"][b][0]
                if leg not in (la, lb):
                    continue
                if LC.collide(a, b):
                    hit, dmin = True, 0.0
                    break
            if not hit:   # 근처 쌍만 거리 (몸통과 이 다리)
                for a, b in S["pairs"]:
                    if (a, b) in _MATED or leg not in (S["owner"][a][0], S["owner"][b][0]):
                        continue
                    dmin = min(dmin, LC.distance(a, b))
                    if dmin < 0.002:
                        break
            res += [hit, dmin]
        out.append(res)
    return out


def main():
    mated = LC.mated_pairs()
    with Pool(16, initializer=init, initargs=(mated,)) as pool:
        rows = pool.map(row, [(z, 0.170) for z in ZS])
    A = np.array(rows, dtype=float)          # (nz, ny, 4)
    np.savez(os.path.join(HERE, f"out_{LC.ROBOT}", "front_ws_dog.npz"), ys=YS, zs=ZS,
             hitFL=A[..., 0] > 0.5, hitFR=A[..., 2] > 0.5, dFL=A[..., 1], dFR=A[..., 3])
    free = (A[..., 0] < 0.5) & (A[..., 2] < 0.5)
    print("y 열 (mm):", " ".join(f"{y*1000:+.0f}" for y in YS[::4]))
    for i, z in enumerate(ZS):
        line = "".join("." if free[i, j] else ("L" if A[i, j, 0] > 0.5 and A[i, j, 2] < 0.5 else ("R" if A[i, j, 0] < 0.5 else "X")) for j in range(len(YS)))
        print(f"z {z*1000:+5.0f}  {line}")
    print("기호: . 충돌 없음, L 왼쪽만, R 오른쪽만, X 양쪽 (발끝 위치: 가로 y -120→+120 mm, 앞 = +)")


if __name__ == "__main__":
    main()
