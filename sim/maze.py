"""미로 코스 — 0.5 m 칸 완전 미로 (모든 칸 연결, 순환 없음 → 오른손 법칙으로 출구 도달 보장).

  python3 maze.py            → 미로 ASCII 출력 + out_<robot>/maze_map.png
칸 (c, r): c = 0..COLS-1 (x 방향, 동쪽 +), r = 0..ROWS-1 (y 방향, 북쪽 +). 칸 (0, 0) 중심 = 월드 원점.
입구 = 칸 (0, 0) 남쪽, 출구 = 칸 (COLS-1, ROWS-1) 북쪽. 벽 geom 이름은 wall_* (센서 반사율·충돌 판정에 씀).
"""
import os, random
import numpy as np

# ============================== TUNE ==============================
CELL = 0.50        # m   칸 크기 (통로 폭 0.48 m, 로봇 폭 약 0.17 m)
COLS, ROWS = 5, 4
WALL_T = 0.02      # m   벽 두께
WALL_H = 0.30      # m   벽 높이 (초음파 높이 약 0.15 m 보다 높게)
SEED = 7


def generate(cols=COLS, rows=ROWS, seed=SEED):
    """DFS 로 완전 미로. h[r][c] = y = r 경계(칸 행 r-1 과 r 사이)의 c 칸 벽, v[r][c] = x = c 경계의 r 행 벽."""
    rng = random.Random(seed)
    h = [[True] * cols for _ in range(rows + 1)]
    v = [[True] * (cols + 1) for _ in range(rows)]
    seen = [[False] * cols for _ in range(rows)]
    stack = [(0, 0)]
    seen[0][0] = True
    while stack:
        c, r = stack[-1]
        nb = [(dc, dr) for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1))
              if 0 <= c + dc < cols and 0 <= r + dr < rows and not seen[r + dr][c + dc]]
        if not nb:
            stack.pop()
            continue
        dc, dr = rng.choice(nb)
        if dc == 1:
            v[r][c + 1] = False
        elif dc == -1:
            v[r][c] = False
        elif dr == 1:
            h[r + 1][c] = False
        else:
            h[r][c] = False
        seen[r + dr][c + dc] = True
        stack.append((c + dc, r + dr))
    h[0][0] = False                 # 입구
    h[rows][cols - 1] = False       # 출구
    return dict(h=h, v=v, cols=cols, rows=rows)


def cell_center(c, r):
    return np.array([c * CELL, r * CELL])


def segments(mz):
    """이어진 벽을 합친 상자 목록 [(이름, 중심 xyz, 반크기 xyz)]."""
    x0, y0 = -CELL / 2, -CELL / 2
    out = []
    for r, row in enumerate(mz["h"]):
        c = 0
        while c < len(row):
            if row[c]:
                c1 = c
                while c1 + 1 < len(row) and row[c1 + 1]:
                    c1 += 1
                xa, xb = x0 + c * CELL - WALL_T / 2, x0 + (c1 + 1) * CELL + WALL_T / 2
                out.append((f"wall_h{r}_{c}", [(xa + xb) / 2, y0 + r * CELL, WALL_H / 2], [(xb - xa) / 2, WALL_T / 2, WALL_H / 2]))
                c = c1 + 1
            else:
                c += 1
    for c in range(mz["cols"] + 1):
        r = 0
        while r < mz["rows"]:
            if mz["v"][r][c]:
                r1 = r
                while r1 + 1 < mz["rows"] and mz["v"][r1 + 1][c]:
                    r1 += 1
                ya, yb = y0 + r * CELL - WALL_T / 2, y0 + (r1 + 1) * CELL + WALL_T / 2
                out.append((f"wall_v{c}_{r}", [x0 + c * CELL, (ya + yb) / 2, WALL_H / 2], [WALL_T / 2, (yb - ya) / 2, WALL_H / 2]))
                r = r1 + 1
            else:
                r += 1
    return out


def add_to_spec(spec, mz, gas=None):
    import mujoco
    for name, pos, half in segments(mz):
        g = spec.worldbody.add_geom()
        g.name, g.type, g.pos, g.size = name, mujoco.mjtGeom.mjGEOM_BOX, pos, half
        g.rgba = [0.82, 0.83, 0.86, 1]
    if gas is not None:
        v = spec.worldbody.add_geom()
        v.name, v.type, v.size, v.pos = "vis_gas", mujoco.mjtGeom.mjGEOM_CYLINDER, [0.07, 0.003, 0], [gas[0], gas[1], 0.003]
        v.rgba, v.contype, v.conaffinity = [0.95, 0.55, 0.15, 1], 0, 0


def exit_point(mz, beyond=0.30):
    """출구 바깥 가스원 위치 (출구 칸 북쪽 벽 선에서 beyond m 더 북쪽)."""
    c = cell_center(mz["cols"] - 1, mz["rows"] - 1)
    return np.array([c[0], c[1] + CELL / 2 + beyond])


def ascii(mz):
    lines = []
    for r in range(mz["rows"], -1, -1):
        lines.append("+" + "".join(("---" if mz["h"][r][c] else "   ") + "+" for c in range(mz["cols"])))
        if r > 0:
            rr = r - 1
            lines.append("".join(("|" if mz["v"][rr][c] else " ") + "   " for c in range(mz["cols"])) + ("|" if mz["v"][rr][mz["cols"]] else " "))
    return "\n".join(lines)


def draw(ax, mz, color="#14182B"):
    for name, pos, half in segments(mz):
        ax.add_patch(__import__("matplotlib.patches", fromlist=["Rectangle"]).Rectangle(
            (pos[0] - half[0], pos[1] - half[1]), 2 * half[0], 2 * half[1], color=color, lw=0))


if __name__ == "__main__":
    mz = generate()
    print(ascii(mz))
    print(len(segments(mz)), "개 벽 상자")
