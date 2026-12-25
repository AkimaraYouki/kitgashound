"""다리 관절 애니메이션 (pygame) — analyze.py 결과를 재생.

  python3 play.py
  python3 play.py --record videos/leg_height_range.mp4 --seconds 16    # 자동 왕복 녹화 (창 없이, 키 안내 줄 숨김)
키:  N 각도·치수 표기 켜기/끄기 (θ1 수직→허벅지, θ2 허벅지 연장선→정강이, 사이각, h, 지면)
     A 자동(Z 축 조건 경로 왕복)   E 자동 범위: 안전 범위 ↔ ±85° (충돌 장면 보기)
     M 수동   ←/→ 고관절 θ1   ↑/↓ 무릎 θ2   Z  Z 축 조건(θ2 = -2θ1) 켜기/끄기
     Space 일시정지   R 영점   S 스크린샷   Q/Esc 종료
빨강 = 부딪히는 부품, 점선 = Z 축, 초록 점 = 바퀴축.  충돌 판정은 analyze.py 결과 조회 (경로 0.25°, 지도 2°).
"""
import argparse, json, math, os, subprocess, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
W, H = 1180, 820
SCALE = 2.6            # px / mm
ORIGIN = (370, 190)    # 고관절 화면 위치 (330 이면 θ1 +60° 에서 사이각 라벨이 왼쪽 밖으로 잘림)


def korean_font(pygame, size):
    for name in ("NanumBarunGothic", "NanumGothic", "Noto Sans CJK KR", "Noto Sans CJK JP", "UnDotum"):
        try:
            path = subprocess.run(["fc-match", "-f", "%{file}", f"{name}:lang=ko"], capture_output=True, text=True).stdout
            if path and os.path.exists(path):
                return pygame.font.Font(path, size)
        except FileNotFoundError:
            break
    return pygame.font.SysFont(None, size)


def rot(v, th):
    """+Y 축 회전 (월드 x,z):  x' = c x + s z,  z' = -s x + c z."""
    c, s = math.cos(th), math.sin(th)
    return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1]])


class Leg:
    def __init__(self, pygame):
        A = np.load(os.path.join(HERE, "data", "anim.npz"))
        D = np.load(os.path.join(HERE, "data", "sweep.npz"))
        self.R = json.load(open(os.path.join(HERE, "results.json")))
        self.hip, self.knee, self.wheel = A["hip"] * 1000, A["knee"] * 1000, A["wheel"] * 1000   # mm
        self.pairs = A["pairs"]
        self.labels = list(D["labels"])
        self.path, self.PC = np.degrees(D["path"]), D["PC"]
        self.t1s, self.t2s, self.grid = np.degrees(D["t1s"]), np.degrees(D["t2s"]), D["grid"]
        self.geoms = []
        n = int(A["n_geom"])
        for i in range(n):
            P = A[f"g{i}_xz"] * 1000
            y = A[f"g{i}_y"]
            col = A[f"g{i}_col"]
            link = str(A[f"g{i}_link"])
            lab = str(A[f"g{i}_label"])
            pivot = self.hip if link == "pitch2" else (self.knee if link in ("pitch1", "wheel") else self.hip)
            normal = self._render(pygame, P, y, col, pivot)
            red = self._render(pygame, P, y, np.array([0.9, 0.12, 0.12, 1.0]), pivot)
            self.geoms.append(dict(link=link, label=lab, depth=float(y.mean()), surf=normal, red=red))
        self.order = sorted(range(n), key=lambda i: self.geoms[i]["depth"])

    @staticmethod
    def _render(pygame, P, y, col, pivot):
        mn, mx = P.reshape(-1, 2).min(0), P.reshape(-1, 2).max(0)
        w, h = int((mx[0] - mn[0]) * SCALE) + 4, int((mx[1] - mn[1]) * SCALE) + 4
        surf = pygame.Surface((w, h), pygame.SRCALPHA)
        y0, y1 = float(y.min()), float(y.max()) + 1e-9
        for k in np.argsort(y):
            tri = P[k]
            pts = [((x - mn[0]) * SCALE + 2, (mx[1] - z) * SCALE + 2) for x, z in tri]
            f = 0.72 + 0.28 * (y[k] - y0) / (y1 - y0)          # 깊이 음영 (가까울수록 밝게)
            pygame.draw.polygon(surf, tuple(int(255 * c * f) for c in col[:3]), pts)
        pv = ((pivot[0] - mn[0]) * SCALE + 2, (mx[1] - pivot[1]) * SCALE + 2)
        return surf, pv

    def collisions(self, t1, t2, on_path):
        if on_path and abs(t2 + 2 * t1) < 1e-6 and self.path[0] <= t1 <= self.path[-1]:
            k = int(round((t1 - self.path[0]) / (self.path[1] - self.path[0])))
            bits = [j for j in range(self.PC.shape[1]) if self.PC[k, j]]
            return bits, True
        if not (self.t1s[0] - 1 <= t1 <= self.t1s[-1] + 1):
            return [], False
        i = int(np.clip(round((t1 - self.t1s[0]) / (self.t1s[1] - self.t1s[0])), 0, len(self.t1s) - 1))
        t2w = (t2 + 180) % 360 - 180
        j = int(np.clip(round((t2w - self.t2s[0]) / (self.t2s[1] - self.t2s[0])), 0, len(self.t2s) - 1))
        v = int(self.grid[i, j])
        return [k for k in range(len(self.labels)) if v >> k & 1], True


def to_screen(p):
    return (ORIGIN[0] + p[0] * SCALE, ORIGIN[1] - p[1] * SCALE)


# ---------------- 각도·치수 표기 (N 키로 켜고 끔) ----------------
WHEEL_R = 30.0   # mm
C_T1, C_T2, C_IN, C_H, C_G = (31, 119, 180), (230, 110, 10), (148, 103, 189), (40, 150, 40), (140, 86, 75)


def label_box(pygame, scr, font, text, col, center):
    surf = font.render(text, True, col)
    r = surf.get_rect(center=(int(center[0]), int(center[1])))
    bg = r.inflate(8, 4)
    pygame.draw.rect(scr, (255, 255, 255), bg)
    pygame.draw.rect(scr, col, bg, 1)
    scr.blit(surf, r)


def dashed(pygame, scr, col, a, b, dash=7, width=2):
    a, b = np.array(a, float), np.array(b, float)
    n = max(1, int(np.linalg.norm(b - a) / dash))
    for k in range(0, n, 2):
        pygame.draw.line(scr, col, a + (b - a) * k / n, a + (b - a) * min(k + 1, n) / n, width)


def arc(pygame, scr, font, c, r_mm, a, b, col, label, lab_r=None):
    """월드(mm) 중심 c, 각 a→b (도, Z 위 수학 방향) 중 짧은 쪽 호 + 라벨."""
    d = (b - a) % 360
    if d > 180:
        a, d = b, 360 - d
    if d < 0.5:
        return
    cx, cy = to_screen(c)
    r = r_mm * SCALE
    pygame.draw.arc(scr, col, pygame.Rect(cx - r, cy - r, 2 * r, 2 * r), math.radians(a), math.radians(a + d), 3)
    m = math.radians(a + d / 2)
    rr = lab_r if lab_r is not None else r_mm + 15
    label_box(pygame, scr, font, label, col, to_screen((c[0] + rr * math.cos(m), c[1] + rr * math.sin(m))))


def draw_notes(pygame, scr, font, H, K, W, t1d, t2d):
    ang = lambda v: math.degrees(math.atan2(v[1], v[0]))
    dashed(pygame, scr, C_T1, to_screen(H), to_screen((H[0], H[1] - 55)))
    if abs(t1d) > 0.5:
        arc(pygame, scr, font, H, 34, -90, ang(K - H), C_T1, f"θ1 {t1d:+.1f}°")
    else:
        label_box(pygame, scr, font, "θ1 0.0°", C_T1, to_screen((H[0] + 30, H[1] - 22)))
    if abs(t2d) > 0.5:
        ext = K + (K - H) / np.linalg.norm(K - H) * 45
        dashed(pygame, scr, C_T2, to_screen(K), to_screen(ext))
        arc(pygame, scr, font, K, 28, ang(K - H), ang(W - K), C_T2, f"θ2 {t2d:+.1f}°", lab_r=50)
        arc(pygame, scr, font, K, 18, ang(H - K), ang(W - K), C_IN, f"사이각 {180 - abs(t2d):.1f}°", lab_r=-36)
    else:
        label_box(pygame, scr, font, "θ2 0.0°  사이각 180°", C_T2, to_screen((K[0] + 45, K[1])))
    side = 1 if K[0] <= 0.5 else -1                  # 치수선은 무릎 반대쪽
    xd = H[0] + side * 62
    p_top, p_bot = to_screen((xd, H[1])), to_screen((xd, W[1]))
    pygame.draw.line(scr, C_H, p_top, p_bot, 2)
    for p, s in ((p_top, 1), (p_bot, -1)):
        pygame.draw.polygon(scr, C_H, [p, (p[0] - 5, p[1] + 10 * s), (p[0] + 5, p[1] + 10 * s)])
    pygame.draw.line(scr, C_H, to_screen(H), to_screen((xd + side * 4, H[1])), 1)
    pygame.draw.line(scr, C_H, to_screen(W), to_screen((xd + side * 4, W[1])), 1)
    label_box(pygame, scr, font, f"h {H[1] - W[1]:.1f} mm", C_H, to_screen((xd + side * 32, (H[1] + W[1]) / 2)))
    g = W[1] - WHEEL_R
    gy = to_screen((0, g))[1]
    pygame.draw.line(scr, C_G, (0, gy), (660, gy), 2)
    label_box(pygame, scr, font, f"지면까지 {H[1] - g:.1f} mm", C_G, (to_screen((xd, 0))[0], gy + 14))


def draw(pygame, scr, leg, t1d, t2d, hit_geoms, font, small, state, coll, known):
    scr.fill((248, 249, 251))
    t1, t2 = math.radians(t1d), math.radians(t2d)
    hip = leg.hip
    knee_now = rot(leg.knee - hip, t1) + hip
    # Z 축
    x0, _ = to_screen((0, 0))
    for yy in range(0, H, 14):
        pygame.draw.line(scr, (150, 150, 150), (x0, yy), (x0, yy + 7), 1)
    for i in leg.order:
        g = leg.geoms[i]
        surf, pv = g["red"] if i in hit_geoms else g["surf"]
        if g["link"] == "base":
            ang, piv_world = 0.0, hip
        elif g["link"] == "pitch2":
            ang, piv_world = t1, hip
        else:
            ang, piv_world = t1 + t2, knee_now
        rs = pygame.transform.rotate(surf, -math.degrees(ang))
        cx, cy = surf.get_width() / 2, surf.get_height() / 2
        off = (pv[0] - cx, pv[1] - cy)
        a = math.radians(-math.degrees(ang))   # pygame 화면에서 반시계 a 도
        offr = (off[0] * math.cos(a) + off[1] * math.sin(a), -off[0] * math.sin(a) + off[1] * math.cos(a))
        sp = to_screen(piv_world)
        rect = rs.get_rect(center=(sp[0] - offr[0], sp[1] - offr[1]))
        scr.blit(rs, rect)
    wheel_now = rot(leg.wheel - leg.knee, t1 + t2) + knee_now
    state["trail"].append(to_screen(wheel_now))
    state["trail"] = state["trail"][-300:]
    if len(state["trail"]) > 1:
        pygame.draw.lines(scr, (120, 190, 120), False, state["trail"], 2)
    if state.get("notes", True):
        draw_notes(pygame, scr, small, hip, knee_now, wheel_now, t1d, t2d)
    for p, c in ((hip, (40, 40, 40)), (knee_now, (40, 40, 40)), (wheel_now, (30, 160, 60))):
        pygame.draw.circle(scr, c, [int(v) for v in to_screen(p)], 5)
    # HUD
    R = leg.R
    lo, hi = R["overall"]["theta1_deg"]
    k1, k2 = R["knee_only_deg"]
    x = 690
    lines = [
        (font, f"고관절 θ1 {t1d:+7.2f}°", (20, 20, 20)),
        (font, f"무릎   θ2 {t2d:+7.2f}°", (20, 20, 20)),
        (small, f"무릎 사이각 {180 - abs(t2d):6.1f}°   바퀴 x {wheel_now[0]:+6.1f} mm  z {wheel_now[1]:+7.1f} mm", (60, 60, 60)),
        (small, "", 0),
        (font, ("충돌!" if coll else "안전") if known else "지도 밖 (판정 없음)",
         (210, 30, 30) if coll else ((30, 150, 60) if known else (120, 120, 120))),
    ]
    for k in coll[:8]:
        lines.append((small, "  · " + leg.labels[k], (200, 40, 40)))
    lines += [
        (small, "", 0),
        (small, "Z 축 조건 (θ2 = -2·θ1) 안전 범위", (40, 40, 40)),
        (small, f"  θ1 {lo:+.2f}° ~ {hi:+.2f}°   θ2 {-2*hi:+.1f}° ~ {-2*lo:+.1f}°", (40, 40, 40)),
        (small, f"  바퀴 높이 최소 {max(R['overall']['wheel_z_mm']):.1f} mm (다 펴면 -200)", (40, 40, 40)),
        (small, f"무릎 단독 {k1:+.1f}° ~ {k2:+.1f}°   고관절 단독 {R['hip_only_deg'][0]:+.0f}° ~ {R['hip_only_deg'][1]:+.0f}°", (40, 40, 40)),
    ]
    if not state.get("clean"):                       # 녹화 때는 키 안내·모드 줄 숨김
        lines += [
            (small, "", 0),
            (small, f"모드: {'자동' if state['auto'] else '수동'}   Z 축 조건: {'켜짐' if state['zlock'] else '꺼짐'}"
                    f"   자동 범위: {'±85°' if state['wide'] else '안전 범위'}{'   [일시정지]' if state['pause'] else ''}", (30, 60, 160)),
            (small, "A 자동   E 자동 범위   M 수동   ←→ θ1   ↑↓ θ2", (90, 90, 90)),
            (small, "Z 조건   N 각도 표기   Space 정지   R 영점   S 캡처   Q 종료", (90, 90, 90)),
        ]
    y = 30
    for f, txt, col in lines:
        if txt:
            scr.blit(f.render(txt, True, col), (x, y))
        y += f.get_linesize() + 2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--shot", help="N 프레임 그린 뒤 이 파일로 저장하고 종료 (확인용)")
    ap.add_argument("--frames", type=int, default=90)
    ap.add_argument("--wide", action="store_true", help="자동 범위 ±85° 로 시작")
    ap.add_argument("--record", help="자동 왕복을 이 mp4 로 녹화하고 종료 (창 없이, 시간은 1/fps 고정 진행)")
    ap.add_argument("--seconds", type=float, default=16.0, help="녹화 길이 [s] (왕복 한 번 = 8 s)")
    ap.add_argument("--fps", type=int, default=30)
    a = ap.parse_args()
    if a.shot or a.record:
        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    ff = None
    if a.record:
        os.makedirs(os.path.dirname(os.path.abspath(a.record)), exist_ok=True)
        ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                               "-r", str(a.fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "16", a.record],
                              stdin=subprocess.PIPE)
    import pygame
    pygame.init()
    scr = pygame.display.set_mode((W, H))
    pygame.display.set_caption("다리 관절 범위 — leg_range")
    font, small = korean_font(pygame, 26), korean_font(pygame, 17)
    leg = Leg(pygame)
    lo, hi = leg.R["overall"]["theta1_deg"]
    state = dict(auto=True, zlock=True, wide=a.wide, pause=False, trail=[], t=0.0, clean=bool(a.record))
    t1d, t2d = 0.0, 0.0
    clock = pygame.time.Clock()
    frame = 0
    while True:
        dt = 1.0 / a.fps if ff else clock.tick(60) / 1000.0
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                return pygame.quit()
            if ev.type == pygame.KEYDOWN:
                k = ev.key
                if k in (pygame.K_q, pygame.K_ESCAPE):
                    return pygame.quit()
                if k == pygame.K_a:
                    state["auto"] = True
                if k == pygame.K_m:
                    state["auto"] = False
                if k == pygame.K_e:
                    state["wide"] = not state["wide"]
                if k == pygame.K_z:
                    state["zlock"] = not state["zlock"]
                if k == pygame.K_n:
                    state["notes"] = not state.get("notes", True)
                if k == pygame.K_SPACE:
                    state["pause"] = not state["pause"]
                if k == pygame.K_r:
                    t1d = t2d = 0.0
                    state["t"] = 0.0
                    state["trail"] = []
                if k == pygame.K_s:
                    pygame.image.save(scr, os.path.join(HERE, "plots", f"pygame_{frame}.png"))
        if not state["pause"]:
            if state["auto"]:
                state["t"] += dt
                a_lo, a_hi = (-85.0, 85.0) if state["wide"] else (lo, hi)
                mid, amp = (a_lo + a_hi) / 2, (a_hi - a_lo) / 2
                t1d = mid + amp * math.sin(2 * math.pi * state["t"] / 8.0)
                t2d = -2 * t1d
                state["zlock"] = True
            else:
                keys = pygame.key.get_pressed()
                sp = 40.0 * dt
                t1d += sp * (keys[pygame.K_RIGHT] - keys[pygame.K_LEFT])
                if state["zlock"]:
                    t2d = -2 * t1d
                else:
                    t2d += sp * (keys[pygame.K_UP] - keys[pygame.K_DOWN])
                t1d = max(-179.0, min(179.0, t1d))
                t2d = (t2d + 180) % 360 - 180
        on_path = state["zlock"]
        q1 = round(t1d * 4) / 4 if on_path else t1d   # 경로 데이터 0.25° 격자
        coll, known = leg.collisions(q1, -2 * q1 if on_path else t2d, on_path)
        hit = set()
        for k in coll:
            hit.update(int(x) for x in leg.pairs[k])
        draw(pygame, scr, leg, t1d, t2d, hit, font, small, state, coll, known)
        pygame.display.flip()
        frame += 1
        if ff:
            ff.stdin.write(pygame.image.tostring(scr, "RGB"))
            if frame >= int(a.seconds * a.fps):
                ff.stdin.close()
                ff.wait()
                print("saved", a.record, f"({frame} 프레임, {a.seconds:.0f} s)")
                return pygame.quit()
        if a.shot and frame >= a.frames:
            pygame.image.save(scr, a.shot)
            print("saved", a.shot)
            return pygame.quit()


if __name__ == "__main__":
    sys.exit(main())
