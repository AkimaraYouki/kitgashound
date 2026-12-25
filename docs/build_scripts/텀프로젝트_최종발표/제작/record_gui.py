"""조립 GUI 조작 시연 영상 (오프라인 = 아두이노에 연결 안 함, 모델만 움직임).
servo_gui.py 를 화면 없이 (SDL dummy) 돌리고, 정해 둔 시간표대로 마우스 이동 · 클릭 · 드래그를 넣고, 매 프레임에 커서 · 자막을 그려 30 fps 로 저장.
사용: python3 record_gui.py 출력.mp4"""
import os
import subprocess
import sys

GUI = os.path.expanduser("~/Desktop/servo_zero_assembly")
W, H, CAP = 1400, 880, 64
FPS = 30

X0 = 880
J = lambda col, row: (X0 + col * 255 + 122, 150 + row * 50 + 21)          # noqa: E731  관절 버튼
SL = lambda deg: 895 + (deg + 90) / 180 * 470                              # noqa: E731  관절 슬라이더 (−90…90)
H_X = lambda mm: 895 + (mm - 90) / 100 * 255                               # noqa: E731  몸 높이 슬라이더
Y_X = lambda mm: 895 + (mm + 40) / 80 * 255                                # noqa: E731  발 앞뒤 슬라이더
POSE = lambda k: (X0 + 46.8 + k * 101.6, 112)                              # noqa: E731
TAB = {"joint": (1076, 25), "body": (1169, 25), "sens": (1261, 25), "walk": (1345, 25)}
CAM = {"옆": (54, 28), "앞": (146, 28), "위": (238, 28), "비스듬히": (330, 28)}

# (시작 s, 동작, 인자) — move: 커서 이동 (목표, 걸리는 s), click, drag: (시작점, 끝점, 걸리는 s), path: 여러 점 드래그
SCRIPT = [
    (1.0, "move", (J(1, 0), 0.8)), (2.0, "click", None),                                    # fhr 고르기
    (3.0, "move", ((SL(0), 465), 0.6)), (3.8, "drag", ((SL(0), 465), (SL(45), 465), 1.5)),
    (5.8, "drag", ((SL(45), 465), (SL(-30), 465), 1.4)),
    (7.8, "move", ((1320, 615), 0.6)), (8.5, "click", None), (9.3, "click", None),            # +10° 두 번
    (10.1, "move", ((927, 565), 0.7)), (11.0, "click", None),                                 # 0° 조립
    (12.2, "move", (J(0, 2), 0.7)), (13.0, "click", None),                                    # thl
    (13.8, "move", ((1130, 565), 0.6)), (14.5, "click", None),                                # 아래 끝
    (16.0, "move", ((1231, 565), 0.4)), (16.5, "click", None),                                # 위 끝
    (18.0, "move", ((1028, 565), 0.5)), (18.6, "click", None),                                # 가운데
    (19.8, "move", ((470, 330), 0.8)), (20.8, "drag", ((470, 330), (250, 280), 1.6)),         # 카메라 돌리기
    (23.2, "move", (TAB["body"], 0.9)), (24.2, "click", None),                                # 전체 자세 탭
    (25.2, "move", (POSE(3), 0.6)), (25.9, "click", None),                                    # 걷기 160
    (27.4, "move", (POSE(2), 0.5)), (28.0, "click", None),                                    # 주행 110
    (29.2, "move", ((H_X(110), 191), 0.6)), (29.9, "drag", ((H_X(110), 191), (H_X(170), 191), 1.6)),
    (32.3, "move", ((1280, 262), 0.7)),
    (33.1, "path", ([(1280, 262), (1280, 196), (1345, 262), (1280, 328), (1215, 262), (1280, 196)], 3.4)),   # 기울기 조이스틱
    (37.2, "move", ((Y_X(0), 253), 0.6)), (37.9, "drag", ((Y_X(0), 253), (Y_X(30), 253), 1.2)),
    (39.8, "move", (POSE(1), 0.7)), (40.6, "click", None),                                    # 앉기 100
    (41.9, "move", (POSE(4), 0.6)), (42.6, "click", None),                                    # 최대 185
    (43.9, "move", (POSE(0), 0.7)), (44.7, "click", None),                                    # 조립 0°
    (46.0, "move", (CAM["앞"], 1.0)), (47.1, "click", None),
    (48.3, "move", (CAM["옆"], 0.4)), (48.8, "click", None),
    (50.0, "move", (CAM["비스듬히"], 0.5)), (50.6, "click", None),
    (51.6, "move", (TAB["walk"], 1.0)), (52.7, "click", None),                                # 주행 탭
    (53.8, "move", ((895 + 40 / 90 * 470, 255), 0.7)), (54.6, "drag", ((895 + 40 / 90 * 470, 255), (895 + 60 / 90 * 470, 255), 1.0)),
    (57.5, "end", None),
]
CAPS = [(0.0, "조립 GUI (연결 없이 모델만 움직이는 시연)"), (1.0, "관절 하나 고르기 → 슬라이더로 각도 바꾸기"),
        (7.8, "1° · 10° 단위로 움직이고, '0° 조립' 으로 다리를 편 조립 자세"), (12.2, "다른 관절: 제한 끝 · 가운데 확인 (서보 혼 끼울 때)"),
        (19.8, "3D 화면은 마우스로 돌려 봄"), (23.2, "전체 자세 탭: 미리 정한 자세 · 몸 높이"),
        (32.3, "기울기 조이스틱: 앞뒤 · 좌우 기울기를 한 번에 (역기구학으로 8 관절 계산)"), (37.2, "발 앞뒤 위치"),
        (39.8, "앉기 · 최대 높이 · 조립 자세"), (46.0, "보는 방향 바꾸기"), (51.6, "주행 탭: 걷기 보폭 · 바퀴 세기 (로봇 연결 때 사용)")]


def build_events():
    """시간표 → [(t, kind, pos)] (kind: motion / down / up / quit) + 커서 경로."""
    ev, cur = [], (700.0, 450.0)
    for t0, act, arg in SCRIPT:
        if act == "move":
            (x1, y1), d = arg
            n = max(2, int(d * FPS))
            x0, y0 = cur
            for k in range(1, n + 1):
                a = k / n; a = a * a * (3 - 2 * a)
                ev.append((t0 + d * k / n, "motion", (x0 + (x1 - x0) * a, y0 + (y1 - y0) * a)))
            cur = (x1, y1)
        elif act == "click":
            ev += [(t0, "down", cur), (t0 + 0.12, "up", cur)]
        elif act in ("drag", "path"):
            if act == "drag":
                p0, p1, d = arg; pts = [p0, p1]
            else:
                pts, d = arg
            ev.append((t0, "down", pts[0]))
            seg = d / (len(pts) - 1)
            for i in range(len(pts) - 1):
                (xa, ya), (xb, yb) = pts[i], pts[i + 1]
                n = max(2, int(seg * FPS))
                for k in range(1, n + 1):
                    a = k / n
                    ev.append((t0 + seg * i + seg * k / n, "motion", (xa + (xb - xa) * a, ya + (yb - ya) * a)))
            ev.append((t0 + d + 0.05, "up", pts[-1]))
            cur = pts[-1]
        elif act == "end":
            ev.append((t0, "quit", cur))
    ev.sort(key=lambda e: e[0])
    return ev


def main():
    out = os.path.abspath(sys.argv[1])
    os.environ["SDL_VIDEODRIVER"] = "dummy"
    os.environ.setdefault("MUJOCO_GL", "egl")
    sys.path.insert(0, GUI)
    os.chdir(GUI)
    sys.argv = ["servo_gui.py", "--offline", "--tab", "joint"]
    import time
    import pygame
    import servo_gui

    events = build_events()
    state = dict(t0=None, i=0, cur=(700, 450), frames=0, down=False, clicks=[])
    orig_get, orig_flip = pygame.event.get, pygame.display.flip
    ff = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H + CAP}", "-r", str(FPS),
                           "-i", "-", "-c:v", "libx264", "-crf", "21", "-preset", "medium", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out],
                          stdin=subprocess.PIPE)
    font = None

    def now():
        if state["t0"] is None:
            state["t0"] = time.time()
        return time.time() - state["t0"]

    def get(*a, **k):
        orig_get(*a, **k)
        t, res = now(), []
        while state["i"] < len(events) and events[state["i"]][0] <= t:
            _, kind, pos = events[state["i"]]; state["i"] += 1
            pos = (int(pos[0]), int(pos[1])); state["cur"] = pos
            if kind == "motion":
                res.append(pygame.event.Event(pygame.MOUSEMOTION, pos=pos, rel=(0, 0), buttons=(1 if state["down"] else 0, 0, 0)))
            elif kind == "down":
                state["down"] = True; state["clicks"].append((t, pos))
                res.append(pygame.event.Event(pygame.MOUSEBUTTONDOWN, pos=pos, button=1))
            elif kind == "up":
                state["down"] = False
                res.append(pygame.event.Event(pygame.MOUSEBUTTONUP, pos=pos, button=1))
            elif kind == "quit":
                res.append(pygame.event.Event(pygame.QUIT))
        return res

    def flip(*a, **k):
        nonlocal font
        t = now()
        scr = pygame.display.get_surface()
        fr = pygame.Surface((W, H + CAP))
        fr.fill((255, 255, 255))
        fr.blit(scr, (0, 0))
        if font is None:
            font = pygame.font.Font(servo_gui.FONT_B, 26)
        x, y = state["cur"]
        for tc, (cx, cy) in state["clicks"]:
            if 0 <= t - tc < 0.45:
                pygame.draw.circle(fr, (197, 90, 17), (cx, cy), int(10 + 40 * (t - tc)), 3)
        arrow = [(x, y), (x, y + 26), (x + 7, y + 20), (x + 12, y + 31), (x + 17, y + 29), (x + 12, y + 18), (x + 21, y + 18)]
        pygame.draw.polygon(fr, (20, 20, 20), arrow)
        pygame.draw.polygon(fr, (255, 255, 255), arrow, 2)
        pygame.draw.rect(fr, (61, 88, 136), (0, H, W, CAP))
        cap = [c for tc, c in CAPS if tc <= t][-1]
        im = font.render(cap, True, (255, 255, 255))
        fr.blit(im, im.get_rect(center=(W // 2, H + CAP // 2)))
        raw = pygame.image.tostring(fr, "RGB")
        want = int(t * FPS) + 1
        while state["frames"] < want:
            ff.stdin.write(raw); state["frames"] += 1
        return orig_flip(*a, **k)

    pygame.event.get, pygame.display.flip = get, flip
    pygame.mouse.get_pos = lambda: state["cur"]
    servo_gui.main()
    ff.stdin.close(); ff.wait()
    print("saved", out, state["frames"], "frames", f"{state['frames'] / FPS:.1f} s")


if __name__ == "__main__":
    main()
