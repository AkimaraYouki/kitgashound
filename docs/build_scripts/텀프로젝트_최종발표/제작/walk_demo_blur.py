"""4족 보행 실기 영상: SAM2 영상 추적으로 로봇만 따고 배경을 흐리게 (1 단계, 원본 속도).
사용: (torch + ultralytics 파이썬) walk_demo_blur.py 원본.mp4 출력.mp4 x1 y1 x2 y2   ← 첫 프레임 로봇 상자 (원본 px)
모델 sam2.1_s.pt 는 실행 폴더에 받음. 프레임마다 마스크 면적을 출력.mp4.csv 에 남김."""
import sys, subprocess
import numpy as np, cv2
from ultralytics.models.sam import SAM2VideoPredictor

SRC, OUT = sys.argv[1], sys.argv[2]
BOX = [float(v) for v in sys.argv[3:7]]
cap = cv2.VideoCapture(SRC); W, H = int(cap.get(3)), int(cap.get(4)); FPS = cap.get(5); cap.release()
pred = SAM2VideoPredictor(overrides=dict(conf=0.25, task="segment", mode="predict", imgsz=1024, model="sam2.1_s.pt", save=False, verbose=False))
ff = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}", "-r", f"{FPS}", "-i", "-",
                       "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "17", OUT], stdin=subprocess.PIPE)
log = open(OUT + ".csv", "w"); log.write("frame,area_frac\n")
k1 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))
for i, r in enumerate(pred(source=SRC, bboxes=[BOX], stream=True)):
    fr = r.orig_img
    m = np.zeros((H, W), np.float32)
    if r.masks is not None and len(r.masks.data):
        mm = r.masks.data.any(0).float().cpu().numpy()
        m = cv2.resize(mm, (W, H), interpolation=cv2.INTER_LINEAR)
    m = (m > 0.5).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)                 # 작은 조각 버림
    if n > 1:
        keep = 1 + np.argmax(st[1:, cv2.CC_STAT_AREA]); big = st[keep, cv2.CC_STAT_AREA]
        m = np.isin(lab, [j for j in range(1, n) if st[j, cv2.CC_STAT_AREA] > 0.03 * big]).astype(np.uint8)
    log.write(f"{i},{m.mean():.4f}\n")
    m = cv2.dilate(m, k1).astype(np.float32)
    m = cv2.GaussianBlur(m, (0, 0), 6)[..., None]
    bg = cv2.GaussianBlur(fr, (0, 0), 16)
    out = (fr.astype(np.float32) * m + bg.astype(np.float32) * (1 - m)).astype(np.uint8)
    ff.stdin.write(out.tobytes())
ff.stdin.close(); ff.wait(); log.close()
print("영상:", OUT, i + 1, "프레임")
