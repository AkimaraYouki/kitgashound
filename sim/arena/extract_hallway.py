"""hallway2.stp (Inventor, mm, Y 위) → hallway2.json (시뮬 좌표 m: x = X, y = −Z, z = Y). FreeCAD 0.19 로 실행:
  cd /tmp && env -i HOME=$HOME PATH=/usr/bin:/bin freecadcmd ~/arduino_quad/arena/extract_hallway.py
벽 = 높이 150 mm 단면 다각형 (직사각형 분해는 arena.py), 험지 = 층별 단면 다각형 (볼록 기둥), 상자 = 단면.
"""
import FreeCAD, Part, json, os
HERE = os.path.expanduser("~/arduino_quad/arena")
shape = Part.Shape()
shape.read(os.path.join(HERE, "hallway2.stp"))
def loops(solid, y):
    out = []
    for w in solid.slice(FreeCAD.Vector(0, 1, 0), y):
        pts = [[p.x / 1000, -p.z / 1000] for p in w.discretize(400)]
        out.append(pts)
    return out
S = shape.Solids
res = dict(source="hallway2.stp (Inventor 2027)", units="m, x=X, y=-Z, z=Y(높이)",
           wall=dict(loops=loops(S[2], 150.0), height=S[2].BoundBox.YMax / 1000),
           terrain=[dict(z0=a / 1000, z1=b / 1000, loops=loops(S[0], (a + b) / 2)) for a, b in ((0, 30), (30, 50), (50, 70))],
           box=dict(loops=loops(S[1], 150.0), height=S[1].BoundBox.YMax / 1000))
json.dump(res, open(os.path.join(HERE, "hallway2.json"), "w"))
print("wrote hallway2.json", {k: (len(v["loops"]) if isinstance(v, dict) else len(v)) for k, v in res.items() if k in ("wall", "box", "terrain")})
