import build123d as bd
from gripper_view import gripper_parts
ANG, C = 73.60292500627926, bd.Vector(-1274.2, -84.3977, 998.3)  # 레일 긴 축 방향, 레일 바닥 중심
def to_local(p):
    return (bd.Rot(0, 0, 90 - ANG) * bd.Pos(-C.X, -C.Y, -C.Z)) * p   # 레일 긴 축 = 로컬 Y
P = {p.label: to_local(p) for p in gripper_parts()}
if __name__ == "__main__":
    for n, p in P.items():
        b = p.bounding_box(); print(f"{n:13s} x[{b.min.X:6.1f},{b.max.X:6.1f}] y[{b.min.Y:6.1f},{b.max.Y:6.1f}] z[{b.min.Z:6.1f},{b.max.Z:6.1f}]")
    for y in (-55, 0, 55):
        for n in ("rail", "rack_a", "rack_b", "cover"):
            s = P[n].intersect(bd.Pos(0, y, 0) * bd.Box(200, 0.01, 200))
            if not s: continue
            vs = sorted({(round(v.X, 1), round(v.Z, 1)) for v in bd.Compound(list(s)).vertices()})
            print(f"y={y} {n}: {vs}")
