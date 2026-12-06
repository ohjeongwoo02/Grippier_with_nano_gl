"""그리퍼 레일(회색 부품) 개선판. 좌표: 레일 바닥 중심 원점, 긴 축 = Y, 위 = +Z (local.py 와 같음).
원래 레일: 랙 막대(4x6 mm)를 위는 리브(틈 0), 아래는 가운데 70 mm 커버(틈 1 mm)가 받쳐서
손가락(막대 끝, 무거움)이 있는 쪽이 처지고 안쪽으로 기울었다. 커버는 따로 나사 4개로 조립.
바뀐 점:
1. 커버를 없애고 바닥판을 레일과 한 몸으로 → 나사·커버 없음
2. 바닥판이 막대 아래를 전체 길이로 받침 (막대-손가락 연결부가 지나가는 홈만 비움), 틈새 1 → 0.2 mm
3. 바깥 벽 안쪽 틈새 0.6 → 0.2 mm → 안쪽으로 기울어짐 감소
4. 길이 115.8 → 128 mm: 최대로 벌려도 막대가 레일 안에 있음
5. 조립: 랙을 양 끝에서 밀어 넣고 → 피니언 단 모터를 위 구멍(Ø33)으로 넣어 맞물림"""
import build123d as bd
from cad import model

from local import P

CLEAR = 0.2          # 미끄럼 틈새 (FDM 기준, 빡빡하면 0.3)
HALF_LEN = 64.0      # 레일 반 길이 (손가락 바깥면 y 62.1 + 여유)
MIN_GAP = 40.0       # 가장 많이 닫았을 때 손가락 사이 (mm): 연결부 홈 길이를 정함
FLOOR_TOP = 1.0 - CLEAR      # 막대 아랫면 z 1.0
BOTTOM = -2.0 + CLEAR        # 손가락 윗면 z -2.0
BAR_A = (-20.4, -16.4)  # rack_a 막대(=연결부) x 범위 (원래 모델에서 잰 값, 좌우가 0.7 mm 비대칭)
BAR_B = (15.7, 19.7)    # rack_b
EAR = (0.58, 24.89)     # link_b 귀 / 플랜지판 M3 구멍 중심 (link_a 는 부호 반대)
M3_NUT_AF, NUT_DEPTH = 5.7, 2.6  # M3 너트 맞변 5.5 + 여유, 두께 2.4 + 여유


def _box(x0, x1, y0, y1, z0, z1):
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def rail_v2_body():
    old = P["rail"]
    end = bd.Compound(list(old.intersect(_box(-30, 30, 50.95, 57.05, -1, 30))))  # 끝쪽 단면 일정 구간 6.1 mm
    body = old
    for s, e in ((1, end), (-1, end.mirror(bd.Plane.XZ))):  # 끝 단면을 이어 붙여 길이 연장
        body = body + bd.Pos(0, 6.1 * s, 0) * e + bd.Pos(0, 12.2 * s, 0) * e
    body = bd.Compound(list(body.intersect(_box(-25, 25, -HALF_LEN, HALF_LEN, 0, 25))))  # intersect 는 ShapeList 를 돌려줌
    body = body + _box(-25, 25, -HALF_LEN, HALF_LEN, BOTTOM, FLOOR_TOP)  # 바닥판 (커버 대신)
    up = (bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    for s in (1, -1):
        body = body + bd.Pos(0, 18.2 * s, 20.0) * bd.Cylinder(2.2, 5.0, align=up)  # 원래 M2 구멍(모터 구멍 옆) 메움
        # M3: 모터 옆(r 18)은 M3 머리가 모터(Ø30)와 겹쳐 불가 → 링크 귀 아래(y ±24.9)로 옮김.
        # 플랜지판 위에서 M3x25 → 플랜지판 → 링크 귀 → 보스 → 레일 윗판 → 아래 육각 홈의 너트
        x, y = EAR[0] * s, EAR[1] * s
        body = body + bd.Pos(x, y, 25.0) * bd.Cylinder(4.5, 2.0, align=up)  # 귀 바닥(z 27)까지 받침 보스
        body = body - bd.Pos(x, y, 19.0) * bd.Cylinder(1.7, 9.0, align=up)  # Ø3.4 관통
        body = body - bd.Pos(x, y, 20.0 - 0.01) * bd.extrude(bd.RegularPolygon(M3_NUT_AF / 3 ** 0.5, 6, major_radius=True), NUT_DEPTH)
    body = body - bd.Pos(0, 0, 19.0) * bd.Cylinder(16.5, 7.0, align=up)  # 모터 구멍 Ø33 다시 뚫기 (메운 자리 정리)
    for s in (1, -1):  # 커버 고정 나사 구멍(Ø3, 벽 속) 메움: 커버가 바닥판으로 합쳐져 필요 없음
        body = body + bd.Pos(23.0 * s, 0, FLOOR_TOP) * bd.Cylinder(1.7, 8.0 - FLOOR_TOP, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    # 바깥 벽 안쪽 채움 (옆 틈새 0.6 / 1.3 → 0.2)
    body = body + _box(-21.0, BAR_A[0] - CLEAR, -HALF_LEN, HALF_LEN, FLOOR_TOP, 7.0)
    body = body + _box(BAR_B[1] + CLEAR, 21.0, -HALF_LEN, HALF_LEN, FLOOR_TOP, 7.0)
    web_y0 = MIN_GAP / 2 - 3.4  # 연결부 안쪽 면(y 52.1)은 손가락 안쪽 면(y 55)보다 2.9 mm 안쪽 + 여유 0.5
    body = body - _box(BAR_A[0] - CLEAR, BAR_A[1] + CLEAR, web_y0, HALF_LEN + 1, BOTTOM - 1, FLOOR_TOP + 0.01)  # rack_a 쪽 (y+)
    body = body - _box(BAR_B[0] - CLEAR, BAR_B[1] + CLEAR, -HALF_LEN - 1, -web_y0, BOTTOM - 1, FLOOR_TOP + 0.01)  # rack_b 쪽 (y-)
    body = (body.solids()[0] if len(body.solids()) == 1 else body).clean()
    body.label, body.color = "rail_v2", bd.Color("#9a9a9a")
    return body


@model
def rail_v2():
    return rail_v2_body()


@model
def gripper_v2():
    """새 레일 + 원래 부품 (커버·원래 레일 제외): 맞물림 확인용."""
    return bd.Compound(children=[rail_v2_body(), *[p for n, p in P.items() if n not in ("rail", "cover")]])


def check():
    r = rail_v2_body()
    close_max = 55.0 - MIN_GAP / 2
    for n in ("rack_a", "rack_b", "pinion", "motor", "link_a", "link_b"):
        for d in ((0, -close_max, 4) if n.startswith("rack") else (0,)):  # d<0 = 닫힘
            p = bd.Pos(0, d if n == "rack_a" else -d, 0) * P[n]
            v = sum(s.volume for s in r.intersect(p) or [])
            assert v < 1e-3, f"{n} 이동 {d} mm 에서 겹침 {v:.3f} mm^3"
    b = r.bounding_box()
    assert abs(b.size.Y - 2 * HALF_LEN) < 1e-6 and abs(b.min.Z - BOTTOM) < 1e-6
    print(f"ok: 열림+4 ~ 닫힘 {close_max:.0f} mm 에서 겹침 없음, 크기 {b.size.X:.1f} x {b.size.Y:.1f} x {b.size.Z:.1f} mm, 부피 {r.volume:.0f} mm^3")


if __name__ == "__main__":
    check()
    rail_v2()
    gripper_v2()
