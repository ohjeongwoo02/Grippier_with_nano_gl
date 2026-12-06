"""HCR-3A(2세대)용 LKMTECH MS3008-V3 랙-피니언 평행 그리퍼. 빈 캔·물병·종이컵(지름 약 55~95 mm)용.

좌표: 로봇 툴 플랜지 면 = z 0, 그리퍼는 -z 로 매달림, 손가락이 움직이는 축 = Y.
모터 각도 -> 손가락 간격: gap = GAP0 + 2 * PITCH_R * theta(rad)  (피니언 1회전 = 간격 150.8 mm 변화)
힘(손가락 하나): F = T / (2 * PITCH_R) -> 정격 0.04 N.m 에서 1.7 N, 최대 0.09 N.m 에서 3.8 N.

체결 (구매 부품 나사산이 정해진 곳만 예외, 나머지는 전부 M3x10 = 12개):
  어댑터 -> 로봇      M6x10 렌치볼트 4   (로봇 플랜지 ISO 9409-1-50-4-M6)
  모터 -> 본체        출력 핀 3 (pin, 머리 Ø3.8): 덱 위에서 모터 뒷면 M2 구멍에 끼움, 어댑터가 머리를 눌러 고정
  피니언 -> 모터 출력  M2.5x10 렌치볼트 4 (모터 출력면 4-M2.5 깊이 2.5, PCD 12)
  본체 -> 어댑터      M3x10 4   어댑터의 Ø2.6 구멍에 직접 체결 (또는 M3 인서트 Ø4.0으로 넓혀서)
  커버 -> 본체        M3x10 4   본체의 Ø2.6 구멍에 직접 체결
  손가락 -> 랙 탭      M3x10 4   탭의 Ø2.6 구멍에 직접 체결
조립: 어댑터를 로봇에 M6로 -> 모터를 본체 아래로 넣고 덱 위에서 핀 3개 -> 피니언 M2.5로 -> 랙을 아래에서 넣어 맞물림(좌우 같은 위치)
-> 커버 M3 -> 본체를 어댑터에 M3 -> 손가락 M3. 출력물: PETG 또는 PLA, 본체는 덱(윗면)을 바닥에 두고 출력.
"""
import math

import build123d as bd
from cad import model

from local import P  # 사용자 SolidWorks 조립품의 LKMTECH MS3008-V3 모델 (모터 축 = z, 출력면 z 10, 뒷면 z 35)

GAP = model.param("gap", 75.0, min=50, max=100, unit="mm")  # 손가락 안쪽 면 사이 간격 (표시 자세)
# 피니언 맞춤 돌기 지름. 모터 구멍 Ø5 보다 크게 = 억지끼움. 출력해서 안 들어가면 5.05, 여전히 헐렁하면 5.15
SPIGOT_D = model.param("spigot_d", 5.1, min=4.8, max=5.3, unit="mm")

# 기어: 모듈 1.5, 잇수 16 (나사 머리 구멍이 이뿌리 원 안에 들어가는 가장 작은 잇수)
MODULE, TEETH, FACE = 1.5, 16, 8.0
PITCH_R = MODULE * TEETH / 2           # 12.0
GAP0 = 75.0                            # 피니언 각도 0 일 때 간격 (조립 기준 자세)
GAP_MIN, GAP_MAX = 49.0, 101.0         # 커버 슬롯 끝 = 기계적 정지
CLR = 0.2                              # 미끄럼 틈새 (FDM)

# 높이 (z)
Z_ADAPTER = -10.0                      # 어댑터 아랫면 = 본체 덱 윗면
Z_DECK = -14.0                         # 덱 아랫면 = 모터 뒷면
Z_MOTOR_OUT = -39.0                    # 모터 출력면 (모터 길이 25)
Z_SHELF = -41.8                        # 랙 채널 천장
Z_GEAR = (-42.0, -50.0)                # 피니언 기어부와 랙 막대 높이
Z_BODY_BOT = -50.2                     # 본체 아랫면 = 커버 윗면
Z_COVER_BOT = -53.2
Z_FINGER_TOP = -57.0                   # 커버 나사 머리(-56.2) 아래
FINGER_H, FINGER_T, FINGER_W = 70.0, 9.0, 40.0   # 두께는 바깥(+Y)으로 늘림 -> 잡는 면 위치(간격)는 그대로
# 누운 원통(캔·물병)용 오목 홈: 축 = X, 반지름 48 (Ø95 까지 감쌈), 가운데 깊이 4 -> 홈 가운데 간격 = gap + 8
GROOVE_R, GROOVE_D, GROOVE_ZC = 48.0, 4.0, -100.0  # 홈 z 범위 약 -119 ~ -81, 아래 끝은 원통 밑으로 걸리는 턱
SLOT_CLR = 0.5                         # 커버 슬롯 길이 방향(Y) 틈새 = 정지 위치에 영향
SLOT_W = 11.0                          # 커버 슬롯 폭(X). 탭 8 mm, 출력물에서 9 mm 도 안 들어가서 11

# 랙 A (x>0, 손가락은 +Y 끝). 랙 B 는 Z축 180도 회전.
RACK_PITCH_X = PITCH_R                 # 피치선
RACK_ROOT_X = PITCH_R + 1.25 * MODULE  # 13.875
RACK_BACK_X = RACK_ROOT_X + 6.0        # 19.875
RACK_TIP_X = PITCH_R - MODULE          # 10.5
RACK_LEN = 62.0                        # 손가락 면(u=0) 에서 뒤로
TEETH_U = (-58.0, -17.0)               # 이가 있는 구간 (간격 49~101 전체에서 피니언과 맞물림)
TAB_X, TAB_U, TAB_BOT = (11.2, 19.2), (-8.0, 0.0), -69.0

HALF_W = RACK_BACK_X + CLR + 3.0       # 본체 반폭 23.1
CH_HALF_L, HALF_L = 51.0, 57.0         # 채널 반길이, 본체 반길이
ADAPTER_R, PCD_R = 35.0, 25.0
M3_DECK = [(sx * 28.0, sy * 14.0) for sx in (1, -1) for sy in (1, -1)]
M3_COVER = [(sx * 15.2, sy * 54.0) for sx in (1, -1) for sy in (1, -1)]
# 모터 고정 핀 (M2 나사 대신, 모터 뒷면 M2 탭 구멍에 끼움): 머리 Ø3.8x2, 몸통 Ø1.7, 모터 속 5 mm
PIN_HEAD_D, PIN_HEAD_H, PIN_D, PIN_HOLE_D, PIN_IN_MOTOR = 3.8, 2.0, 1.7, 1.9, 5.0
M2_MOTOR = [(11.5 * math.cos(math.radians(a)), 11.5 * math.sin(math.radians(a))) for a in (-169.5, 70.8, -49.2)]


def _box(x0, x1, y0, y1, z0, z1):
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def _cyl(x, y, r, z0, z1):
    return bd.Pos(x, y, (z0 + z1) / 2) * bd.Cylinder(r, z1 - z0)


def _prism(pts, z0, z1):
    return bd.Pos(0, 0, z0) * bd.extrude(bd.Polygon(*pts, align=None), amount=z1 - z0, dir=(0, 0, 1))


def _finish(part, label, color):
    part = part.solids()[0] if len(part.solids()) == 1 else part
    part.label, part.color = label, color
    return part


def adapter_body():
    a = _cyl(0, 0, ADAPTER_R, Z_ADAPTER, 0)
    cuts = []
    for ang in (0, 90, 180, 270):  # M6, 머리는 아랫면에 묻힘
        x, y = PCD_R * math.cos(math.radians(ang)), PCD_R * math.sin(math.radians(ang))
        cuts += [_cyl(x, y, 3.3, Z_ADAPTER - 1, 1), _cyl(x, y, 5.5, Z_ADAPTER - 1, Z_ADAPTER + 6)]
    p = PCD_R / math.sqrt(2)
    cuts.append(_cyl(p, p, 3.05, -5, 1))  # 로봇 Ø6 위치 핀 구멍 (핀은 선택)
    cuts += [_cyl(x, y, 1.3, Z_ADAPTER - 1, Z_ADAPTER + 8) for x, y in M3_DECK]
    return _finish(a - cuts, "adapter", "#9aa0a6")


def body_body():
    deck = _box(-HALF_W, HALF_W, -HALF_L, HALF_L, Z_DECK, Z_ADAPTER) + _cyl(0, 0, ADAPTER_R, Z_DECK, Z_ADAPTER)
    b = deck + _box(-HALF_W, HALF_W, -HALF_L, HALF_L, Z_BODY_BOT, Z_DECK)
    ch_x0, ch_x1 = RACK_TIP_X - CLR, RACK_BACK_X + CLR
    cuts = [
        _cyl(0, 0, 15.5, Z_BODY_BOT - 1, Z_DECK),               # 모터 구멍: 아래에서 끝까지 관통 (모터를 아래로 넣음), 기어실 겸함
        _box(10, HALF_W + 1, -5, 5, -37, -16),                  # 모터 케이블 창 (+x 쪽)
        _box(ch_x0, ch_x1, -CH_HALF_L, CH_HALF_L, Z_BODY_BOT - 1, Z_SHELF),    # 랙 A 채널
        _box(-ch_x1, -ch_x0, -CH_HALF_L, CH_HALF_L, Z_BODY_BOT - 1, Z_SHELF),  # 랙 B 채널
    ]
    for x, y in M2_MOTOR:  # 모터 고정 핀: 몸통 구멍 + 머리 자리 (어댑터가 위를 덮어 핀이 못 빠짐)
        cuts += [_cyl(x, y, PIN_HOLE_D / 2, Z_DECK - 1, Z_ADAPTER + 1), _cyl(x, y, 2.1, Z_ADAPTER - 2.2, Z_ADAPTER + 1)]
    cuts += [_cyl(x, y, 1.7, Z_DECK - 1, Z_ADAPTER + 1) for x, y in M3_DECK]
    cuts += [_cyl(x, y, 1.3, Z_BODY_BOT - 1, Z_BODY_BOT + 9) for x, y in M3_COVER]
    return _finish(b - cuts, "body", "#4a4f57")


def _slot_y(sign):
    """랙 탭이 지나가는 커버 슬롯의 y 범위 (손가락 이동 범위 = 기계적 정지)."""
    y0, y1 = GAP_MIN / 2 + TAB_U[0] - SLOT_CLR, GAP_MAX / 2 + SLOT_CLR
    return (y0, y1) if sign > 0 else (-y1, -y0)


def cover_body():
    c = _box(-HALF_W, HALF_W, -HALF_L, HALF_L, Z_COVER_BOT, Z_BODY_BOT)
    xm, hw = sum(TAB_X) / 2, SLOT_W / 2
    cuts = [_box(xm - hw, xm + hw, *_slot_y(1), Z_COVER_BOT - 1, Z_BODY_BOT + 1),
            _box(-xm - hw, -xm + hw, *_slot_y(-1), Z_COVER_BOT - 1, Z_BODY_BOT + 1)]
    cuts += [_cyl(x, y, 1.8, Z_COVER_BOT - 1, Z_BODY_BOT + 1) for x, y in M3_COVER]  # M3 Ø3.6
    return _finish(c - cuts, "cover", "#7a7f87")


def _gear_outline(m, z, pa_deg=20.0, n=10):
    r, rb = m * z / 2, m * z / 2 * math.cos(math.radians(pa_deg))
    ra, rf = r + m, r - 1.25 * m
    inv = lambda a: math.tan(a) - a
    half0 = math.pi / (2 * z) + inv(math.radians(pa_deg))  # 기초원에서 이 중심까지 반각
    radii = [rf] + [rb + (ra - rb) * i / n for i in range(n + 1)]
    half = [half0 if R <= rb else half0 - inv(math.acos(rb / R)) for R in radii]
    pts = []
    for k in range(z):
        c = 2 * math.pi * k / z
        side = [(R, c - h) for R, h in zip(radii, half)]
        for R, a in side + [(R, 2 * c - a) for R, a in reversed(side)]:
            pts.append((R * math.cos(a), R * math.sin(a)))
    return pts


def pinion_body():
    g = _prism(_gear_outline(MODULE, TEETH), *reversed(Z_GEAR))
    g = g + _cyl(0, 0, 8.0, Z_GEAR[0], Z_MOTOR_OUT) + _cyl(0, 0, SPIGOT_D / 2, Z_MOTOR_OUT, Z_MOTOR_OUT + 1.0)  # 허브 + 모터 Ø5 구멍 억지끼움 돌기
    cuts = []
    for k in range(4):  # M2.5, 머리는 아랫면에 묻힘
        x, y = 6 * math.cos(math.pi / 4 + k * math.pi / 2), 6 * math.sin(math.pi / 4 + k * math.pi / 2)
        cuts += [_cyl(x, y, 1.35, Z_GEAR[1] - 1, Z_MOTOR_OUT + 2), _cyl(x, y, 2.5, Z_GEAR[1] - 1, Z_GEAR[1] + 3)]
    return _finish(g - cuts, "pinion", "#d9b23a")


def rack_body():
    """랙 A, 손가락 면 u=0 이 y=0 인 자기 좌표. 이 위치는 간격 GAP0 에서 피니언 각도 0 과 맞물리도록 정함."""
    p = math.pi * MODULE
    bar = _box(RACK_ROOT_X, RACK_BACK_X, -RACK_LEN, 0, *reversed(Z_GEAR))
    tip_h, root_h = p / 4 - MODULE * math.tan(math.radians(20)), p / 4 + 1.25 * MODULE * math.tan(math.radians(20))
    teeth = []
    k0 = math.ceil((TEETH_U[0] + GAP0 / 2 - p / 2) / p)
    while True:  # 이 중심: y = p/2 + k p (조립 자세에서), u = y - GAP0/2
        u = p / 2 + k0 * p - GAP0 / 2
        if u > TEETH_U[1]:
            break
        teeth.append(_prism([(RACK_ROOT_X + 0.01, u - root_h), (RACK_ROOT_X + 0.01, u + root_h),
                             (RACK_TIP_X, u + tip_h), (RACK_TIP_X, u - tip_h)], *reversed(Z_GEAR)))
        k0 += 1
    tab = _box(*TAB_X, *TAB_U, TAB_BOT, Z_GEAR[1] + 0.01)
    r = bar + teeth + tab
    xm = sum(TAB_X) / 2
    r = r - [bd.Pos(xm, -3.5, z) * bd.Rot(90, 0, 0) * bd.Cylinder(1.3, 7) for z in (Z_FINGER_TOP - 3, Z_FINGER_TOP - 9)]
    return _finish(r, "rack", "#3f6fb5")


def finger_body():
    """손가락 A, 안쪽(잡는) 면이 y=0, 바깥쪽 +Y."""
    f = _box(-FINGER_W / 2, FINGER_W / 2, 0, FINGER_T, Z_FINGER_TOP - FINGER_H, Z_FINGER_TOP)
    f = f - bd.Pos(0, GROOVE_D - GROOVE_R, GROOVE_ZC) * bd.Rot(0, 90, 0) * bd.Cylinder(GROOVE_R, FINGER_W + 2)
    xm = sum(TAB_X) / 2
    for z in (Z_FINGER_TOP - 3, Z_FINGER_TOP - 9):
        f = f - bd.Pos(xm, FINGER_T / 2, z) * bd.Rot(90, 0, 0) * bd.Cylinder(1.7, FINGER_T + 2)
        f = f - bd.Pos(xm, (3 + FINGER_T + 1) / 2, z) * bd.Rot(90, 0, 0) * bd.Cylinder(3.1, FINGER_T - 2)  # 머리 자리: 살 3 mm 남김 (M3x10 이 탭에 7 mm)
    return _finish(f, "finger", "#c8553d")


def pin_body():
    """모터 고정 핀, 조립 좌표에서 원점(x=y=0)에 놓인 하나. 머리 윗면은 덱 윗면보다 0.2 낮음."""
    top = Z_ADAPTER - 0.2
    p = _cyl(0, 0, PIN_HEAD_D / 2, top - PIN_HEAD_H, top) + _cyl(0, 0, PIN_D / 2, Z_DECK - PIN_IN_MOTOR, top - PIN_HEAD_H)
    return _finish(p, "pin", "#e0e0e0")


def motor_ref():
    m = bd.Pos(0, 0, Z_DECK - 35.0) * P["motor"]  # 뒷면 z35 -> 덱 아랫면
    m.label, m.color = "motor_MS3008", "#222222"
    return m


def gripper_at(gap):
    assert GAP_MIN <= gap <= GAP_MAX, gap
    yf = gap / 2
    theta = math.degrees((gap - GAP0) / 2 / PITCH_R)  # 반시계 = 벌어짐
    rack, finger = rack_body(), finger_body()
    parts = [adapter_body(), body_body(), cover_body(), motor_ref(), bd.Rot(0, 0, theta) * pinion_body()]
    pin = pin_body()
    for i, (x, y) in enumerate(M2_MOTOR):
        p = bd.Pos(x, y, 0) * pin
        p.label = f"pin_{i}"
        parts.append(p)
    for name, rot in (("a", 0), ("b", 180)):
        r, f = bd.Rot(0, 0, rot) * bd.Pos(0, yf, 0) * rack, bd.Rot(0, 0, rot) * bd.Pos(0, yf, 0) * finger
        r.label, f.label = f"rack_{name}", f"finger_{name}"
        parts += [r, f]
    return bd.Compound(children=parts, label="servo_gripper")


@model
def servo_gripper():
    return gripper_at(GAP)


@model
def servo_gripper_closed():
    return gripper_at(GAP_MIN)


@model
def servo_gripper_open():
    return gripper_at(GAP_MAX)


# 출력용 부품 (조립 좌표 그대로; 출력 방향은 슬라이서에서)
@model
def adapter():
    return adapter_body()


@model
def body():
    return body_body()


@model
def cover():
    return cover_body()


@model
def pinion():
    return pinion_body()


@model
def rack():
    return rack_body()


@model
def finger():
    return finger_body()


@model
def pin():
    return pin_body()


if __name__ == "__main__":
    servo_gripper()
    servo_gripper_closed()
    servo_gripper_open()
    for m in (adapter, body, cover, pinion, rack, finger, pin):
        m()
