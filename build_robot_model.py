"""한화 HCR-3A CAD STL(부품 55개, CAD 자세 그대로) → 링크별로 합치고 가볍게 줄여 robot_model/ 에 저장.
   python build_robot_model.py "한화로봇 stl 파일"
관절축·영점은 실제 로봇 30자세(관절값↔플랜지 좌표)로 맞춘 값 (위치 RMS 0.01 mm): robot_model/hcr3a.json"""
import sys
from pathlib import Path

import fast_simplification as fs
import numpy as np
import trimesh

# 파일 이름 끝 번호 → 링크 (0 베이스 … 6 플랜지). 관절 링 위치(bounding box)로 나눔
LINKS = [
    "1 1_2 1_3 1_6 1_9 2 3 4",  # 1_1, 1_4 = 바닥 케이블·커넥터: 팔이 아니라 뺌
    "1_5 1_7 1_8 1_20 1_21 2_1 3_1",
    "1_17 1_18 1_19 1_27 1_29 1_31 2_3 3_3 2_5 3_5 1_28 1_30",
    "1_10 1_11 1_23 1_24 1_26 2_4 3_4 1_22 1_25",
    "1_35 1_36 1_37 1_38 1_39 2_6 3_6",
    "1_12 1_13 1_14 1_15 1_16 2_2 3_2",
    "1_32 1_33 1_34",
]
# 색: 한화 CAD 렌더 기준. 베이스·링크1·2 검정, 링크3~5 주황, 플랜지 회색. 아래는 부품별 예외 (RGB)
BLACK, ORANGE = (28, 28, 30), (214, 108, 18)
LINK_COLOR = [BLACK, BLACK, BLACK, ORANGE, ORANGE, ORANGE, (150, 150, 155)]
COLORS = {
    **dict.fromkeys("1_11 1_28 1_30 1_22 1_25 1_35 1_36".split(), BLACK),  # 주황 링크 사이 검정 관절 링
    **dict.fromkeys("1_14 1_16".split(), (200, 195, 178)),  # J6 은색 링
    **dict.fromkeys("1 1_2 1_3 2 3 4".split(), (80, 80, 85)),  # 베이스 고정판과 나사
    **dict.fromkeys("1_33 1_34".split(), (110, 110, 115)),  # 플랜지 커넥터
}
FACES_PER_PART = 20000
GRID_MM = 0.5  # quadric 감소가 안 먹는 부품(관절 링·커넥터)만 이 격자로 꼭짓점을 합침: 격자 군집은 표면에 줄무늬가 생김


def cluster(m, grid):
    keys, inv = np.unique(np.round(m.vertices / grid).astype(np.int64), axis=0, return_inverse=True)
    f = inv.ravel()[m.faces]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    out = trimesh.Trimesh(keys * grid, f, process=False)
    out.update_faces(out.unique_faces())
    return out


def shrink(m):
    if len(m.faces) <= FACES_PER_PART:
        return m
    v, f = fs.simplify(m.vertices, m.faces, 1 - FACES_PER_PART / len(m.faces))
    return trimesh.Trimesh(v, f) if len(f) < 3 * FACES_PER_PART else cluster(m, GRID_MM)


src, out = Path(sys.argv[1]), Path("robot_model")
files = {f.stem.split("3D-")[-1]: f for f in src.glob("*.STL")}
assert sorted(files) == sorted([*(k for l in LINKS for k in l.split()), "1_1", "1_4"]), "STL 파일 목록이 LINKS와 다릅니다"
out.mkdir(exist_ok=True)
for i, names in enumerate(LINKS):
    parts = []
    for k in names.split():
        part = shrink(trimesh.load_mesh(files[k]))
        part.visual.face_colors = (*COLORS.get(k, LINK_COLOR[i]), 255)
        parts.append(part)
    m = trimesh.util.concatenate(parts)
    m.export(out / f"link{i}.ply")  # PLY: 면마다 색을 담을 수 있음 (STL은 색 없음)
    print(f"link{i}: {len(m.faces)} faces")
