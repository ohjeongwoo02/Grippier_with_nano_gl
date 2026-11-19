# M3 / M4 나사 분류 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 흩어져 누운 M3/M4 렌치볼트를 NANO-GL로 찾아 판정하고, HCR-3A + MHZ2-16D로 집어 M3/M4 통에 넣는 PC 프로그램.

**Architecture:** 인식은 하드웨어 없이 테스트되는 순수 함수(`screw_detect.py`), 좌표·안전 계산도 순수 함수(`screw_sort.py` 앞부분), 로봇·카메라·그리퍼를 쓰는 루프는 `screw_sort.py`의 `run()`. 로봇 통신은 `handeye_calib.py`의 `RobotPose`, `send_script`, `move_cmd`, `cam_to_base`, `far_enough`를 그대로 가져다 쓴다. 실물 값은 `sort_config.json` 하나.

**Tech Stack:** Python, numpy, opencv-python(<5), MechEyeAPI. 새 의존성 없음.

**Spec:** `docs/superpowers/specs/2026-11-18-screw-sorting-design.md`

## Global Constraints

- PC 하나가 전부 지휘 (방식 A). PLC·Modbus·`robot_ui.py` 안 씀.
- 로봇 `192.168.100.111` (상태 8001, 명령 20001), 카메라 `192.168.23.100`.
- 기준값: M3 머리 5.5 mm / 몸통 3 mm, M4 머리 7.0 mm / 몸통 4 mm.
- 오분류보다 건너뛰기: 확신 없으면 `size=None`.
- 손가락 끝 목표가 `테이블 높이 + 1 mm`보다 낮거나 작업 상자 밖이면 이동 명령을 보내지 않는다.
- 이동 속도 기본 20 mm/s (`SLOW_V`), 마지막 하강은 설정값(기본 5 mm/s).
- ESC / 창 닫기 / 예외 → `send_script("moveStop()")`.
- 한 번 촬영에 하나만 집는다. 같은 볼트(이전 시도 위치 3 mm 이내) 3회 실패 시 건너뜀.
- 테스트는 기존 방식: `python test_xxx.py` 실행 → 마지막 줄 `ok`. pytest 없음.
- 실행은 `.venv/Scripts/python.exe`.

## Review Focus

1. 빈 작업대 → `detect_screws`가 `[]`, 루프는 촬영 자세로 돌아와 "볼트 없음"으로 정상 종료. (Task 1 `test_empty_table`, Task 5 루프 종료 조건)
2. 이미지 가장자리에 걸린 볼트 → 길이를 잘못 재므로 `skip="edge"`. (Task 1 `test_edge_screw_skipped`)
3. 볼트 주변 3D 점이 부족(금속 반사, 그림자) → 평면 매핑 실패로 `skip="no 3d"`, 예외로 죽지 않음. (Task 1 `test_sparse_cloud_skips`)
4. 볼트 축 각도가 ±180° 경계 근처 → J6 회전이 최소이고 rz가 [-180, 180) 안. (Task 2 `test_rz_minimal_turn`)
5. 맞닿거나 교차한 볼트 두 개 → M3/M4로 판정되지 않음. (Task 1 `test_crossed_screws_not_classified`)

---

## 파일 구성

| 파일 | 책임 |
|---|---|
| `screw_detect.py` (새로) | 회색 이미지 + 정렬된 포인트클라우드 → `Screw` 목록 (카메라 좌표). 하드웨어 모름 |
| `screw_sort.py` (새로) | 설정 읽기, 집기 자세 계산, 안전 검사, 카메라 촬영, 그리퍼, 이동 대기, 메인 루프, CLI |
| `sort_config.json` (새로) | 실물 값 (촬영 자세, 통 자세, 작업 상자, TCP, 그리퍼 명령 등) |
| `test_screw_detect.py`, `test_screw_sort.py` (새로) | 합성 데이터 테스트 |

`handeye_calib.py`는 고치지 않는다. `robot_calib()` 안의 `go()`는 클로저라 재사용할 수 없어서, `screw_sort.py`에 짧은 `move_and_wait()`를 따로 둔다 (캘리브레이션 코드를 건드리지 않기 위한 의도적 중복).

---

### Task 1: 볼트 인식과 M3/M4 판정

**Files:**
- Create: `screw_detect.py`
- Test: `test_screw_detect.py`

**Interfaces:**
- Consumes: `camera_check.fit_plane(pts) -> (n, d)`
- Produces:
  ```python
  @dataclass
  class Screw:
      size: str | None          # "M3", "M4", None
      head_mm: float            # 측정 머리 지름 (못 재면 nan)
      shank_mm: float           # 측정 몸통 굵기
      grasp_cam: np.ndarray     # (3,) 집을 점, 카메라 좌표 mm, 테이블 평면 위
      axis_cam: np.ndarray      # (3,) 단위벡터, 머리 → 끝, 테이블 평면 안
      bbox_px: tuple            # (x, y, w, h)
      skip: str | None          # None이면 집어도 됨. "edge" | "no 3d" | "size" | "crowded"
  detect_screws(gray: np.ndarray, cloud: np.ndarray, p: dict = DEFAULTS) -> list[Screw]
  draw_screws(gray: np.ndarray, screws: list[Screw]) -> np.ndarray   # BGR 표시용
  DEFAULTS = {"tol_mm": 0.5, "grip_from_head_mm": 3.0, "finger_clear_mm": 8.0,
              "min_area_px": 40, "fit_margin_px": 20, "min_fit_pts": 50}
  ```

**알고리즘 (작업자가 정할 수 없는 부분만):**
1. 전경: 회색 이미지 Otsu 이진화. 전경이 적은 쪽(픽셀 수가 적은 쪽)을 볼트로 본다 (조명에 따라 볼트가 밝게도 어둡게도 찍힘). 3×3 열기, `min_area_px` 미만 덩어리 버림.
2. 테이블 평면: 유효한 3D 점 전체에 `fit_plane`.
3. 픽셀 → mm: 덩어리 bbox를 `fit_margin_px` 넓힌 창에서, 전경이 아니고 3D가 유효한 점들로 `(u, v, 1) → (X, Y, Z)` 선형 최소제곱을 맞춘다. 점이 `min_fit_pts` 미만이면 `skip="no 3d"`. 이 매핑으로 덩어리의 모든 픽셀을 카메라 좌표(테이블 평면 위)로 옮긴다. 금속 위 3D 점이 빠져도 주변 테이블로 잴 수 있게 하기 위함.
4. mm 좌표에서 PCA로 축 방향. 축 방향 0.5 mm 간격으로 축 직각 폭 프로파일을 잰다. 양 끝 25% 중 폭 중앙값이 큰 쪽이 머리. `head_mm` = 머리 쪽 끝 2 mm 구간 폭의 최댓값, `shank_mm` = 가운데 50% 구간 폭의 중앙값.
5. 판정: `|head-5.5|<=tol` 이고 `|shank-3|<=tol` → "M3", 7.0/4.0 → "M4", 아니면 `size=None, skip="size"`.
6. `grasp_cam` = 머리 끝 + `axis * (머리 길이 + grip_from_head_mm)`. 머리 길이는 폭이 `(head+shank)/2` 이상인 머리 쪽 구간 길이.
7. 덩어리가 이미지 테두리에 닿으면 `skip="edge"`. 집을 점 중심, 축 직각 방향 ±`finger_clear_mm`, 축 방향 ±3 mm 사각형 안에 다른 덩어리 픽셀이 있으면 `skip="crowded"`. 우선순위: edge > no 3d > size > crowded.

**합성 데이터 (테스트 헬퍼, 테스트 파일 안에 둔다):** `scene(screws, px_mm=0.25, z=350.0)` → (gray, cloud). 1280×1024 대신 400×400. 배경 회색 200, 볼트 40. 볼트 하나 = 머리 사각형(축 방향 길이 = 머리 높이 M3 3 mm / M4 4 mm, 폭 = 머리 지름) + 몸통 사각형(길이 L, 폭 = 몸통 지름), `cv2.fillPoly`로 회전해서 그린다. cloud는 평평한 테이블 `X=(u-200)*px_mm, Y=(v-200)*px_mm, Z=z`, 볼트 픽셀은 `nan` (금속에서 3D가 빠지는 최악의 경우).

- [ ] **Step 1: 실패하는 테스트 작성** — `test_screw_detect.py`

```python
def test_classifies_m3_and_m4():
    g, c = scene([("M3", (120, 120), 30.0, 12), ("M4", (280, 260), -60.0, 16)])  # 종류, 머리 위치 px, 축 각도°, 몸통 길이 mm
    s = sorted(detect_screws(g, c), key=lambda s: s.bbox_px[0])
    assert [x.size for x in s] == ["M3", "M4"] and all(x.skip is None for x in s)
    assert abs(s[0].head_mm - 5.5) < 0.4 and abs(s[1].shank_mm - 4.0) < 0.4

def test_axis_points_head_to_tip():
    # M3, 머리 끝 (120,120) px, 축 30°, px_mm 0.25 → 머리 끝 카메라 좌표 h0 = ((120-200)*0.25, (120-200)*0.25, 350)
    s = detect_screws(*scene([("M3", (120, 120), 30.0, 12)]))[0]
    d = np.array([np.cos(np.radians(30)), np.sin(np.radians(30)), 0])
    assert np.dot(s.axis_cam, d) > 0.99
    assert np.linalg.norm(s.grasp_cam - (h0 + d * (3.0 + 3.0))) < 0.5   # 머리 길이 3 + grip_from_head 3

def test_empty_table():            # 볼트 없음 → []
def test_edge_screw_skipped():     # 머리가 x=2 px에 걸친 볼트 → skip == "edge"
def test_sparse_cloud_skips():     # cloud 전체를 nan으로, 중앙만 일부 유효 → 예외 없이 skip == "no 3d"
def test_crossed_screws_not_classified():  # 같은 위치에 0°, 90° 두 개 → size가 "M3"/"M4"인 결과 없음
def test_crowded_screw_skipped():  # M3 몸통 옆 4 mm에 다른 볼트 평행 배치 → 두 볼트 모두 skip == "crowded"
def test_m35_like_rejected():      # 머리 6.25, 몸통 3.5 (중간 크기) → size None
```

`if __name__ == "__main__":`에서 전부 호출하고 `print("ok")`.

- [ ] **Step 2: 실패 확인** — `.venv/Scripts/python.exe test_screw_detect.py` → `ModuleNotFoundError: screw_detect`
- [ ] **Step 3: `screw_detect.py` 구현** — 위 Interfaces와 알고리즘. `draw_screws`는 bbox, 크기 라벨(M3 초록 / M4 파랑 / skip 사유 빨강), 집을 점 표시.
- [ ] **Step 4: 통과 확인** — 같은 명령 → `ok`. 기존 `test_camera_check.py`도 `ok`.
- [ ] **Step 5: 커밋** — `git add screw_detect.py test_screw_detect.py && git commit -m "Add screw detection and M3/M4 classification"`

---

### Task 2: 집기 자세 계산과 안전 검사

**Files:**
- Create: `screw_sort.py` (순수 함수 부분), `sort_config.json`
- Test: `test_screw_sort.py`

**Interfaces:**
- Consumes: `Screw` (Task 1), `handeye_calib.cam_to_base(p_cam, pose, calib, joints)`
- Produces:
  ```python
  load_config(path="sort_config.json") -> dict
  pick_poses(screw, shot_pose, shot_joints, calib, cfg) -> dict
      # {"above": [6], "grip": [6], "table_z": float}  플랜지 좌표 (x y z rx ry rz)
  check_safe(pose: list, cfg: dict, table_z: float) -> None   # 위반 시 ValueError(사유)
  ```

**`sort_config.json` 키와 초기값** (실물 값은 Task 3~5에서 채움; `null`이면 `load_config`가 ValueError로 어떤 키인지 알려준다):

```json
{
  "camera_ip": "192.168.23.100",
  "shot_pose": null,
  "bin_pose": {"M3": null, "M4": null},
  "work_box": {"x": [200, 700], "y": [-400, 200], "z": [-50, 400]},
  "tcp_z_mm": null,
  "grip_height_mm": 1.5,
  "approach_mm": 30,
  "pick_rx": 180.0, "pick_ry": 0.0,
  "jaw_rz_offset_deg": 90.0,
  "slow_v": 20, "final_v": 5, "acc": 80,
  "gripper": {"open": null, "close": null, "valve_s": 0.3},
  "detect": {}
}
```

`detect`는 `screw_detect.DEFAULTS`를 덮어쓰는 값.

**계산 규칙:**
- `g = cam_to_base(screw.grasp_cam, ...)`, `a = cam_to_base(grasp_cam + axis_cam, ...) - g`. `table_z = g[2]` (집을 점은 테이블 평면 위).
- 손가락 끝 z = `table_z + grip_height_mm`. 플랜지 z = 손가락 끝 z + `tcp_z_mm` (그리퍼는 수직, xy 오프셋 0 가정).
- `rz0 = degrees(atan2(a[1], a[0])) + jaw_rz_offset_deg`. 후보 `rz0`, `rz0+180`을 [-180, 180)으로 감싼 뒤 `shot_pose[5]`와 각도 차가 작은 쪽 (그리퍼 대칭이라 180° 차이는 같은 집기). 동률이면 `rz0` 쪽.
- `grip = [gx, gy, flange_z, pick_rx, pick_ry, rz]`, `above` = `grip`에서 z만 `+approach_mm`.
- `check_safe`: x, y, z가 `work_box` 밖이면 ValueError. `pose[2] - tcp_z_mm < table_z + 1.0`이면 ValueError("테이블에 너무 가까움").

- [ ] **Step 1: 실패하는 테스트 작성** — `test_screw_sort.py`. `calib`은 `{"convention": "Rz*Ry*Rx (deg)", "q6_sign": 0, "T_flange_cam": np.eye(4)}`, `shot_pose = [400, 0, 300, 0, 0, 0]`로 단순화 (카메라 = 플랜지, 회전 없음 → 카메라 점 + (400,0,300)).

```python
def test_grip_height_from_table():  # grasp_cam=(10,20,-300) → table_z=0, tcp_z=150 → grip z == 151.5, above z == 181.5
def test_rz_follows_axis():         # axis (1,0,0), offset 90 → rz == 90 또는 -90 중 shot rz(0)에 가까운 쪽 → ±90 둘 다 거리 90 → 결정적으로 90
def test_rz_minimal_turn():         # shot rz=170, 축 각도 85°, offset 90 → 후보 175 / -5 → 175; 결과는 항상 -180 <= rz < 180
def test_check_safe_rejects_low():  # grip z를 table_z + tcp_z + 0.5로 → ValueError
def test_check_safe_rejects_outside_box():  # x=900 → ValueError
def test_load_config_reports_null(tmp):     # shot_pose null인 파일 → ValueError 메시지에 "shot_pose"
```

- [ ] **Step 2: 실패 확인** — `.venv/Scripts/python.exe test_screw_sort.py` → `ModuleNotFoundError: screw_sort`
- [ ] **Step 3: 구현** — `screw_sort.py`에 `load_config`, `pick_poses`, `check_safe`. `sort_config.json` 위 내용으로 생성. `load_config`는 `null` 검사를 `run`에 필요한 키에만 한다 (`--detect` 모드는 `camera_ip`, `detect`만 필요 → `load_config(path, need=(...))` 인자로 필요한 키 지정).
- [ ] **Step 4: 통과 확인** → `ok`
- [ ] **Step 5: 커밋** — `git add screw_sort.py sort_config.json test_screw_sort.py && git commit -m "Add pick pose computation and safety checks"`

---

### Task 3: 인식만 하는 모드 (실물 확인, 로봇 안 움직임)

**Files:**
- Modify: `screw_sort.py` (촬영 함수 + CLI)

**Interfaces:**
- Consumes: `camera_check.connect(ip)`, `detect_screws`, `draw_screws`, `RobotPose`, `cam_to_base`
- Produces:
  ```python
  shoot_scene(camera) -> (gray: np.ndarray, cloud: np.ndarray)   # 2D 회색 + 정렬된 무텍스처 클라우드 (mm), .copy() 필수
  main()  # python screw_sort.py detect [--save]  |  python screw_sort.py run [--hover] [--no-grip]
  ```

`detect`: 카메라 연결 → 한 장 → 인식 → 창에 `draw_screws` 결과 → 각 볼트의 크기·측정값·skip·베이스 좌표(로봇이 연결되면 현재 자세로 `cam_to_base`)를 출력. `--save`면 `captures/scene_<시각>.npz`(gray, cloud, pose, joints) 저장 → 나중에 인식 튜닝·회귀 테스트용.

- [ ] **Step 1: 구현** — `shoot_scene`은 `camera_check.capture()`와 같은 API 호출(`capture_2d_and_3d`, `get_untextured_point_cloud`), 컬러면 회색으로 변환. 카메라는 한 번 연결해서 루프 동안 유지.
- [ ] **Step 2: 실물 확인 (사용자와 함께)** — 사용자가 로봇을 작업대 위 약 30~40 cm에서 아래를 보게 두고 M3 3개, M4 3개를 흩어 놓는다. `.venv/Scripts/python.exe screw_sort.py detect --save` 실행.
  통과 기준: 떨어져 있는 6개 모두 올바른 크기, 오분류 0. 틀리면 `sort_config.json`의 `detect` 값(`tol_mm` 등)을 조정하고, 알고리즘 문제면 저장한 npz로 `test_screw_detect.py`에 실물 회귀 테스트를 추가한 뒤 고친다.
- [ ] **Step 3: 촬영 자세 기록** — 그 자세를 `sort_config.json`의 `shot_pose`에 기록 (상태 스트림에서 읽은 값).
- [ ] **Step 4: 커밋** — `git add screw_sort.py sort_config.json && git commit -m "Add detect-only mode for screw sorting"` (npz는 `captures/`라 커밋 안 됨)

---

### Task 4: 그리퍼 명령 확인

**Files:**
- Modify: `screw_sort.py`, `sort_config.json`

**Interfaces:**
- Produces: `gripper(cfg, action: str) -> None` — `action`은 `"open"` / `"close"`. `send_script(cfg["gripper"][action])` 후 `valve_s`만큼 대기.

설정에 스크립트 줄을 통째로 넣는 이유: Rodi 스크립트의 디지털 출력 함수 이름을 아직 모른다. 단동/복동 솔레노이드 차이도 스크립트 줄 안에서 처리된다 (복동이면 한 줄에 두 명령을 `;`로, 그게 안 되면 리스트로 받아 차례로 보냄 — 실물 확인 후 결정).

- [ ] **Step 1: 함수 이름 찾기 (사용자와 함께)** — Rodi 매뉴얼 / 티치펜던트의 스크립트 도움말에서 디지털 출력 함수를 찾는다. 밸브가 연결된 출력 번호를 확인.
- [ ] **Step 2: 한 줄씩 시험** — 로봇은 정지 상태로 두고 `send_script("<열기 명령>")` → 그리퍼가 열리는지, `"<닫기 명령>"` → 닫히는지 눈으로 확인. 통과하면 `sort_config.json`의 `gripper.open/close`에 기록.
- [ ] **Step 3: `gripper()` 구현** + `python screw_sort.py grip open|close` 하위 명령 추가.
- [ ] **Step 4: 실물 확인** — `grip open`, `grip close` 각각 동작.
- [ ] **Step 5: 커밋** — `git commit -am "Add gripper control via robot digital output"`

---

### Task 5: 분류 루프

**Files:**
- Modify: `screw_sort.py`
- Test: `test_screw_sort.py`

**Interfaces:**
- Consumes: Task 1~4 전부, `send_script`, `move_cmd(pose, v, a)`, `far_enough`, `RobotPose.still_pose()`
- Produces:
  ```python
  move_and_wait(robot, pose, cfg, v=None, timeout=60) -> None
      # move_cmd 전송(ACK 지연 socket.timeout은 무시) → 도착(far_enough(cur, pose, mm=1.0, deg=0.5)가 False이고 still_pose 있음)까지 대기.
      # 대기 중 cv2.waitKey(30)로 ESC 확인 → moveStop 후 KeyboardInterrupt. 시간 초과 → moveStop 후 RuntimeError.
  choose_target(cands: list[tuple[Screw, dict]], failed: list[tuple[np.ndarray, int]]) -> tuple[Screw, dict] | None
      # cands = (Screw, pick_poses 결과). failed = (grip xy 위치, 실패 횟수).
      # skip None인 것 중 첫째. 단 grip xy가 횟수 3 이상인 failed 위치와 3 mm 이내면 제외.
  run(cfg, hover=False, grip=True) -> None
  ```

**루프 (스펙 순서 그대로):** `shot_pose`로 이동 → `still_pose` 대기 → 촬영 + 그 순간 `robot.history[-1][1]`, `robot.joints` 기록 → 인식 → 후보마다 `pick_poses` + `check_safe` (실패하면 그 볼트 skip, 사유 출력) → `choose_target` → 없으면 "볼트 없음" 출력 후 종료 → `gripper open` → `above` (slow_v) → `grip` (final_v) → `close` → `above` → `bin_pose[size]` → `open` → 반복. 집은 위치를 `failed`에 +1로 기록하고, 다음 촬영에서 같은 위치(3 mm 이내)에 볼트가 없으면 그 기록을 지운다.
`hover=True`: `grip` 자세 z에 +20 mm (테이블에 닿지 않고 위치·방향만 확인). `grip=False`: 그리퍼 명령 생략.
전체를 `try/except/finally`로 감싸 예외·ESC 시 `moveStop()`, 카메라 disconnect.

- [ ] **Step 1: 실패하는 테스트 작성** — 하드웨어 없는 부분만:

```python
def test_choose_target_skips_failed_three_times():
    # 후보 2개, 첫째 grip 위치 근처(2 mm)에 failed 3회 → 둘째 반환
def test_choose_target_none_when_all_skipped():
    # 모든 Screw.skip이 "size" → None
```

- [ ] **Step 2: 실패 확인** → `ImportError` / `AttributeError: choose_target`
- [ ] **Step 3: `move_and_wait`, `choose_target`, `run` 구현** + `run` 하위 명령.
- [ ] **Step 4: 테스트 통과** → `ok`
- [ ] **Step 5: 손가락 오프셋·방향 실물 맞추기 (사용자와 함께)** — 사용자가 `tcp_z_mm`(플랜지 → 손가락 끝)을 재서 기록, 통 위 자세 `bin_pose`를 기록. 볼트 하나만 두고 `run --hover --no-grip`: 그리퍼가 볼트 20 mm 위에서 멈춘다. 확인: 손가락 사이 중심이 몸통 위, 손가락 닫히는 방향이 축과 직각. 직각이 아니면 `jaw_rz_offset_deg`를 0/90/180/-90 중 맞는 값으로 고친다. 중심이 어긋나면 그 차이를 사용자에게 보고 (캘리브레이션 `base_offset_mm` 재검토 대상).
- [ ] **Step 6: 실물 분류 (사용자와 함께)** — `run`으로 M3 3개 + M4 3개. 통과 기준: 오분류 0, 손가락이 테이블을 긁지 않음, ESC 누르면 즉시 정지. 집기 실패가 잦으면 `grip_height_mm`부터 0.5 mm 단위로 조정.
- [ ] **Step 7: 커밋** — `git commit -am "Add screw sorting loop"`

---

## Self-review 메모

- 스펙 대응: 인식(Task 1), 집는 곳·높이·방향(Task 2), 그리퍼(Task 4), 안전·ESC·도착 확인·3회 실패(Task 2, 5), 설정 파일(Task 2), 실물 검증(Task 3~5). 스펙의 "집기 직전 저공 재촬영"은 위험 대응 검토 항목이라 계획에 넣지 않음.
- 하드웨어 단계(Task 3~5의 실물 확인)는 사용자가 옆에 있어야 한다.
