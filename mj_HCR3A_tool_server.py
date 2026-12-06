"""
한화 HCR-3A 협동로봇 + 10 cm 툴 순기구학 (MuJoCo + FastAPI)
===========================================================

- mj_HCR3A_fk_server.py 의 툴 플랜지에 길이 10 cm 의 툴(펜)을 단 버전
    - 툴은 툴 플랜지가 향하는 방향(z6)으로 곧게 뻗음
    - 툴 끝 = DH 프레임 {6} 원점(툴 플랜지 면 중심)에서 z6 방향으로 TOOL_LEN = 0.10 m
    - 툴 끝의 자세는 프레임 {6} 과 같음 (축 방향만 같고 원점만 툴 끝으로 옮김)
    - /fk 출력과 /marker 위치는 모두 툴 끝 기준
- 참고자료/Body HCR3A R00 3D.stp 의 치수와 색을 참고해 만든 HCR-3A 6축 협동로봇 모델
    - STL 메시 대신 MuJoCo 기본 도형(cylinder, sphere)으로 링크 모양을 근사함
    - 색: 아래쪽 몸체(베이스 ~ J3) 진회색, 위쪽 몸체(아래팔 ~ J6) 주황, 관절 링 베이지, 툴 플랜지 은색
- 관절 배치는 UR 계열과 같은 형태: 팔 3축(J1~J3) + 서로 어긋난 손목 3축(J4~J6)
    - 관절 1 (Base)    : 수직축(+z) 둘레로 회전
    - 관절 2 (Shoulder): 수평축 둘레로 회전, 위팔(link2)을 기울임
    - 관절 3 (Elbow)   : 관절 2 와 나란한 축 둘레로 회전, 아래팔(link3)을 굽힘
    - 관절 4 (Wrist 1) : 관절 2, 3 과 나란한 축 둘레로 회전
    - 관절 5 (Wrist 2) : 관절 4 에 수직인 축 둘레로 회전
    - 관절 6 (Wrist 3) : 툴 플랜지 축 둘레로 회전
    - PUMA 와 달리 손목 세 축이 한 점에서 만나지 않음 (d5, d6 만큼 어긋남)
- 기구 치수는 한화 HCR-3A Classic DH 파라미터 (참고자료/Hanwha_HCR_3A.pdf) 에 d2 실측값을 반영해 사용

    | i | theta_i0 | d_i (m) | a_i (m) | alpha_i |
    |---|----------|---------|---------|---------|
    | 1 | 0        | 0.1396  | 0       |  pi/2   |
    | 2 | pi/2     | 0.0021  | 0.2010  |  0      |
    | 3 | 0        | 0       | 0.2815  |  0      |
    | 4 | pi/2     | 0.1465  | 0       |  pi/2   |
    | 5 | 0        | 0.1475  | 0       | -pi/2   |
    | 6 | 0        | 0.1520  | 0       |  0      |

    - d2: 원래 표에는 0 이지만 실측 0.0021 m (참고자료/hanwha/joint_stream_client.py, STEP 파일과도 일치)
    - 월드 좌표계 = DH 프레임 {0} (베이스 바닥 중심, z 위쪽)

- 입력 관절각 = 로봇 컨트롤러(티치펜던트)가 쓰는 관절각
    - DH 관절 변위 q 와의 관계 (실측으로 확인, 참고자료/hanwha/joint_stream_client.py)
        q_i = theta_i(입력) + (0, 90, 0, 90, 0, 0)_i   [deg]
        theta_i(DH) = theta_i0 + q_i
    - 관절 6 의 대응은 위치 측정으로는 정할 수 없어 아직 미확정
- 각도 기준
    - 초기 자세 = Home (0, -90, -90, -90, 90, 0): 위팔 수직, 아래팔 수평(+x 방향), 툴 플랜지 아래쪽
    - (0, -90, 0, -90, 0, 0) 이면 위팔, 아래팔이 수직으로 서고 툴 플랜지는 -y 방향을 향함 (STEP 파일의 자세)
    - theta_2 = 0 이면 위팔이 수평으로 누운 자세
    - theta_1: 위에서 내려다볼 때 반시계 방향이 +
    - theta_2: 위팔이 -x 쪽으로 기우는 방향이 + (관절 축 = -y)
    - theta_3: 아래팔이 위팔 연장선에서 -x 쪽으로 굽는 방향이 + (관절 축 = -y)
    - theta_4: 손목이 -x 쪽으로 기우는 방향이 + (관절 축 = -y)
    - theta_5: STEP 파일 자세에서 위에서 내려다보면 반시계 방향이 + (관절 축 = +z)
    - theta_6: 툴 플랜지가 향하는 방향을 축으로 오른손 법칙 방향이 +
- FastAPI 로 외부에서 관절각을 입력하면 로봇이 움직이고, 툴 끝의 위치 (x, y, z) 와 자세 R 을 돌려줍니다.
- MuJoCo passive viewer 로 로봇 자세를 실시간으로 관찰합니다.

사전 준비
---------
    pip install mujoco fastapi uvicorn

실행
----
    mjpython mj_HCR3A_tool_server.py    # macOS (passive viewer 는 mjpython 필요)
    python mj_HCR3A_tool_server.py      # Linux / Windows

외부 제어 예시
--------------
    curl -X POST http://localhost:8000/fk \
         -H "Content-Type: application/json" \
         -d '{"theta_1": 0, "theta_2": -90, "theta_3": -90, "theta_4": -90, "theta_5": 90, "theta_6": 0}'

    → {"x": ..., "y": ..., "z": ..., "R": [[...], [...], [...]]}

    # 현재 툴 끝(ee) 위치에 마커 찍기
    curl -X POST http://localhost:8000/marker

    → {"x": ..., "y": ..., "z": ..., "count": 찍힌 마커 개수}

    # 찍은 마커 모두 지우기
    curl -X DELETE http://localhost:8000/marker

    → {"count": 0}

    브라우저에서 http://localhost:8000/docs 로도 테스트할 수 있습니다.

화면 제어
---------
    viewer 오른쪽 패널의 Control 슬라이더(theta_1 ~ theta_6, 단위 deg)로 관절각을 바꿀 수 있습니다.
    API 로 보낸 값도 슬라이더에 그대로 반영됩니다.

입력 / 출력 단위
----------------
- 입력 theta_1 ~ theta_6 : 컨트롤러 관절각, 도(deg)
- 출력 x, y, z           : 툴 끝 위치 (m) = DH 프레임 {6} 원점 + TOOL_LEN * z6
- 출력 R                 : 툴 끝의 자세 = DH 프레임 {6} 의 자세 (3x3 회전행렬, 열 = x6, y6, z6 축의 월드 방향)
                           z6 = 툴 플랜지와 툴이 향하는 방향
"""

import threading
import time

import numpy as np
import mujoco
import mujoco.viewer
import uvicorn
from fastapi import FastAPI
from pydantic import BaseModel

# ---------------------------------------------------------------------------
# 로봇 모델 (MJCF)
# ---------------------------------------------------------------------------
# 한화 HCR-3A Classic DH 파라미터 (m)
D1 = 0.1396  # 바닥 ~ 관절 2 축 높이
D2 = 0.0021  # 관절 2 축 방향 어긋남 (DH 표에는 0, 실측값)
A2 = 0.2010  # 관절 2 축 ~ 관절 3 축 (위팔)
A3 = 0.2815  # 관절 3 축 ~ 관절 4 축 (아래팔)
D4 = 0.1465  # 관절 1 축 ~ 관절 5 축 옆 방향 거리
D5 = 0.1475  # 관절 4 축 ~ 관절 6 축 높이 차이
D6 = 0.1520  # 관절 5 축 ~ 툴 플랜지 면
TOOL_LEN = 0.10  # 툴 플랜지 면 ~ 툴 끝 (z6 방향)

# 링크 외형 치수 (m): STEP 파일에서 잰 값 (모양만 결정, 기구학과 무관)
R1 = 0.045   # J1 ~ J3 하우징 반지름
R2 = 0.0335  # J4 ~ J6 하우징 반지름

# 입력 관절각(컨트롤러) → DH 관절 변위 q 로 바꿀 때 더하는 값 (deg)
JOINT_OFFSET_DEG = np.array([0.0, 90.0, 0.0, 90.0, 0.0, 0.0])
HOME_DEG = [0.0, -90.0, -90.0, -90.0, 90.0, 0.0]  # 컨트롤러 Home 자세

# 아래 MJCF 는 DH 관절 변위 q = 0 (STEP 파일 자세) 기준으로 만듭니다.
# 모든 body 좌표계는 q = 0 에서 월드 좌표계와 같은 방향으로 둡니다.
# 관절 1, 5 축은 +z, 관절 2, 3, 4, 6 축은 -y 입니다. (DH 의 z0 ~ z5 와 같은 방향)
XML = f"""
<mujoco model="HCR3A">
  <compiler angle="radian"/>
  <option gravity="0 0 0"/>

  <asset>
    <texture name="grid" type="2d" builtin="checker" width="512" height="512"
             rgb1=".9 .9 .9" rgb2=".8 .8 .8"/>
    <material name="grid" texture="grid" texrepeat="8 8"/>
  </asset>

  <!-- 색은 STEP 파일의 부품 색을 따름 -->
  <default>
    <geom contype="0" conaffinity="0"/>
    <default class="base">  <geom rgba=".6 .6 .6 1"/>         </default>  <!-- 베이스: 회색 -->
    <default class="gray">  <geom rgba=".373 .376 .384 1"/>  </default>  <!-- J1 ~ J3 하우징: 진회색 -->
    <default class="orange"><geom rgba=".953 .451 .129 1"/>  </default>  <!-- 아래팔, J4 ~ J6 하우징: 주황 -->
    <default class="ring">  <geom rgba="1 .886 .753 1"/>      </default>  <!-- 관절 회전 링: 베이지 -->
    <default class="band">  <geom rgba=".05 .05 .05 1"/>     </default>  <!-- 관절 고무 밴드: 검정 -->
    <default class="silver"><geom rgba=".69 .69 .69 1"/>     </default>  <!-- 툴 플랜지: 은색 -->
    <default class="tool">  <geom rgba=".15 .25 .65 1"/>     </default>  <!-- 툴(펜): 파랑 -->
  </default>

  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true"/>

    <!-- x-y 평면 바닥판 -->
    <geom type="plane" size="1 1 0.1" pos="0 0 -0.001" material="grid"/>

    <!-- 월드 좌표축: x (빨강), y (초록), z (파랑) -->
    <geom type="capsule" fromto="0 0 0 0.9 0 0" size="0.003" rgba="1 0 0 1"/>
    <geom type="capsule" fromto="0 0 0 0 0.9 0" size="0.003" rgba="0 1 0 1"/>
    <geom type="capsule" fromto="0 0 0 0 0 0.9" size="0.003" rgba="0 0 1 1"/>

    <!-- 베이스 (고정) -->
    <geom class="base" type="cylinder" size="0.064 0.0075" pos="0 0 0.0075"/>
    <geom class="base" type="cylinder" size="0.050 0.013" pos="0 0 0.028"/>
    <!-- 관절 1 링 -->
    <geom class="band" type="cylinder" size="0.0487 0.003" pos="0 0 0.034"/>
    <geom class="ring" type="cylinder" size="0.046 0.002" pos="0 0 0.039"/>

    <!-- 링크 1: Base (수직 원통 + 관절 2 하우징) -->
    <body name="link1" pos="0 0 0">
      <joint name="joint1" type="hinge" axis="0 0 1"/>
      <geom class="gray" type="cylinder" fromto="0 0 0.041 0 0 {D1}" size="{R1}"/>
      <geom class="gray" type="cylinder" fromto="0 -0.060 {D1} 0 0 {D1}" size="{R1}"/>
      <geom class="gray" type="sphere" pos="0 0 {D1}" size="{R1}"/>
      <!-- 관절 2 링 -->
      <geom class="ring" type="cylinder" fromto="0 -0.067 {D1} 0 -0.071 {D1}" size="0.046"/>
      <geom class="band" type="cylinder" fromto="0 -0.060 {D1} 0 -0.067 {D1}" size="0.0487"/>

      <!-- 링크 2: Shoulder (위팔, 관절 2 하우징 ~ 관절 3 하우징) -->
      <!-- d2: 관절 2 축(-y) 방향으로 D2 만큼 어긋남 -->
      <body name="link2" pos="0 -{D2} {D1}">
        <joint name="joint2" type="hinge" axis="0 -1 0"/>
        <geom class="gray" type="cylinder" fromto="0 -0.071 0 0 -0.165 0" size="{R1}"/>
        <geom class="gray" type="sphere" pos="0 -0.165 0" size="{R1}"/>
        <geom class="gray" type="cylinder" fromto="0 -0.170 0 0 -0.170 {A2}" size="0.036"/>
        <geom class="gray" type="sphere" pos="0 -0.165 {A2}" size="{R1}"/>
        <geom class="gray" type="cylinder" fromto="0 -0.165 {A2} 0 -0.071 {A2}" size="{R1}"/>
        <!-- 관절 3 링 -->
        <geom class="ring" type="cylinder" fromto="0 -0.067 {A2} 0 -0.071 {A2}" size="0.046"/>
        <geom class="band" type="cylinder" fromto="0 -0.060 {A2} 0 -0.067 {A2}" size="0.0487"/>

        <!-- 링크 3: Elbow (아래팔, 관절 3 ~ 관절 4 하우징) -->
        <body name="link3" pos="0 0 {A2}">
          <joint name="joint3" type="hinge" axis="0 -1 0"/>
          <geom class="orange" type="cylinder" fromto="0 -0.060 0 0 -0.018 0" size="{R1}"/>
          <geom class="orange" type="sphere" pos="0 -0.018 0" size="{R1}"/>
          <geom class="orange" type="cylinder" fromto="0 -0.002 0 0 -0.002 {A3}" size="0.026"/>
          <geom class="orange" type="cylinder" fromto="0 -0.096 {A3} 0 -0.006 {A3}" size="{R2}"/>
          <geom class="orange" type="sphere" pos="0 -0.006 {A3}" size="{R2}"/>
          <!-- 관절 4 링 -->
          <geom class="ring" type="cylinder" fromto="0 -0.100 {A3} 0 -0.104 {A3}" size="0.0345"/>
          <geom class="band" type="cylinder" fromto="0 -0.096 {A3} 0 -0.100 {A3}" size="0.0364"/>

          <!-- 링크 4: Wrist 1 (관절 4 ~ 관절 5 하우징) -->
          <body name="link4" pos="0 0 {A3}">
            <joint name="joint4" type="hinge" axis="0 -1 0"/>
            <geom class="orange" type="cylinder" fromto="0 -0.096 0 0 -{D4} 0" size="{R2}"/>
            <geom class="orange" type="sphere" pos="0 -{D4} 0" size="{R2}"/>
            <geom class="orange" type="cylinder" fromto="0 -{D4} 0 0 -{D4} 0.095" size="{R2}"/>
            <!-- 관절 5 링 -->
            <geom class="band" type="cylinder" fromto="0 -{D4} 0.095 0 -{D4} 0.099" size="0.0364"/>
            <geom class="ring" type="cylinder" fromto="0 -{D4} 0.099 0 -{D4} 0.103" size="0.0345"/>

            <!-- 링크 5: Wrist 2 (관절 5 ~ 관절 6 하우징) -->
            <body name="link5" pos="0 -{D4} {D5}">
              <joint name="joint5" type="hinge" axis="0 0 1"/>
              <geom class="orange" type="cylinder" fromto="0 0 {0.103 - D5} 0 0 0" size="{R2}"/>
              <geom class="orange" type="sphere" pos="0 0 0" size="{R2}"/>
              <geom class="orange" type="cylinder" fromto="0 0 0 0 -0.095 0" size="{R2}"/>
              <!-- 관절 6 링 -->
              <geom class="band" type="cylinder" fromto="0 -0.095 0 0 -0.099 0" size="0.0364"/>
              <geom class="ring" type="cylinder" fromto="0 -0.099 0 0 -0.103 0" size="0.0345"/>

              <!-- 링크 6: Wrist 3 (툴 플랜지), 원점 = 툴 플랜지 면 중심 -->
              <body name="link6" pos="0 -{D6} 0">
                <joint name="joint6" type="hinge" axis="0 -1 0"/>
                <geom class="silver" type="cylinder" fromto="0 {D6 - 0.103} 0 0 0.006 0" size="0.038"/>
                <geom type="cylinder" fromto="0 0.006 0 0 0 0" size="0.0315" rgba=".5 .5 .5 1"/>

                <!-- 툴(펜): 플랜지 면에서 z6 (= 이 body 의 -y) 방향으로 TOOL_LEN 만큼 뻗음 -->
                <geom class="silver" type="cylinder" fromto="0 0 0 0 -0.030 0" size="0.020"/>
                <geom class="tool" type="cylinder" fromto="0 -0.030 0 0 -{TOOL_LEN - 0.025} 0" size="0.009"/>
                <geom class="band" type="capsule" fromto="0 -{TOOL_LEN - 0.025} 0 0 -{TOOL_LEN - 0.004} 0" size="0.004"/>

                <!-- 툴 끝 좌표축 (DH 프레임 {{6}} 과 같은 방향): x6 (빨강), y6 (초록), z6 (파랑) -->
                <geom type="capsule" fromto="0 -{TOOL_LEN} 0 -0.08 -{TOOL_LEN} 0" size="0.004" rgba="1 0 0 1"/>
                <geom type="capsule" fromto="0 -{TOOL_LEN} 0 0 -{TOOL_LEN} -0.08" size="0.004" rgba="0 1 0 1"/>
                <geom type="capsule" fromto="0 -{TOOL_LEN} 0 0 -{TOOL_LEN + 0.08} 0" size="0.004" rgba="0 0 1 1"/>

                <!-- 툴 끝: 관절각 0 에서 x6 = -x, y6 = -z, z6 = -y -->
                <site name="tool_end" pos="0 -{TOOL_LEN} 0" xyaxes="-1 0 0 0 0 -1" size="0.01"/>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>
  </worldbody>

  <!-- viewer 오른쪽 Control 패널 슬라이더 (단위: deg, 물리 구동 없이 자세 지령으로만 사용) -->
  <actuator>
    <general name="theta_1" joint="joint1" ctrlrange="-180 180"/>
    <general name="theta_2" joint="joint2" ctrlrange="-180 180"/>
    <general name="theta_3" joint="joint3" ctrlrange="-180 180"/>
    <general name="theta_4" joint="joint4" ctrlrange="-180 180"/>
    <general name="theta_5" joint="joint5" ctrlrange="-180 180"/>
    <general name="theta_6" joint="joint6" ctrlrange="-180 180"/>
  </actuator>
</mujoco>
"""

model = mujoco.MjModel.from_xml_string(XML)
data = mujoco.MjData(model)
TOOL_ID = model.site("tool_end").id

# FastAPI 스레드와 viewer 스레드가 data 를 함께 쓰므로 lock 으로 보호합니다.
lock = threading.Lock()

# ee 위치에 찍은 마커 목록 (월드 좌표, m). data 와 같은 lock 으로 보호합니다.
markers = []
MARKER_SIZE = 0.012  # 마커 구 반지름 (m)
MARKER_RGBA = [1.0, 0.85, 0.0, 1.0]  # 노랑


def set_pose(*thetas):
    """컨트롤러 관절각 6개(deg)로 자세를 갱신합니다. (lock 을 잡은 상태에서 호출)"""
    data.ctrl[:] = thetas  # 화면 슬라이더도 같은 값으로 맞춤
    q_deg = np.array(thetas) + JOINT_OFFSET_DEG  # 컨트롤러 관절각 → DH 관절 변위 q
    data.qpos[:6] = np.deg2rad(q_deg)
    mujoco.mj_forward(model, data)  # 물리 적분 없이 자세만 계산


def forward_kinematics(theta_1, theta_2, theta_3, theta_4, theta_5, theta_6):
    """컨트롤러 관절각(deg)을 넣고 MuJoCo 로 순기구학을 계산해 툴 끝 (x, y, z) 와 R 을 돌려줍니다."""
    with lock:
        set_pose(theta_1, theta_2, theta_3, theta_4, theta_5, theta_6)
        x, y, z = data.site_xpos[TOOL_ID]
        R = data.site_xmat[TOOL_ID].reshape(3, 3).copy()

    return float(x), float(y), float(z), R.tolist()


def add_marker():
    """현재 자세의 툴 끝(ee) 위치에 마커를 하나 찍고, 그 위치와 마커 개수를 돌려줍니다."""
    with lock:
        p = data.site_xpos[TOOL_ID].copy()
        markers.append(p)
        count = len(markers)

    return float(p[0]), float(p[1]), float(p[2]), count


def clear_markers():
    """찍은 마커를 모두 지웁니다."""
    with lock:
        markers.clear()


def draw_markers(viewer):
    """찍은 마커를 viewer 화면에 구로 그립니다. (lock 을 잡은 상태에서 호출)"""
    scn = viewer.user_scn
    scn.ngeom = 0
    for p in markers[: scn.maxgeom]:
        mujoco.mjv_initGeom(
            scn.geoms[scn.ngeom],
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            size=[MARKER_SIZE, 0, 0],
            pos=p,
            mat=np.eye(3).flatten(),
            rgba=MARKER_RGBA,
        )
        scn.ngeom += 1


# ---------------------------------------------------------------------------
# FastAPI
# ---------------------------------------------------------------------------
app = FastAPI(title="Hanwha HCR-3A + Tool Forward Kinematics")


class JointInput(BaseModel):
    theta_1: float  # deg
    theta_2: float  # deg
    theta_3: float  # deg
    theta_4: float  # deg
    theta_5: float  # deg
    theta_6: float  # deg


class FKOutput(BaseModel):
    x: float  # m
    y: float  # m
    z: float  # m
    R: list[list[float]]  # 3x3 회전행렬


@app.post("/fk", response_model=FKOutput)
def fk(q: JointInput):
    x, y, z, R = forward_kinematics(q.theta_1, q.theta_2, q.theta_3, q.theta_4, q.theta_5, q.theta_6)
    return FKOutput(x=x, y=y, z=z, R=R)


class MarkerOutput(BaseModel):
    x: float  # m
    y: float  # m
    z: float  # m
    count: int  # 찍힌 마커 개수


class ClearOutput(BaseModel):
    count: int  # 남은 마커 개수 (항상 0)


@app.post("/marker", response_model=MarkerOutput)
def marker_add():
    x, y, z, count = add_marker()
    return MarkerOutput(x=x, y=y, z=z, count=count)


@app.delete("/marker", response_model=ClearOutput)
def marker_clear():
    clear_markers()
    return ClearOutput(count=0)


def run_server():
    uvicorn.run(app, host="0.0.0.0", port=8000, log_level="info")


# ---------------------------------------------------------------------------
# main: 서버는 백그라운드 스레드, viewer 는 메인 스레드
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    forward_kinematics(*HOME_DEG)  # 초기 자세 (Home)

    threading.Thread(target=run_server, daemon=True).start()

    with mujoco.viewer.launch_passive(model, data) as viewer:
        # 비스듬히 위에서 내려다보기 → x, y, z 세 축이 모두 보이도록
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -25
        viewer.cam.distance = 2.0
        viewer.cam.lookat[:] = [0.0, -0.1, 0.35]

        while viewer.is_running():
            with lock:
                viewer.sync()
                # 화면 Control 슬라이더를 움직였으면 그 값으로 자세 갱신
                if not np.allclose(data.ctrl, np.rad2deg(data.qpos[:6]) - JOINT_OFFSET_DEG):
                    set_pose(*data.ctrl)
                draw_markers(viewer)
            time.sleep(1 / 60)
