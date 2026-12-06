"""HCR-3A 3D 화면 (읽기 전용: 로봇에 명령을 보내지 않음).
   python robot_sim.py                 실제 로봇 관절값을 받아 실시간으로 따라 움직임
   python robot_sim.py j1 j2 j3 j4 j5 j6   주어진 관절각(도) 자세로 시작 (로봇 연결 없이 테스트)
       오프라인일 때: 슬라이더로 목표 관절값 → Enter = 모든 관절이 같이 이동, 스페이스 = 데모
모델: robot_model/ (build_robot_model.py 로 생성). 좌표는 로봇 베이스 좌표(mm), 펜던트와 같음."""
import json
import sys
from pathlib import Path

import numpy as np

MODEL = Path("robot_model")
JOINT_SPEED_DEG_S = 45  # 화면 속 moveJoint 속도 (가장 많이 도는 관절 기준)
LIVE_FOLLOW = 0.5  # 실시간 모드: 프레임(20 ms)마다 실제 관절값 쪽으로 좁히는 비율


def _rot(u, th):
    K = np.array([[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def load_model(path=MODEL / "hcr3a.json"):
    return json.loads(Path(path).read_text())


def link_transforms(joints_deg, m):
    """관절각(도) → [베이스, 링크1..6] 각각의 4x4 (로봇 베이스 ← CAD 좌표). 메쉬는 CAD 좌표 그대로라 이걸 곱하면 됨."""
    phi = np.radians(m["phi_deg"])
    x = np.array([np.cos(phi), 0, np.sin(phi)]); z = np.array([0, 1.0, 0])
    B = np.array([x, np.cross(z, x), z])  # CAD에서 로봇이 누워 있음: CAD +y = 로봇 위쪽
    T = np.eye(4); T[:3, :3] = B; T[:3, 3] = -B @ np.array(m["base_origin"])
    out = [T.copy()]
    for (p, u), s, q, q0 in zip(m["axes"], m["signs"], joints_deg, m["q0_deg"]):
        p = np.array(p); R = _rot(np.array(u), s * np.radians(q - q0))
        J = np.eye(4); J[:3, :3] = R; J[:3, 3] = p - R @ p
        T = T @ J
        out.append(T.copy())
    return out


def flange_T(joints_deg, m):
    """관절각(도) → 플랜지 4x4 (로봇 베이스 기준, 펜던트 motion/flange/position 과 같은 값)."""
    F = np.eye(4); F[:3, :3] = m["R_flange0"]; F[:3, 3] = m["flange_point"]
    return link_transforms(joints_deg, m)[-1] @ F


def view(joints=None):
    import pyvista as pv

    m = load_model()
    robot = None
    if joints is None:
        from handeye_calib import RobotPose
        robot = RobotPose()
        joints = m["q0_deg"]  # 첫 관절값이 올 때까지 CAD 자세
    pl = pv.Plotter(title="HCR-3A")
    actors = [pl.add_mesh(pv.read(MODEL / f"link{i}.ply"), scalars="RGBA", rgba=True, smooth_shading=True, split_sharp_edges=True)
              for i in range(7)]
    pl.add_mesh(pv.Plane(i_size=1200, j_size=1200), color="#a0b0c0", opacity=0.3)  # z=0 바닥
    area = Path("work_area.json")
    if area.exists():  # 나사 작업 영역 (보드가 있던 사각형)
        a = json.loads(area.read_text()); (w, h), T = a["size_mm"], np.array(a["T_base_board"])
        c = (T @ np.array([[0, 0, 0, 1], [w, 0, 0, 1], [w, h, 0, 1], [0, h, 0, 1], [0, 0, 0, 1.0]]).T).T[:, :3]
        pl.add_lines(c, color="lime", width=4, connected=True)
    pl.add_axes_at_origin(labels_off=True)
    tcp = pl.add_mesh(pv.Sphere(radius=8), color="red")
    text = pl.add_text("", font_size=10)
    state = {"q": None}

    def update(*_):
        q = joints
        if robot:  # 실시간: 받은 관절값으로 바로 점프하지 않고 매 프레임 남은 거리의 절반씩 따라감 → 자연스럽게 (지연 ~0.1초)
            if robot.joints is None:
                return
            prev = state["q"] or robot.joints
            q = [a + (b - a) * LIVE_FOLLOW for a, b in zip(prev, robot.joints)]
            if max(abs(b - a) for a, b in zip(q, robot.joints)) < 0.01:
                q = list(robot.joints)
        if q is None or q == state["q"]:
            return
        state["q"] = list(q)
        for a, T in zip(actors, link_transforms(q, m)):
            a.user_matrix = T
        F = flange_T(q, m); tcp.user_matrix = F
        text.SetText(2, "J " + "  ".join(f"{v:7.2f}" for v in q) + "\nflange " + "  ".join(f"{v:7.1f}" for v in F[:3, 3]))
        pl.render()

    update()
    pl.iren.initialize()  # 이게 없으면 Windows에서 타이머가 한 번도 안 돎 (애니메이션·실시간 갱신 멈춤)
    if robot:
        pl.add_timer_event(max_steps=10**9, duration=20, callback=update)
    else:
        joints, target = list(joints), list(joints)
        tgt_text = pl.add_text("", position="lower_right", font_size=9)
        sliders = []
        for i in range(6):
            def on_slide(v, i=i):  # 놓았을 때만: 목표값만 바꾸고, 움직임은 Enter
                target[i] = v
                tgt_text.SetText(3, "target " + "  ".join(f"{t:6.1f}" for t in target))
            y = 0.92 - 0.11 * i
            sliders.append(pl.add_slider_widget(on_slide, [-180, 180], value=joints[i], title=f"J{i + 1}", style="modern",
                                                pointa=(0.74, y), pointb=(0.98, y), title_height=0.02, fmt="%.0f",
                                                interaction_event="end"))
        anim = {"demo": False, "t": 0.0, "start": None, "move": None}

        def tick(*_):
            if anim["move"]:  # moveJoint처럼: 모든 관절이 같이 출발해 같이 도착 (가장 많이 도는 관절 기준 시간, 부드러운 가감속)
                mv = anim["move"]; mv["t"] += 0.05
                s_ = min(mv["t"] / mv["T"], 1.0); k = 3 * s_**2 - 2 * s_**3
                joints[:] = [a + (b - a) * k for a, b in zip(mv["from"], mv["to"])]
                if s_ >= 1:
                    anim["move"] = None
                update()
            elif anim["demo"]:  # 데모: 시작 자세 주변으로 관절마다 다른 주기로 흔들기
                anim["t"] += 0.05
                for i, (amp, w) in enumerate([(40, 0.7), (20, 0.9), (25, 1.1), (30, 1.3), (35, 0.8), (90, 0.6)]):
                    joints[i] = anim["start"][i] + amp * np.sin(w * anim["t"])
                    sliders[i].GetRepresentation().SetValue(joints[i])
                target[:] = joints
                update()

        def go():
            anim["demo"] = False
            T = max(abs(b - a) for a, b in zip(joints, target)) / JOINT_SPEED_DEG_S
            anim["move"] = {"from": list(joints), "to": list(target), "t": 0.0, "T": max(T, 0.3)}

        def toggle_demo():
            anim["demo"], anim["move"] = not anim["demo"], None
            anim["start"], anim["t"] = list(joints), 0.0

        pl.add_key_event("Return", go)
        pl.add_key_event("space", toggle_demo)
        pl.add_timer_event(max_steps=10**9, duration=50, callback=tick)
        pl.add_text("slider: set target   Enter: move   space: demo", position="lower_left", font_size=9)
    pl.camera_position = [(1600, -1400, 1100), (150, 0, 250), (0, 0, 1)]

    def stop_timer(p):  # 창을 닫을 때 타이머가 남아 있으면 없어진 창에 그리려다 segfault
        p.iren.interactor.DestroyTimer(p.iren._timer.id)
        p.iren._timer.max_steps = 0

    pl.show(before_close_callback=stop_timer)


if __name__ == "__main__":
    view([float(v) for v in sys.argv[1:7]] if len(sys.argv) >= 7 else None)
