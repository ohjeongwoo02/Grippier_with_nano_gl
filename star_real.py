"""mj_HCR3A_star_client.ipynb 문제 3-3 의 별을 실제 HCR-3A 로 그린다 (툴 = 가상 10 cm 펜).
   python star_real.py          계산·도달성 검사만 (로봇 안 움직임)
   python star_real.py --run    실제로 움직임: 시작 자세 → 별 5변 → 시작 자세로 복귀. Ctrl+C = 정지
노트북 DH(d6=0.152) 의 월드/{6} 프레임은 실제 로봇 베이스/플랜지와 같다 (robot_sim FK 와 0.1 mm 이내 일치 확인).
별의 변은 직선이라 꼭짓점 6개만 moveLinear 로 잇는다 (노트북의 51점 = 시뮬레이션용 10 등분)."""
import socket
import sys
import time

import numpy as np

from handeye_calib import RobotPose, Z_MAX, Z_MIN, euler_zyx, far_enough, move_cmd, send_script

TOOL_MM = 100.0  # 가상 펜 길이 (플랜지 z 방향)
SPEED, ACC = 15, 60  # mm/s, mm/s^2 (캘리브레이션 때 20, 80 보다 조금 느리게)
# 노트북 원래 중심 (400, -150, 450): 플랜지 z 539 까지 올라가 Z_MAX(398) 초과 → 160 mm 내림.
# 내리면 x 400 에선 팔꿈치가 거의 다 접혀(J3 -170°) IK 가 끊김 → 100 mm 앞으로 (J3 -133° 이내)
CENTER_MM = np.array([500.0, -150.0, 290.0])
DH = ((0, np.pi / 2, .1396, 0), (.2010, 0, .0021, np.pi), (.2815, 0, 0, 0),
      (0, np.pi / 2, .1465, np.pi), (0, -np.pi / 2, .1475, 0), (0, 0, .152, 0))


def rz(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rx(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def fk(q_deg):
    """관절각(도) → 플랜지 4x4 (mm)."""
    T = np.eye(4)
    for (a, al, d, t0), q in zip(DH, np.radians(q_deg)):
        t = t0 + q
        ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(al), np.sin(al)
        T = T @ np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st], [0, sa, ca, d], [0, 0, 0, 1]])
    T[:3, 3] *= 1000
    return T


def ik(T_goal, q_deg, iters=200):
    """수치 IK (DLS, 수치 자코비안). 수렴 못 하면 None."""
    q = np.array(q_deg, float)
    for _ in range(iters):
        T = fk(q)
        dR = T_goal[:3, :3] @ T[:3, :3].T
        w = 0.5 * np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]])
        e = np.r_[(T_goal[:3, 3] - T[:3, 3]) / 1000, w]
        if np.linalg.norm(e) < 1e-7:
            return q
        J = np.zeros((6, 6))
        for i in range(6):
            dq = np.zeros(6); dq[i] = 1e-4
            T2 = fk(q + dq); dR2 = T2[:3, :3] @ T[:3, :3].T
            J[:, i] = np.r_[(T2[:3, 3] - T[:3, 3]) / 1000, 0.5 * np.array([dR2[2, 1] - dR2[1, 2], dR2[0, 2] - dR2[2, 0], dR2[1, 0] - dR2[0, 1]])] / 1e-4
        q += np.clip(J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(6), e), -5, 5)
    return None


def star_flange_poses():
    """노트북 3-3: R_S = Rx(45)·Rz(-45)·Rz(45), 툴 z6 = x_S. 꼭짓점 6개(한 붓 순서)의 플랜지 4x4."""
    R_S = rx(np.radians(45)) @ rz(np.radians(-45)) @ rz(np.radians(45))
    R6 = R_S @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    ang = np.radians(90 + 72 * np.array([0, 2, 4, 1, 3, 0]))
    out = []
    for a in ang:
        T = np.eye(4); T[:3, :3] = R6
        T[:3, 3] = CENTER_MM + R_S @ [0, 100 * np.cos(a), 100 * np.sin(a)] - TOOL_MM * R6[:, 2]
        out.append(T)
    return out


def check_path(poses, q_start, steps=40):
    """직선 보간(위치 선형 + 자세 slerp) 경로를 IK 로 따라가며 관절 점프·특이점·높이를 검사. 관절 경로를 돌려줌."""
    from scipy.spatial.transform import Rotation, Slerp
    q, path = np.array(q_start, float), []
    for A, B in zip(poses[:-1], poses[1:]):
        sl = Slerp([0, 1], Rotation.from_matrix([A[:3, :3], B[:3, :3]]))
        for s in np.linspace(0, 1, steps):
            T = np.eye(4); T[:3, :3] = sl(s).as_matrix(); T[:3, 3] = A[:3, 3] + s * (B[:3, 3] - A[:3, 3])
            assert Z_MIN <= T[2, 3] <= Z_MAX, f"플랜지 z {T[2, 3]:.1f} 범위 밖"
            q2 = ik(T, q)
            assert q2 is not None and np.abs(q2 - q).max() < 10, f"IK 실패/관절 점프 at {np.round(T[:3, 3], 1)}"
            assert abs(np.sin(np.radians(q2[4]))) > 0.1, "J5 특이점 근처"
            q = q2; path.append(q)
    return np.array(path)


def pose6(T):
    return [*T[:3, 3], *euler_zyx(T[:3, :3])]


def wait_arrive(robot, goal, timeout=90):
    end = time.time() + timeout
    while time.time() < end:
        if robot.history and not far_enough(robot.history[-1][1], goal, mm=1.0, deg=0.5) and robot.still_pose(0.5):
            return
        time.sleep(0.1)
    raise TimeoutError(f"도착 못 함: {np.round(goal, 1)}")


def main(run):
    robot = RobotPose()
    time.sleep(1.5)
    q_now, start = robot.joints, robot.still_pose()
    if q_now is None or start is None:
        raise RuntimeError("로봇 관절값을 못 읽었거나 움직이는 중입니다.")
    T0 = fk(q_now)
    assert not far_enough(pose6(T0), start, mm=1.0, deg=0.5), "DH FK 와 로봇 플랜지 좌표가 다릅니다"
    star = star_flange_poses()
    path = check_path([T0, *star, T0], q_now)
    print("시작 플랜지", np.round(start, 1))
    for i, T in enumerate(star):
        print(f"꼭짓점 {i}", np.round(pose6(T), 1))
    print(f"검사 통과: 관절 범위 {np.round(path.min(0), 0)} ~ {np.round(path.max(0), 0)}, 속도 {SPEED} mm/s")
    if not run:
        return
    try:
        for T in [*star, T0]:
            goal = pose6(T)
            try:
                send_script(move_cmd(goal, v=SPEED, a=ACC), timeout=15)
            except socket.timeout:
                pass  # 도착 여부로 판단
            wait_arrive(robot, goal)
            print("도착", np.round(goal[:3], 1))
    except BaseException:
        send_script("moveStop()")
        print("정지함")
        raise


def test_star_geometry():
    star = star_flange_poses()
    tips = [T[:3, 3] + TOOL_MM * T[:3, 2] for T in star]
    assert np.allclose(tips[0], tips[-1])
    assert all(abs(np.linalg.norm(t - CENTER_MM) - 100) < 1e-9 for t in tips)
    assert np.allclose(star[0][:3, 2], [1, 0, 0])  # 툴이 정면(+x)
    q = [0, -90, -90, -90, 90, 0]
    assert np.allclose(fk(ik(fk([10, -70, -80, -100, 80, 5]), q)), fk([10, -70, -80, -100, 80, 5]), atol=1e-3)


if __name__ == "__main__":
    test_star_geometry()
    main("--run" in sys.argv)
