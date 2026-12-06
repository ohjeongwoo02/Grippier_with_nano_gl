import json

import numpy as np

from handeye_calib import pose_to_T
from robot_sim import flange_T, load_model


def test_fk_matches_recorded_robot_poses():
    m = load_model()
    data = [(s["joints"], s["pose"]) for s in json.load(open("calib_samples.json"))]
    h = json.load(open("home_pose.json")); data.append((h["joints"], h["flange"]))
    for q, pose in data:
        F, T = flange_T(q, m), pose_to_T(pose, "Rz*Ry*Rx (deg)")
        assert np.linalg.norm(F[:3, 3] - T[:3, 3]) < 0.5
        assert np.degrees(np.arccos(np.clip((np.trace(F[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1))) < 0.2


if __name__ == "__main__":
    test_fk_matches_recorded_robot_poses()
    print("ok")
