import build123d as bd
from cad import model, xbf
from cad.build123d import leaves

NAMES = {"NAUO1": "motor", "NAUO3": "flange_plate", "NAUO4": "link_a", "NAUO5": "link_b", "NAUO9": "pinion",
         "NAUO10": "rack_a", "NAUO11": "rack_b", "NAUO7": "rail", "NAUO8": "cover"}
COLORS = {"motor": "#222222", "flange_plate": "#9aa0a6", "link_a": "#d08030", "link_b": "#d08030", "pinion": "#e0c040",
          "rack_a": "#4070c0", "rack_b": "#40a070", "rail": "#888888", "cover": "#c04040"}


def gripper_parts():
    out = []
    for p in leaves(xbf.read("servomotor_gripper.xbf")):
        if p.label in NAMES:
            p.label = NAMES[p.label]; p.color = bd.Color(COLORS[p.label]); out.append(p)
    return out


@model
def gripper_only():
    """사용자 STEP 에서 그리퍼 부품만 (로봇 제외)."""
    return bd.Compound(children=gripper_parts())


if __name__ == "__main__":
    gripper_only()
