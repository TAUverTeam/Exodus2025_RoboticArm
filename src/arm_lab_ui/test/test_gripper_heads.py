"""The arm module reads the team's config; gripper heads swap limits; mm needs calibration."""

import pytest

pytest.importorskip("moveit_msgs")  # arm module needs the ROS message packages (inside the image)
ament = pytest.importorskip("ament_index_python.packages")
try:
    ament.get_package_share_directory("arm_moveit_config")
    ament.get_package_share_directory("arm_description")
except ament.PackageNotFoundError:
    pytest.skip("the arm team's packages are not installed", allow_module_level=True)

from arm_lab_ui.events import EventBus  # noqa: E402
from arm_lab_ui.modules.arm import ArmModule  # noqa: E402

HEADS = [{"name": "wide", "open": 0.07, "closed": 0.0, "open_mm": 120.0, "closed_mm": 10.0},
         {"name": "partial", "closed_mm": 0.0}]


def make(**params):
    return ArmModule("arm", None, EventBus(), {"gripper_heads": HEADS, **params})


def test_values_come_from_team_config():
    m = make()
    assert m.cfg["arm_joints"] == ["Joint_1", "Joint_2", "Joint_3", "Joint_4", "Joint_5"]
    assert m.cfg["gripper_joint"] == "Finger_Left_Joint"
    assert m.cfg["gripper_action"] == "/gripper_controller/follow_joint_trajectory"
    assert "home" in m._named_poses["arm"]
    g = m._grip()   # SRDF group_state open / close
    assert (g["open"], g["closed"]) == (0.08, 0.0)


def test_default_head_is_uncalibrated():
    m = make()
    assert not m._grip()["calibrated"]
    assert m._gripper_opening(0.04) == {"pct": pytest.approx(50.0), "mm": None}


def test_head_overrides_and_fallbacks():
    m = make()
    m._head = HEADS[0]
    g = m._grip()
    assert g["calibrated"] and m._gripper_range() == (0.0, 0.07)
    assert m._gripper_opening(0.035)["mm"] == pytest.approx(65.0)
    m._head = HEADS[1]   # only closed_mm given: joint range from the SRDF, still uncalibrated
    g = m._grip()
    assert g["head"] == "partial" and g["closed_mm"] == 0.0 and g["open"] == 0.08 and not g["calibrated"]


def test_explicit_override_wins():
    assert make(gripper_open=0.05)._grip()["open"] == 0.05


def test_head_choices_exposed():
    spec = {a.name: a for a in make().actions()}["set_gripper_head"]
    assert spec.params["name"].choices == ["", "wide", "partial"]
