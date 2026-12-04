"""The arm module takes joints, controllers, named poses and gripper states from the team's config."""

import pytest

pytest.importorskip("moveit_msgs")  # arm module needs the ROS message packages (inside the image)
ament = pytest.importorskip("ament_index_python.packages")
try:
    ament.get_package_share_directory("arm_moveit_config")
except ament.PackageNotFoundError:
    pytest.skip("the arm team's packages are not installed", allow_module_level=True)

from arm_lab_ui.events import EventBus  # noqa: E402
from arm_lab_ui.modules.arm import ArmModule  # noqa: E402


def make(**params):
    return ArmModule("arm", None, EventBus(), params)


def test_values_come_from_team_config():
    m = make()
    assert m.cfg["arm_joints"] == ["Joint_1", "Joint_2", "Joint_3", "Joint_4", "Joint_5"]
    assert m.cfg["gripper_joint"] == "Finger_Left_Joint"
    assert m.cfg["gripper_action"] == "/gripper_controller/follow_joint_trajectory"
    assert "home" in m._named_poses["arm"]
    assert m._grip() == {"open": 0.08, "closed": 0.0}   # SRDF group_states open / close


def test_gripper_percent_and_range():
    m = make()
    assert m._gripper_opening_pct(0.04) == pytest.approx(50.0)
    assert m._gripper_range() == (0.0, 0.08)
    spec = {a.name: a for a in m.actions()}["gripper"]
    assert spec.params["command"].choices == ["open", "close", "percent", "position"]


def test_explicit_override_wins():
    assert make(gripper_open=0.05)._grip()["open"] == 0.05


def test_no_heads_until_the_urdf_has_them():
    assert make().describe()["gripper"]["heads"] == []
