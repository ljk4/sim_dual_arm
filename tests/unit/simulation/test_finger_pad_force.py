import sys
from pathlib import Path

import pytest

mujoco = pytest.importorskip("mujoco")

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "simulation/mujoco/src"))

from robot_backend_sim.common.physics.finger_pad_force import (  # noqa: E402
    FingerPadForce,
    capture_finger_pad_forces,
    ordered_pad_forces,
)


def test_ordered_pad_forces_preserves_canonical_finger_order_and_signed_xyz():
    forces = (
        FingerPadForce("right", 2, -10.0, (11.0, -12.0)),
        FingerPadForce("right", 1, 7.0, (-8.0, 9.0)),
        FingerPadForce("left", 2, -4.0, (5.0, -6.0)),
        FingerPadForce("left", 1, 1.0, (-2.0, 3.0)),
    )

    assert ordered_pad_forces(forces) == (
        (1.0, -2.0, 3.0),
        (-4.0, 5.0, -6.0),
        (7.0, -8.0, 9.0),
        (-10.0, 11.0, -12.0),
    )
    assert ordered_pad_forces(tuple(reversed(forces))) == ordered_pad_forces(forces)


@pytest.mark.parametrize("duplicate", [False, True], ids=["missing", "duplicate"])
def test_ordered_pad_forces_rejects_missing_or_duplicate_fingers(duplicate):
    forces = [
        FingerPadForce("left", 1, 0.0, (0.0, 0.0)),
        FingerPadForce("left", 2, 0.0, (0.0, 0.0)),
        FingerPadForce("right", 1, 0.0, (0.0, 0.0)),
    ]
    if duplicate:
        forces.append(forces[-1])
    with pytest.raises(ValueError, match="each canonical finger exactly once"):
        ordered_pad_forces(forces)


def test_pad_force_uses_gripper_axes_and_excludes_inactive_contacts():
    model = mujoco.MjModel.from_xml_string("""
        <mujoco>
          <option gravity="0 0 0" cone="elliptic"/>
          <worldbody>
            <body name="gripper" euler="0 0 90">
              <geom name="positive" type="sphere" size=".015" pos=".038 0 0"/>
              <geom name="negative" type="sphere" size=".015" pos="-.038 0 0"/>
            </body>
            <body name="right_gripper" pos="2 0 0" euler="0 0 90">
              <geom name="right_positive" type="sphere" size=".015" pos=".038 0 0"/>
              <geom name="right_negative" type="sphere" size=".015" pos="-.038 0 0"/>
            </body>
            <body name="block">
              <freejoint name="pose"/>
              <geom type="box" size=".026 .026 .026" mass="1"/>
            </body>
          </worldbody>
        </mujoco>
    """)
    data = mujoco.MjData(model)
    data.body("block").xfrc_applied[0] = 4.0
    mujoco.mj_forward(model, data)
    pads = {
        "right": (model.geom("right_positive").id, model.geom("right_negative").id),
        "left": (model.geom("positive").id, model.geom("negative").id),
    }
    hands = {"right": model.body("right_gripper").id, "left": model.body("gripper").id}
    forces = capture_finger_pad_forces(model, data, pad_geom_ids=pads, gripper_body_ids=hands)
    positive, negative = [force for force in forces if force.side == "left"]
    canonical = ordered_pad_forces(forces)
    assert canonical[0] == (positive.normal_n, *positive.tangential_n)
    assert canonical[1] == (negative.normal_n, *negative.tangential_n)
    assert canonical[2:] == ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    forward_mapping = capture_finger_pad_forces(
        model,
        data,
        pad_geom_ids=dict(reversed(tuple(pads.items()))),
        gripper_body_ids=dict(reversed(tuple(hands.items()))),
    )
    assert ordered_pad_forces(forward_mapping) == canonical
    assert positive.normal_n > 0.0 > negative.normal_n
    assert positive.normal_n == pytest.approx(-negative.normal_n)
    # World +X is gripper -Y for both pads.
    assert positive.tangential_n[0] < 0.0
    assert negative.tangential_n[0] < 0.0
    assert positive.tangential_n[1] == pytest.approx(0.0, abs=1e-9)
    data.joint("pose").qpos[2] = 0.1
    mujoco.mj_forward(model, data)
    unloaded = capture_finger_pad_forces(model, data, pad_geom_ids=pads, gripper_body_ids=hands)
    assert [pad.normal_n for pad in unloaded] == [0.0] * 4
    assert [pad.tangential_n for pad in unloaded] == [(0.0, 0.0)] * 4
    assert ordered_pad_forces(unloaded) == ((0.0, 0.0, 0.0),) * 4
