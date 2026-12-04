from pathlib import Path
import sys

import pytest

mujoco = pytest.importorskip("mujoco")

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "simulation/mujoco/src"))

from robot_backend_sim.common.physics.finger_pad_force import capture_finger_pad_forces  # noqa: E402


def test_pad_force_uses_gripper_axes_and_excludes_inactive_contacts():
    model = mujoco.MjModel.from_xml_string("""
        <mujoco>
          <option gravity="0 0 0" cone="elliptic"/>
          <worldbody>
            <body name="gripper" euler="0 0 90">
              <geom name="positive" type="sphere" size=".015" pos=".038 0 0"/>
              <geom name="negative" type="sphere" size=".015" pos="-.038 0 0"/>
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
    pads = {"left": (model.geom("positive").id, model.geom("negative").id)}
    hands = {"left": model.body("gripper").id}
    positive, negative = capture_finger_pad_forces(model, data, pad_geom_ids=pads, gripper_body_ids=hands)
    assert positive.normal_n > 0.0 > negative.normal_n
    assert positive.normal_n == pytest.approx(-negative.normal_n)
    # World +X is gripper -Y for both pads.
    assert positive.tangential_n[0] < 0.0
    assert negative.tangential_n[0] < 0.0
    assert positive.tangential_n[1] == pytest.approx(0.0, abs=1e-9)
    data.joint("pose").qpos[2] = 0.1
    mujoco.mj_forward(model, data)
    unloaded = capture_finger_pad_forces(model, data, pad_geom_ids=pads, gripper_body_ids=hands)
    assert [pad.normal_n for pad in unloaded] == [0.0, 0.0]
    assert [pad.tangential_n for pad in unloaded] == [(0.0, 0.0), (0.0, 0.0)]
