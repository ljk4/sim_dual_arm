"""Canonical diagnostic pad-force axes shared by capture and dataset export."""

CONTACT_FORCE_ORDER = (("left", 1), ("left", 2), ("right", 1), ("right", 2))
CONTACT_FORCE_AXES = ("x", "y", "z")
CONTACT_FORCE_FRAME = "each_gripper_local"
CONTACT_FORCE_UNIT = "N"
CONTACT_FORCE_SHAPE = (len(CONTACT_FORCE_ORDER), len(CONTACT_FORCE_AXES))
