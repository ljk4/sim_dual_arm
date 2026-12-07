"""URDF serial-chain FK and geometric Jacobians, using NumPy only."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from robot_teleop.config import TeleopSettings


def rotation_vector(vector: np.ndarray) -> np.ndarray:
    """Map an axis-angle vector to a rotation matrix."""
    angle = float(np.linalg.norm(vector))
    skew = np.array(
        [[0.0, -vector[2], vector[1]], [vector[2], 0.0, -vector[0]], [-vector[1], vector[0], 0.0]]
    )
    if angle < 1e-8:
        return np.eye(3) + skew + 0.5 * skew @ skew
    return np.eye(3) + np.sin(angle) / angle * skew + (1 - np.cos(angle)) / angle**2 * skew @ skew


def rotation_error(target: np.ndarray, measured: np.ndarray) -> np.ndarray:
    """World-frame shortest rotation vector taking measured to target."""
    rotation = target @ measured.T
    angle = float(np.arccos(np.clip((np.trace(rotation) - 1) / 2, -1, 1)))
    vector = np.array(
        [
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ]
    )
    if angle < 1e-7:
        return vector * 0.5
    if np.pi - angle < 1e-5:
        values, vectors = np.linalg.eigh((rotation + rotation.T) / 2)
        axis = vectors[:, int(np.argmax(values))]
        if np.dot(axis, vector) < 0:
            axis = -axis
        return axis * angle
    return vector * angle / (2 * np.sin(angle))


def rpy_rotation(rpy: tuple[float, float, float]) -> np.ndarray:
    """URDF fixed-axis XYZ roll, pitch, yaw rotation."""
    roll, pitch, yaw = rpy
    return (
        rotation_vector(np.array([0.0, 0.0, yaw]))
        @ rotation_vector(np.array([0.0, pitch, 0.0]))
        @ rotation_vector(np.array([roll, 0.0, 0.0]))
    )


def _xyz(element: ET.Element | None, key: str, default: str) -> np.ndarray:
    result = np.fromstring(default if element is None else element.get(key, default), sep=" ")
    if result.shape != (3,) or not np.all(np.isfinite(result)):
        raise ValueError(f"invalid URDF {key}")
    return result


@dataclass(frozen=True)
class _Joint:
    name: str
    kind: str
    origin: np.ndarray
    axis: np.ndarray


class UrdfChain:
    """One checked root-to-tip chain, including fixed transforms and TCP offset."""

    def __init__(
        self, path: Path, root: str, tip: str, joints: tuple[str, ...], tcp_xyz: tuple
    ) -> None:
        tree = ET.parse(path).getroot()
        parents = {joint.find("child").attrib["link"]: joint for joint in tree.findall("joint")}
        chain: list[_Joint] = []
        link = tip
        seen: set[str] = set()
        while link != root:
            if link in seen or link not in parents:
                raise ValueError(f"no acyclic URDF path from {root} to {tip}")
            seen.add(link)
            element = parents[link]
            kind, name = element.attrib["type"], element.attrib["name"]
            if kind not in {"fixed", "revolute", "continuous", "prismatic"}:
                raise ValueError(f"unsupported URDF joint type {kind}")
            origin = np.eye(4)
            origin[:3, 3] = _xyz(element.find("origin"), "xyz", "0 0 0")
            origin[:3, :3] = rpy_rotation(tuple(_xyz(element.find("origin"), "rpy", "0 0 0")))
            axis = _xyz(element.find("axis"), "xyz", "1 0 0")
            norm = np.linalg.norm(axis)
            if norm == 0:
                raise ValueError(f"zero joint axis: {name}")
            chain.append(_Joint(name, kind, origin, axis / norm))
            link = element.find("parent").attrib["link"]
        self.chain = tuple(reversed(chain))
        actual = tuple(joint.name for joint in self.chain if joint.kind != "fixed")
        if actual != joints:
            raise ValueError(f"URDF chain order {actual} differs from configured joints {joints}")
        self.tcp = np.eye(4)
        self.tcp[:3, 3] = tcp_xyz
        self.joint_count = len(joints)

    def evaluate(self, positions: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return TCP transform and a world-frame [linear; angular] Jacobian."""
        positions = np.asarray(positions, dtype=float)
        if positions.shape != (self.joint_count,) or not np.all(np.isfinite(positions)):
            raise ValueError("invalid FK joint positions")
        transform = np.eye(4)
        axes: list[tuple[str, np.ndarray, np.ndarray]] = []
        index = 0
        for joint in self.chain:
            transform = transform @ joint.origin
            if joint.kind == "fixed":
                continue
            axes.append((joint.kind, transform[:3, :3] @ joint.axis, transform[:3, 3].copy()))
            delta = np.eye(4)
            if joint.kind == "prismatic":
                delta[:3, 3] = joint.axis * positions[index]
            else:
                delta[:3, :3] = rotation_vector(joint.axis * positions[index])
            transform = transform @ delta
            index += 1
        transform = transform @ self.tcp
        jacobian = np.zeros((6, self.joint_count))
        for index, (kind, axis, point) in enumerate(axes):
            if kind == "prismatic":
                jacobian[:3, index] = axis
            else:
                jacobian[:3, index] = np.cross(axis, transform[:3, 3] - point)
                jacobian[3:, index] = axis
        return transform, jacobian


class EndEffectorKinematics:
    """Evaluate robot-owned TCP chains in a shared root frame and joint order."""

    def __init__(self, settings: TeleopSettings, joint_names: tuple[str, ...]) -> None:
        self.arm_names = tuple(settings.arms)
        self.root_link = settings.root_link
        self._chains = {
            name: UrdfChain(
                Path(settings.urdf), settings.root_link, arm.tip_link, arm.urdf_joints, arm.tcp_xyz
            )
            for name, arm in settings.arms.items()
        }
        self._indices = {
            name: [joint_names.index(joint) for joint in arm.joints]
            for name, arm in settings.arms.items()
        }

    def poses(self, joint_positions: np.ndarray) -> dict[str, list[float]]:
        """Return each arm's xyz and rotation vector in the configured root frame."""
        positions = np.asarray(joint_positions, dtype=np.float64)
        result = {}
        for name, chain in self._chains.items():
            transform, _jacobian = chain.evaluate(positions[self._indices[name]])
            result[name] = [
                float(value)
                for value in (*transform[:3, 3], *rotation_error(transform[:3, :3], np.eye(3)))
            ]
        return result
