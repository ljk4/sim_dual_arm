"""Construct TianJi device owners; construction never connects to hardware."""
from dataclasses import dataclass

from robot_backend_hardware.common.camera.capture import MultiCameraCapture
from robot_backend_hardware.tianji.arms import ApexRobotActuator
from robot_backend_hardware.tianji.config import TianJiSettings
from robot_backend_hardware.tianji.grippers.changingtek_90c import Changingtek90C
from robot_backend_hardware.tianji.grippers.serial_ports import resolve_serial_port


@dataclass(frozen=True)
class TianJiDevices:
    arms: ApexRobotActuator
    grippers: dict[str, Changingtek90C]
    cameras: MultiCameraCapture

    def start_all(self) -> None:
        self.arms.start()
        for gripper in self.grippers.values():
            gripper.start()
        self.cameras.start_all()

    def stop_all(self) -> None:
        self.cameras.stop_all()
        for gripper in self.grippers.values():
            gripper.stop()
        self.arms.stop()


def build_devices(config: TianJiSettings, *, read_only: bool = False) -> TianJiDevices:
    grippers = {}
    for side in ("left", "right"):
        settings = getattr(config.grippers, side)
        options = settings.model_dump(exclude={"usb_port", "serial_number"})
        options["port"] = resolve_serial_port(
            settings.port, settings.serial_number, settings.usb_port
        )
        grippers[side] = Changingtek90C(
            name=f"gripper_{side}",
            state_key_prefix=f"{side}arm",
            read_only=read_only,
            **options,
        )
    return TianJiDevices(
        arms=ApexRobotActuator(**config.arms.model_dump(), read_only=read_only),
        grippers=grippers,
        cameras=MultiCameraCapture(config.cameras),
    )
