"""fmarm - host-side control for the FM 6-axis desktop arm.

    from fmarm import Arm, open_transport
    arm = Arm(open_transport("/dev/ttyUSB0"))      # or open_transport("sim")
    arm.power_on(); arm.enable(); arm.move("J2", 30)
"""
from .protocol import ProtocolError, build_frame, parse_frame, crc16
from .config import load_config, JointConfig, ArmConfig
from .transport import open_transport, SerialTransport, SimTransport, DeviceError, LinkTimeout
from .arm import Arm, Status, BoxStatus, KeepoutError

__all__ = [
    "Arm", "Status", "BoxStatus", "open_transport", "SerialTransport", "SimTransport",
    "DeviceError", "LinkTimeout", "ProtocolError", "build_frame", "parse_frame", "crc16",
    "load_config", "JointConfig", "ArmConfig",
]
__version__ = "1.0.0"
