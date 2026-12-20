"""Current robot's AG-160-95 grippers, sharing the Tianji connection."""
from .config import DHGripperConfig
from .driver import DHGripper
from .tianji_transport import tianji_modbus_transport


def _ag160(robot, arm, *, read_only=True):
    config = DHGripperConfig(model='AG-160-95', port=f'tianji:{arm}:COM1',
                             slave_id=1, baudrate=115200, timeout_s=1.0,
                             read_only=read_only, force_range=(20, 100))
    return DHGripper(config, tianji_modbus_transport(config, robot, arm, 2))


def right_ag160(robot, *, read_only=True):
    """Build the installed right gripper; caller connects and owns ``robot``.

    Robot B / COM1 / device 1 were verified on the current installation.
    Constructing or connecting this object does not home or move the gripper.
    The 115200 value sets the minimum RTU quiet interval locally; the SDK
    controls the physical serial port and is not configured by this function.
    """
    return _ag160(robot, 'B', read_only=read_only)


def left_ag160(robot, *, read_only=True):
    """Build the left gripper, verified on arm A / COM1 / ID 1."""
    return _ag160(robot, 'A', read_only=read_only)
