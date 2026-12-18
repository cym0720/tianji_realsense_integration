"""Current robot's right AG-160-95, sharing the Tianji connection."""
from .config import DHGripperConfig
from .driver import DHGripper
from .tianji_transport import tianji_modbus_transport


def right_ag160(robot, *, read_only=True):
    """Build the installed gripper; caller connects and owns ``robot``.

    Robot B / COM1 / device 1 were verified on the current installation.
    Constructing or connecting this object does not home or move the gripper.
    The 115200 value sets the minimum RTU quiet interval locally; the SDK
    controls the physical serial port and is not configured by this function.
    """
    config = DHGripperConfig(model='AG-160-95', port='tianji:B:COM1',
                             slave_id=1, baudrate=115200, timeout_s=1.0,
                             read_only=read_only, force_range=(20, 100))
    return DHGripper(config, tianji_modbus_transport(config, robot, 'B', 2))
