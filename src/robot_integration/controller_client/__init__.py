"""Controller telemetry and motion client interfaces.

The wire format is a four-byte unsigned big-endian payload length followed by
UTF-8 JSON. The JSON root must be an object. Motion uses a separate loopback endpoint, normally through an SSH tunnel.
"""

from .client import ControllerClient, ReceivedMessage
from .control import ControllerControlClient, ControlOutcomeUnknown

__all__ = ["ControllerClient", "ReceivedMessage", "ControllerControlClient", "ControlOutcomeUnknown"]
