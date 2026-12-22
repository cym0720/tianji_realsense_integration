"""Read-only TCP client for controller telemetry.

The wire format is a four-byte unsigned big-endian payload length followed by
UTF-8 JSON. The JSON root must be an object. This package exposes telemetry
only; it has no motion or command API.
"""

from .client import ControllerClient, ReceivedMessage

__all__ = ["ControllerClient", "ReceivedMessage"]
