import socket
import config
from protocol import HostProtocol

class NetworkClient:
    def __init__(self, enabled: bool = config.ENABLE_NETWORK_SEND):
        self.enabled = enabled
        self.sock = None

    def start(self) -> bool:
        # TODO: Setup UDP socket if enabled is True
        return True

    def send_command(self, offset_x: float, offset_y: float, target_angle: float, detected: bool, lock: bool):
        # TODO: Call HostProtocol.pack_command and transmit over UDP socket
        pass

    def poll_telemetry(self):
        # TODO: Non-blocking read from UDP socket, call HostProtocol.unpack_telemetry
        return None

    def close(self):
        # TODO: Close socket descriptor
        pass