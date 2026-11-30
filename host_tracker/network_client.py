import socket
import config
from protocol import HostProtocol

class NetworkClient:
    def __init__(self, enabled: bool = config.ENABLE_NETWORK_SEND):
        self.enabled = enabled
        self.sock = None

    def start(self) -> bool:
        """Initialize non-blocking UDP socket for command transmission and telemetry reception."""
        if not self.enabled:
            return True
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind(("0.0.0.0", config.TELEM_PORT))
            self.sock.setblocking(False)
            return True
        except OSError as e:
            print(f"[NetworkClient] Socket error: {e}")
            return False

    def send_command(self, offset_x: float, offset_y: float, target_angle: float, detected: bool, lock: bool):
        """Pack vision tracking command and transmit over UDP if network sending is enabled."""
        packet = HostProtocol.pack_command(offset_x, offset_y, target_angle, detected, lock)
        if self.enabled and self.sock:
            try:
                self.sock.sendto(packet, (config.TARGET_IP, config.CMD_PORT))
            except OSError:
                pass

    def poll_telemetry(self):
        """Perform non-blocking read from UDP socket and unpack incoming telemetry packet."""
        if not self.enabled or not self.sock:
            return None
        try:
            data, _ = self.sock.recvfrom(256)
            return HostProtocol.unpack_telemetry(data)
        except (BlockingIOError, OSError):
            return None

    def close(self):
        """Close UDP socket descriptor."""
        if self.sock:
            self.sock.close()
            self.sock = None