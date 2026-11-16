import struct

class HostProtocol:
    @staticmethod
    def pack_command(offset_x: float, offset_y: float, target_angle: float, detected: bool, lock: bool) -> bytes:
        # TODO: Serialize command struct with header (0xAA, 0x55) and checksum
        return b""

    @staticmethod
    def unpack_telemetry(raw_bytes: bytes):
        # TODO: Verify header (0x55, 0xAA) and checksum, unpack telemetry dict
        return None