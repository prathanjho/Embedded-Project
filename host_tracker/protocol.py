import struct

class HostProtocol:
    # Binary packet formats (Little-endian)
    CMD_FORMAT = "<BBfff??"     # Header(2B), offset_x(f), offset_y(f), angle(f), detected(?), lock(?)
    TELEM_FORMAT = "<BBffffffB" # Header(2B), tx_pitch(f), tx_tof(f), rx_pitch(f), rx_bat(f), pan(f), tilt(f), strike(B)

    @staticmethod
    def _xor_checksum(data: bytes) -> int:
        """Compute 8-bit XOR checksum across payload bytes."""
        chk = 0
        for b in data:
            chk ^= b
        return chk

    @staticmethod
    def pack_command(offset_x: float, offset_y: float, target_angle: float, detected: bool, lock: bool) -> bytes:
        """Serialize vision command struct with header (0xAA, 0x55) and trailing XOR checksum."""
        payload = struct.pack(
            HostProtocol.CMD_FORMAT,
            0xAA, 0x55,
            float(offset_x),
            float(offset_y),
            float(target_angle),
            bool(detected),
            bool(lock)
        )
        checksum = HostProtocol._xor_checksum(payload)
        return payload + struct.pack("<B", checksum)

    @staticmethod
    def unpack_telemetry(raw_bytes: bytes):
        """Verify header (0x55, 0xAA) and XOR checksum, then unpack board telemetry into a dict."""
        expected_len = struct.calcsize(HostProtocol.TELEM_FORMAT) + 1
        if len(raw_bytes) < expected_len:
            return None
        if raw_bytes[0] != 0x55 or raw_bytes[1] != 0xAA:
            return None

        payload = raw_bytes[:-1]
        expected_chk = raw_bytes[-1]
        if HostProtocol._xor_checksum(payload) != expected_chk:
            return None

        unpacked = struct.unpack(HostProtocol.TELEM_FORMAT, payload)
        return {
            "tx_pitch": unpacked[2],
            "tx_tof_mm": unpacked[3],
            "rx_pitch": unpacked[4],
            "rx_battery": unpacked[5],
            "pan": unpacked[6],
            "tilt": unpacked[7],
            "strike": bool(unpacked[8])
        }