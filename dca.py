"""DCA1000 raw-mode control and byte-accurate ADC file assembly."""
from bisect import bisect_right
from contextlib import ExitStack
import socket
import struct
import time

HEADER = 0xA55A
FOOTER = 0xEEAA
PAYLOAD = 1456                  # 1470-byte DCA packet setting, 10-byte UDP payload header
STATUS = struct.Struct("<4H")


class Dca:
    def __init__(self, config, event):
        self.cfg = config
        self.event = event
        self.sockets = ExitStack()
        self.peer = (config["board_ip"], config["control_port"])

    def __enter__(self):
        try:
            self.control = self._bind("control_port")
            self.data = self._bind("data_port")
            self.data.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, self.cfg["receive_buffer_mib"] << 20)
            self.data.settimeout(0.05)
            self.event("udp_bound", receive_buffer=self.data.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF))
        except BaseException:
            self.sockets.close()
            raise
        return self

    def _bind(self, key):
        sock = self.sockets.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        sock.bind((self.cfg["host_ip"], self.cfg[key]))
        return sock

    def __exit__(self, *exc):
        self.sockets.close()

    def _reply(self, timeout):
        self.control.settimeout(timeout)
        data, peer = self.control.recvfrom(512)
        if peer[0] != self.peer[0] or len(data) != STATUS.size:
            return None
        header, code, value, footer = STATUS.unpack(data)
        if header != HEADER or footer != FOOTER:
            return None
        self.event("dca_reply", code=code, value=value, source_port=peer[1])
        return code, value

    def command(self, code, payload=b"", *, retry=False):
        request = struct.pack("<3H", HEADER, code, len(payload)) + payload + struct.pack("<H", FOOTER)
        for _ in range(3 if retry else 1):
            self.control.sendto(request, self.peer)
            self.event("dca_command", code=code, payload=payload.hex())
            deadline = time.monotonic() + 1.5
            while (left := deadline - time.monotonic()) > 0:
                try:
                    reply = self._reply(left)
                except TimeoutError:
                    break
                if reply is None or reply[0] != code:
                    continue
                value = reply[1]
                if code != 0x0E and value:
                    raise RuntimeError(f"DCA 0x{code:04x} rejected (status {value})")
                return value
        raise TimeoutError(f"No DCA reply for 0x{code:04x} from {self.peer[0]} on {self.cfg['host_ip']}")

    def probe(self):
        self.command(9, retry=True)  # SYSTEM_CONNECT
        return self.command(0x0E, retry=True)

    def configure(self, *, version=None, idle_timeout_s=None):
        if version is None:
            version = self.probe()
        if idle_timeout_s is None:
            idle_timeout_s = self.cfg.get("no_lvds_timeout_s", 1)
        # The idle timer is one byte. Zero makes this FPGA report no LVDS immediately.
        timeout = min(255, max(1, int(idle_timeout_s)))
        # Raw, two LVDS lanes, Ethernet stream, LVDS capture, 16-bit.
        self.command(3, bytes((1, 2, 1, 2, 3, timeout)), retry=True)
        self.command(0x0B, struct.pack("<HI", 1470, 125 * self.cfg["packet_delay_us"]), retry=True)
        return version

    def drain(self):
        """Drop control replies and data left from the previous record."""
        for sock in (self.control, self.data):
            sock.settimeout(0)
            while True:
                try:
                    sock.recvfrom(65535)
                except (BlockingIOError, TimeoutError):
                    break
        self.data.settimeout(0.05)

    def poll_status(self):
        while True:
            try:
                reply = self._reply(0)
            except (BlockingIOError, TimeoutError):
                return
            if reply and reply[0] == 0x0A:
                flags = reply[1]
                # STS_REC_COMPLETED (bit 8) is an informational event. Data and
                # controller replies use separate UDP sockets and can arrive in either order.
                if flags & ~(1 << 8):
                    raise RuntimeError(f"DCA async status 0x{flags:04x} "
                                       "(bit 0: no LVDS, 1: no header, 7: DDR full, 9: LVDS buffer full)")


class AdcFile:
    """Write by byte offset. A run has consecutive sequences and a possibly short last packet."""
    def __init__(self, stream, expected, extra_bytes=0):
        self.stream, self.expected = stream, expected
        self.sensor_bytes = expected + extra_bytes
        # (first packet index, exclusive last index, start byte, exclusive end byte).
        self.runs = []
        self.highest = -1
        self.unique_packets = self.unique_bytes = self.received = 0
        self.duplicates = self.reordered = self.padding = 0
        self.flush_packets = self.flush_received_bytes = 0
        self.wire_high_water = 0

    @staticmethod
    def _gap(packets, size):
        # Even a short UDP payload has at least one ADC byte.
        if not packets <= size <= packets * PAYLOAD:
            raise ValueError("Inconsistent DCA sequence and byte offset")

    def put(self, packet):
        if not 10 < len(packet) <= PAYLOAD + 10:
            raise ValueError(f"Invalid DCA datagram length {len(packet)}")
        raw = packet[10:]
        seq = int.from_bytes(packet[:4], "little")
        offset = int.from_bytes(packet[4:10], "little")
        self.wire_high_water = max(self.wire_high_water, offset + len(raw))
        if offset >= self.sensor_bytes:
            raise ValueError(f"ADC data beyond configured sensor frames at byte {offset}")
        if offset >= self.expected:
            self.flush_packets += 1
            self.flush_received_bytes += min(len(raw), self.sensor_bytes - offset)
            return
        # Extend the 32-bit sequence to the nearest index around the current stream position.
        ref = self.highest + 1
        index = ref + ((seq - 1 - ref + (1 << 31)) % (1 << 32)) - (1 << 31)
        if index < 0:
            raise ValueError("Inconsistent DCA sequence before start of record")
        count = min(len(raw), self.expected - offset)
        end = offset + len(raw)
        pos = bisect_right(self.runs, (index, float("inf")))
        left = self.runs[pos - 1] if pos else None
        self.received += 1
        if self.stream.tell() != offset:
            self.stream.seek(offset)
        if left and index < left[1]:
            old_offset = left[2] + (index - left[0]) * PAYLOAD
            old_end = min(old_offset + PAYLOAD, left[3])
            if (offset, end) != (old_offset, old_end) or self.stream.read(count) != raw[:count]:
                raise ValueError(f"Conflicting duplicate ADC packet {seq}")
            self.duplicates += 1
            return

        self._gap(index - (left[1] if left else 0), offset - (left[3] if left else 0))
        right = self.runs[pos] if pos < len(self.runs) else None
        if right:
            self._gap(right[0] - index - 1, right[2] - end)
        self.stream.write(raw[:count])
        self.unique_packets += 1
        self.unique_bytes += count
        self.reordered += index < self.highest
        self.highest = max(index, self.highest)
        self.padding += len(raw) - count
        self.flush_received_bytes += min(len(raw) - count, self.sensor_bytes - self.expected)
        first, after, begin, limit = index, index + 1, offset, end
        if left and left[1] == index and left[3] - left[2] == (left[1] - left[0]) * PAYLOAD:
            pos -= 1
            first, _, begin, _ = self.runs.pop(pos)
        if right and right[0] == after and len(raw) == PAYLOAD:
            _, after, _, limit = self.runs.pop(pos)
        self.runs.insert(pos, (first, after, begin, limit))

    @property
    def complete(self):
        return self.unique_bytes == self.expected

    def stats(self):
        missing = []
        cursor = 0
        for _, _, start, end in self.runs:
            if cursor < start:
                missing.append([cursor, start])
            cursor = min(end, self.expected)
        if cursor < self.expected:
            missing.append([cursor, self.expected])
        return {"expected_bytes": self.expected, "received_bytes": self.unique_bytes,
                "udp_packets": self.received, "unique_packets": self.unique_packets,
                "min_packets_for_target": (self.expected + PAYLOAD - 1) // PAYLOAD, "duplicates": self.duplicates,
                "out_of_order": self.reordered, "last_packet_trailing_bytes": self.padding,
                "first_sequence": self.runs[0][0] + 1 if self.runs else None,
                "last_sequence": self.highest + 1 if self.runs else None,
                "flush_only_datagrams": self.flush_packets, "flush_payload_bytes_seen": self.flush_received_bytes,
                "sensor_expected_bytes": self.sensor_bytes, "wire_high_water": self.wire_high_water,
                "missing_byte_ranges": missing, "complete_coverage": self.complete}
