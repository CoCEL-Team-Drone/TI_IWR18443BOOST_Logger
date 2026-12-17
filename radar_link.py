"""Radar Interface Control messages over 16-bit SPI, in wire order."""
import binascii
import struct
import time

from lvds import ADC_CP_CQ_CONFIG


HOST_SYNC = bytes.fromhex("1234 4321")
DEVICE_SYNC = bytes.fromhex("dcba abcd")
READ_REQUEST = bytes.fromhex("5678 8765") + b"\xff" * 12
HEADER = struct.Struct(">6H")


def crc(data):
    # CRC-CCITT is computed on the little-endian representation of each SPI word.
    native = bytearray(len(data))
    native[::2], native[1::2] = data[1::2], data[::2]
    return binascii.crc_hqx(native, 0xFFFF)


def checksum(words):
    total = sum(words)
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return total ^ 0xFFFF


def command_packet(block, words, seq):
    direction = 5 if block >= 0x4000 else 1  # HOST to MSS or BSS
    opcode = (block >> 5) << 6 | direction
    payload = struct.pack(f">{len(words) + 2}H", block, 4 + 2*len(words), *words)
    header = (opcode, HEADER.size + len(payload) + 2, seq << 12, 0, 1)
    body = HEADER.pack(*header, checksum(header)) + payload
    return HOST_SYNC + body + struct.pack(">H", crc(body))


def parse_response(header, body):
    opcode, size, flags, chunks, count, _ = fields = HEADER.unpack(header)
    if checksum(fields) or size != len(body) + HEADER.size or chunks or len(body) < 2:
        raise ValueError("Invalid radar message header")
    if crc(header + body[:-2]) != int.from_bytes(body[-2:], "big"):
        raise ValueError("Radar SPI CRC mismatch")
    cursor, end = 0, len(body) - 2
    blocks = {}
    for _ in range(count):
        if cursor + 4 > end:
            raise ValueError("Truncated radar sub-block header")
        block, length = struct.unpack_from(">HH", body, cursor)
        if length < 4 or length % 2 or cursor + length > end or block in blocks:
            raise ValueError(f"Invalid radar sub-block 0x{block:04x}")
        blocks[block] = body[cursor+4:cursor+length]
        cursor += length
    if cursor != end:
        raise ValueError("Unexpected radar sub-block data")
    return opcode, flags >> 12, blocks


class RadarLink:
    def __init__(self, bus, event):
        self.bus, self.event = bus, event
        self.seq = 0
        self.events = {}

    def _read(self, deadline):
        while not self.bus.irq():
            if time.monotonic() >= deadline:
                raise TimeoutError("Radar SPI timed out waiting for HOST_IRQ")
            time.sleep(0.002)
        self.bus.send(READ_REQUEST)
        while self.bus.irq():
            if time.monotonic() >= deadline:
                raise TimeoutError("Radar did not accept the SPI read request")
            time.sleep(0.001)
        if self.bus.receive(4) != DEVICE_SYNC:
            raise ValueError("Invalid radar SPI response sync")
        header = self.bus.receive(HEADER.size)
        fields = HEADER.unpack(header)
        size = fields[1]
        if checksum(fields) or not 14 <= size <= 2048 or size % 2:
            raise ValueError(f"Invalid radar SPI header {header.hex()}")
        return parse_response(header, self.bus.receive(size - HEADER.size))

    def _async(self, opcode, blocks):
        if (opcode >> 4) & 3 != 3:
            return False
        for block, payload in blocks.items():
            self.event("radar_async", block=f"0x{block:04x}", payload=payload.hex())
            if block in (0x1002, 0x1003, 0x5002, 0x5003):
                raise OSError(f"Radar hardware fault 0x{block:04x}: {payload.hex()}")
            self.events[block] = payload
        return True

    def command(self, block, words=()):
        seq = self.seq
        packet = command_packet(block, words, seq)
        self.seq = (seq + 1) & 15
        self.bus.send(packet)
        self.event("radar_command", block=f"0x{block:04x}", sequence=seq, wire=packet.hex())
        deadline = time.monotonic() + 3
        expected = (block >> 5) << 6 | (0x16 if block >= 0x4000 else 0x12)
        while time.monotonic() < deadline:
            opcode, received_seq, blocks = self._read(deadline)
            if self._async(opcode, blocks):
                continue
            if opcode != expected or received_seq != seq:
                detail = {hex(k): v.hex() for k, v in blocks.items()}
                raise OSError(f"Radar rejected/mismatched block 0x{block:04x}, sequence {seq}: "
                              f"reply opcode 0x{opcode:04x}, sequence {received_seq}, {detail}")
            self.event("radar_ack", block=f"0x{block:04x}", sequence=seq)
            return blocks
        raise TimeoutError(f"No acknowledgement of radar command 0x{block:04x}")

    def poll(self):
        if self.bus.irq():
            opcode, _, blocks = self._read(time.monotonic() + 1)
            if not self._async(opcode, blocks):
                raise OSError(f"Unexpected radar response 0x{opcode:04x}")

    def wait(self, block, seconds):
        deadline = time.monotonic() + seconds
        while block not in self.events:
            if time.monotonic() >= deadline:
                raise TimeoutError(f"No radar asynchronous event 0x{block:04x}")
            self.poll()
            time.sleep(0.002)
        return self.events.pop(block)


def split_u32(value):
    if not 0 <= value <= 0xFFFFFFFF:
        raise ValueError(f"Radar value {value} exceeds the 32-bit field")
    return value & 0xFFFF, value >> 16


def signed16(value):
    if not -32768 <= value <= 32767:
        raise ValueError(f"Radar value {value} exceeds the signed 16-bit field")
    return value & 0xFFFF


def configuration(cfg, family):
    if family not in ("xwr1642", "xwr1843"):
        raise ValueError(f"Unknown radar family {family}")
    r, c = cfg["radar"], cfg["capture"]
    masks, samples = r["chirp_tx_masks"], r["samples"]
    if samples * 2 > 0xFFFF:
        raise ValueError("Complex ADC samples must fit the 16-bit frame sample count")
    # RF frequency in units of 3.6 GHz / 2^26. Timing is in 10 ns ticks,
    # except for the frame period, where each tick is 5 ns.
    profile = (0, 0, *split_u32(round(r["start_ghz"] * 2**26 / 3.6)),
               *split_u32(round(r["idle_us"] * 100)), *split_u32(round(r["adc_start_us"] * 100)),
               *split_u32(round(r["ramp_end_us"] * 100)), 0, 0, 0, 0,
               signed16(round(r["slope_mhz_us"] * 2**26 / (3600 * 900))),
               signed16(round(r["tx_start_us"] * 100)), samples, r["sample_rate_ksps"], 0, 0, r["rx_gain_db"], 0)
    loops, frames = c["loops_per_frame"], c["frames"] + c["flush_frames"]
    period = split_u32(round(c["frame_period_ms"] * 200000))
    trigger = 1 if c["trigger"] == "software" else 2
    yield 0x0080, (r["rx_mask"], r["tx_mask"], 0, 0)            # RF channel enables
    yield 0x0082, (2, 1, 0, 0)                                  # complex, 16-bit ADC
    yield 0x4041, (r["rx_mask"], 2, 1, 0x100, 0, 0)             # MSS data format
    # xWR1642 ES2 requires low-power ADC mode. XWR1843 keeps it disabled.
    yield 0x0083, (0, 1 if family == "xwr1642" else 0)
    yield 0x00C0, ()                                            # RF init and calibration
    yield 0x4042, ADC_CP_CQ_CONFIG if r.get("lvds_cp_cq", False) else (0x101, 0x200, 0x8484, 0x48)
    yield 0x4044, (0x101, 0)                                    # LVDS clock
    yield 0x0085, (9, 0)                                        # high-speed interface clock
    yield 0x4043, (3, 0)                                        # two LVDS lanes
    yield 0x4045, (0, 1)                                        # lane format
    yield 0x0100, profile
    for index, mask in enumerate(masks):
        yield 0x0101, (index, index, 0, 0, 0, 0, 0, 0, 0, mask)
    yield 0x02C3, (0, 0)
    yield 0x0102, (0, 0, len(masks)-1, loops, frames, samples*2, *period, trigger, 0, 0, 0)
    yield 0x40C0, (*split_u32(len(masks)*loops), samples*2, 0)   # MSS frame data format
