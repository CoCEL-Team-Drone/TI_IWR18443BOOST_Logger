"""Load the shared evaluation images into volatile RAM through the XDS110 UART.

xWR1642 and XWR1843 use the same image bytes. The silicon ID selects the family.
"""
from contextlib import closing, contextmanager
import hashlib
import re
import struct
import time

from linuxserial import Port


IMAGES = {
    "radarss": "0b134a14d539292bb7e8e20c14676ceabac2265d131c24f0526a21087abcad8c",
    "masterss": "b4044513ba44c3290639ad4c416daf37e72deb43567fc0de0314daf2546130df",
}


def firmware_sections(directory):
    """Validate the exact board firmware pair and map its RPRC sections into MSS address space."""
    result = {}
    for kind, digest in IMAGES.items():
        path = directory / f"xwr18xx_{kind}.bin"
        blob = path.read_bytes()
        if hashlib.sha256(blob).hexdigest() != digest:
            raise ValueError(f"Unexpected firmware SHA-256 in {path}; see README.md")
        magic, _, _, count, version, _ = struct.unpack_from("<6I", blob)
        if magic != 0x43525052 or version != 1:
            raise ValueError(f"Invalid RPRC header in {path}")
        offset = 24
        sections = []
        for _ in range(count):
            address, _, length, _, _, _ = struct.unpack_from("<6I", blob, offset)
            offset += 24
            # The monitor takes 32-bit words. TI pads each section on disk to 8 bytes.
            padded = (length + 7) & ~7
            data = blob[offset:offset+padded]
            if len(data) != padded or not length:
                raise ValueError(f"Invalid RPRC section in {path}")
            if kind == "radarss":
                bank, local = address >> 24, address & 0x00FFFFFF
                address = {0x00: 0x40000000, 0x08: 0x41000000}[bank] + local
            sections.append((address, data))
            offset += padded
        if offset != len(blob):
            raise ValueError(f"Unexpected RPRC image length in {path}")
        result[kind] = sections
    return result


class BootUart:
    def __init__(self, port):
        self.port = port

    def synchronize(self):
        self.port.write(b"x0 \r\n")
        time.sleep(0.3)
        self.port.write(b"x0 \r\n")
        time.sleep(0.12)
        # The first x0 disables the ROM's character echo.
        for _ in range(8):
            if not self.port.read(256):
                break

    def read_word(self, address):
        self.port.write(f"rd {address:08x}\r".encode("ascii"))
        response = bytearray()
        deadline = time.monotonic() + 1.2
        while time.monotonic() < deadline and len(response) < 100:
            response.extend(self.port.read(64))
            match = re.search(rb"([0-9a-fA-F]{8})\r", response)
            if match:
                return int(match[1], 16)
        raise TimeoutError(f"No radar development UART reply for {address:08x} (received {response!r})")

    def write_word(self, address, value):
        self.port.write(f"wr {address:08x} {value:08x}\r".encode("ascii"))

    def wait_bits(self, address, mask):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            if self.read_word(address) & mask == mask:
                return
            time.sleep(0.02)
        raise TimeoutError(f"Radar RAM preparation timed out ({address:08x})")

    def image(self, sections):
        for address, data in sections:
            for offset in range(0, len(data), 512):
                block = data[offset:offset+512]
                words = " ".join(f"{v:08x}" for (v,) in struct.iter_unpack("<I", block))
                line = f"wr {address+offset:08x} {words} \r".encode("ascii")
                start = time.monotonic()
                self.port.write(line)
                # XDS USB writes can complete while their UART FIFO is still draining.
                time.sleep(max(0, len(line) * 10 / 115200 - (time.monotonic() - start)) + 0.002)
            for offset in (0, len(data)-4):
                expected = struct.unpack_from("<I", data, offset)[0]
                if self.read_word(address + offset) != expected:
                    raise OSError(f"Radar RAM readback failed at {address + offset:08x}")


@contextmanager
def boot_uart(devpack, serial_port):
    with closing(Port(serial_port, 115200)) as port:
        devpack.boot_mode()
        boot = BootUart(port)
        boot.synchronize()
        yield boot


def classify(revision, device, es):
    """Return the identity of a known xWR1642 ES2 or XWR1843 revision 3."""
    part = (device & 0x03FC0000) >> 18
    if (revision, device) == (3, 0x0340048C):
        family = "xwr1843"
    elif (part, es) == (0x60, 2):
        family = "xwr1642"
    else:
        raise ValueError(
            f"Unexpected radar silicon ID 0x{device:08X}, revision {revision}, ES{es}. "
            "Expected XWR1843 ID 0x0340048C revision 3, or xWR1642 part 0x60 ES2"
        )
    return {"silicon_id": f"{device:08x}", "revision": revision, "silicon_es": es, "family": family}


def identify(boot):
    revision = boot.read_word(0xFFFFE268)
    device = boot.read_word(0xFFFFE214)
    es = boot.read_word(0xFFFFE218) & 0xF
    return classify(revision, device, es)


def load_firmware(devpack, serial_port, images, event):
    with boot_uart(devpack, serial_port) as boot:
        identity = identify(boot)
        event("radar_identified", **identity)

        # Both chips expose this SOP2 UART monitor and BSS RAM initialization
        # sequence. Complete initialization before copying sections.
        for value in (0xADAD00AD, 0xAD0000AD, 0xAD000000):
            boot.write_word(0xFFFFE108, value)
        boot.write_word(0xFFFFE1D8, 0xAD000100)
        boot.wait_bits(0xFFFFE1DC, 0x100)
        boot.write_word(0xFFFFE1D8, 0)
        boot.write_word(0xFFFFE3B8, 0x67)
        current = boot.read_word(0xFFFFE3CC)
        boot.write_word(0xFFFFE3CC, (current & 0xFFFF) | 0x10100000)
        boot.write_word(0xFFFFE140, 0xAD00)
        boot.write_word(0xFFFFE1D8, 0xAD000000)
        boot.write_word(0xFFFFE3A8, 0xC0)
        boot.wait_bits(0xFFFFE3AC, 0xC0)
        boot.write_word(0xFFFFE1D8, 0)
        boot.image(images["radarss"])
        event("radarss_loaded", sha256=IMAGES["radarss"])

        boot.write_word(0xFFFFE26C, 1)
        boot.write_word(0xFFFFFF5C, 0xAD000003)
        boot.wait_bits(0xFFFFFF6C, 3)
        boot.write_word(0xFFFFFF5C, 0)
        boot.write_word(0xFFFFFF20, 0xAD00)
        boot.image(images["masterss"])
        boot.write_word(0xFFFFE26C, 0)
        event("masterss_loaded", sha256=IMAGES["masterss"])
        return identity
