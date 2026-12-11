"""AR-DevPack-EVM-012 USB transport through Linux libftdi1."""
from contextlib import ExitStack
import ctypes as ct
import time

VENDOR_ID = 0x0451
PRODUCT_ID = 0xFD03
USB_TIMEOUT_MS = 500
AUTO_DETACH_REATTACH = 2
LIBUSB_ERROR_TIMEOUT = -7


class FtdiContext(ct.Structure):
    # Public libftdi1 ftdi_context layout from ftdi.h. Native ctypes alignment
    # also applies on 32-bit Raspberry Pi OS.
    _fields_ = [
        ("usb_context", ct.c_void_p),
        ("usb_device", ct.c_void_p),
        ("read_timeout", ct.c_int),
        ("write_timeout", ct.c_int),
        ("chip_type", ct.c_int),
        ("baudrate", ct.c_int),
        ("bitbang_enabled", ct.c_uint8),
        ("read_buffer", ct.c_void_p),
        ("read_offset", ct.c_uint),
        ("read_remaining", ct.c_uint),
        ("read_chunk_size", ct.c_uint),
        ("write_chunk_size", ct.c_uint),
        ("max_packet_size", ct.c_uint),
        ("interface", ct.c_int),
        ("index", ct.c_int),
        ("in_endpoint", ct.c_int),
        ("out_endpoint", ct.c_int),
        ("bitbang_mode", ct.c_uint8),
        ("eeprom", ct.c_void_p),
        ("error", ct.c_char_p),
        ("detach_mode", ct.c_int),
    ]


class DeviceList(ct.Structure):
    pass


DeviceList._fields_ = [
    ("next", ct.POINTER(DeviceList)),
    ("device", ct.c_void_p),
]


class Driver:
    def __init__(self):
        try:
            self.dll = ct.CDLL("libftdi1.so.2")
        except OSError as error:
            raise OSError("Install libftdi1-2 (libftdi1 1.5 or later)") from error
        ptr = ct.POINTER
        handle = ptr(FtdiContext)
        devices = ptr(ptr(DeviceList))
        integer, byte, buffer, string = ct.c_int, ct.c_uint8, ct.c_void_p, ct.c_char_p
        signatures = {
            "new": (handle, ()),
            "free": (None, (handle,)),
            "get_error_string": (string, (handle,)),
            "usb_find_all": (integer, (handle, devices, integer, integer)),
            "usb_get_strings": (
                integer, (handle, buffer, buffer, integer, buffer, integer, buffer, integer),
            ),
            "list_free": (None, (devices,)),
            "set_interface": (integer, (handle, integer)),
            "usb_open_desc": (integer, (handle, integer, integer, string, string)),
            "usb_close": (integer, (handle,)),
            "set_bitmode": (integer, (handle, byte, byte)),
            "set_baudrate": (integer, (handle, integer)),
            "set_latency_timer": (integer, (handle, byte)),
            "read_data_set_chunksize": (integer, (handle, ct.c_uint)),
            "write_data_set_chunksize": (integer, (handle, ct.c_uint)),
            "tcioflush": (integer, (handle,)),
            "read_pins": (integer, (handle, ptr(byte))),
            "read_data": (integer, (handle, buffer, integer)),
            "write_data": (integer, (handle, string, integer)),
        }
        try:
            for name, (result, args) in signatures.items():
                function = getattr(self.dll, "ftdi_" + name)
                function.restype, function.argtypes = result, args
        except AttributeError as error:
            raise OSError("libftdi1 1.5 or later is required") from error

    def context(self):
        handle = self.dll.ftdi_new()
        if not handle:
            raise OSError("Could not allocate an FTDI USB context")
        handle.contents.read_timeout = USB_TIMEOUT_MS
        handle.contents.write_timeout = USB_TIMEOUT_MS
        handle.contents.detach_mode = AUTO_DETACH_REATTACH
        return handle

    def call(self, handle, operation, *args):
        status = getattr(self.dll, "ftdi_" + operation)(handle, *args)
        if status < 0:
            text = self.dll.ftdi_get_error_string(handle) or b""
            detail = text.decode("utf-8", "replace")
            if operation in ("usb_get_strings", "usb_open_desc"):
                detail += " (check USB access to the AR-DevPack 0451:fd03)"
            if operation == "read_data" and status == LIBUSB_ERROR_TIMEOUT:
                raise TimeoutError(f"FTDI USB read timed out: {detail}")
            raise OSError(f"FTDI {operation} failed ({status}): {detail}")
        return status

    def find_board(self, requested):
        handle = self.context()
        devices = ct.POINTER(DeviceList)()
        serials = []
        try:
            self.call(handle, "usb_find_all", ct.byref(devices), VENDOR_ID, PRODUCT_ID)
            device = devices
            while device:
                serial = ct.create_string_buffer(128)
                self.call(handle, "usb_get_strings", device.contents.device,
                          None, 0, None, 0, serial, len(serial))
                if not serial.value:
                    raise OSError("AR-DevPack USB device has no serial descriptor")
                serials.append(serial.value.decode("ascii"))
                device = device.contents.next
        finally:
            self.dll.ftdi_list_free(ct.byref(devices))
            self.dll.ftdi_free(handle)
        matches = [serial for serial in serials if not requested or serial == requested]
        if len(matches) != 1:
            raise OSError("Expected one available AR-DevPack-EVM-012 (0451:fd03) "
                          f"for ftdi_serial={requested!r}. Found {serials}")
        return matches[0]


class Channel:
    def __init__(self, driver, serial, interface):
        self.driver = driver
        self.handle = driver.context()
        try:
            self.call("set_interface", interface)
            self.call("usb_open_desc", VENDOR_ID, PRODUCT_ID, None, serial.encode("ascii"))
        except BaseException:
            driver.dll.ftdi_free(self.handle)
            self.handle = None
            raise

    def call(self, operation, *args):
        return self.driver.call(self.handle, operation, *args)

    def close(self):
        handle, self.handle = self.handle, None
        if handle is not None:
            try:
                self.driver.call(handle, "usb_close")
            finally:
                self.driver.dll.ftdi_free(handle)

    def bit_mode(self, direction, mode):
        self.call("set_bitmode", direction, mode)

    def mode(self, direction, mode):
        self.bit_mode(0, 0)
        self.call("read_data_set_chunksize", 4096)
        self.call("write_data_set_chunksize", 4096)
        self.call("set_latency_timer", 1)
        self.bit_mode(direction, mode)
        self.call("tcioflush")

    def write(self, data):
        if self.call("write_data", data, len(data)) != len(data):
            raise OSError("Short FTDI write")

    def read(self, size):
        data = ct.create_string_buffer(size)
        received = 0
        deadline = time.monotonic() + USB_TIMEOUT_MS / 1000
        while received < size:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f"FTDI read returned {received} of {size} bytes")
            self.handle.contents.read_timeout = max(1, int(remaining * 1000))
            length = self.call("read_data", ct.byref(data, received), size - received)
            received += length
            if length == 0:
                time.sleep(0.001)
        return data.raw

    def pins(self, mask, value):
        pins = ct.c_ubyte()
        self.call("read_pins", ct.byref(pins))
        self.write(bytes([(pins.value & ~mask) | (value & mask)]))


class DevPack:
    def __init__(self, serial=""):
        self.requested = serial
        self.stack = ExitStack()

    def __enter__(self):
        driver = Driver()
        self.serial = driver.find_board(self.requested)
        try:
            channels = []
            for interface in range(1, 5):
                channel = Channel(driver, self.serial, interface)
                self.stack.callback(channel.close)
                channels.append(channel)
            self.spi, self.interrupt, self.reset, self.sop = channels
        except BaseException:
            self.stack.close()
            raise
        return self

    def __exit__(self, *exc):
        self.stack.close()

    def boot_mode(self):
        # SOP2 development boot, followed by the DevPack's active-low nRESET pulse.
        # Release the bit-bang interfaces after the board has latched the straps.
        with ExitStack() as restore_modes:
            restore_modes.callback(self.sop.bit_mode, 0, 0)
            restore_modes.callback(self.reset.bit_mode, 0, 0)
            self.sop.mode(0xFF, 1)
            self.sop.call("set_baudrate", 115200)
            self.sop.pins(0x1C, 0x18)
            time.sleep(0.5)
            self.reset.mode(0xF9, 1)
            self.reset.call("set_baudrate", 115200)
            self.reset.pins(0x40, 0)
            time.sleep(0.5)
            self.reset.pins(0x40, 0x40)
            time.sleep(0.5)

    def open_spi(self):
        self.spi.mode(0x4B, 2)
        self.spi.write(bytes.fromhex("8a 97 8d 86 02 00 80 c8 4b"))
        self.interrupt.mode(0x5B, 2)
        self.interrupt.write(bytes.fromhex("8a 97 8c 80 13 5b 86 4a 00 85"))
        time.sleep(0.05)

    def irq(self):
        self.interrupt.write(b"\x81\x87")
        return bool(self.interrupt.read(1)[0] & 0x20)

    def send(self, wire):
        if len(wire) % 2:
            raise ValueError("SPI transfers require complete 16-bit words")
        for offset in range(0, len(wire), 2):
            self.spi.write(b"\x80\xc0\x4b\x11\x01\x00" + wire[offset:offset+2] + b"\x80\xc8\x4b\x87")

    def receive(self, size):
        if size % 2:
            raise ValueError("SPI transfers require complete 16-bit words")
        data = bytearray()
        for _ in range(size // 2):
            self.spi.write(b"\x80\xc2\x4b\x20\x01\x00\x80\xc8\x4b\x87")
            data.extend(self.spi.read(2))
        return bytes(data)
